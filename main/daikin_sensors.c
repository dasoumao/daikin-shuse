#include "daikin_sensors.h"
#include "airm_logic.h"

#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "DAIKIN_SENS";

#if DAIKIN_MODEL_AA
#define PIN_TH_SDA    23
#define PIN_TH_SCL    22
#define PIN_PM_SDA    23
#define PIN_PM_SCL    22
#define PIN_CM_TX     17
#define PIN_CM_RX     16
#define PIN_ZE_TX     (-1)
#define PIN_ZE_RX     (-1)
#define PIN_BTN       19
#define PIN_LED_CO2   5
#define PIN_LED_TVOC  32
#define PIN_LED_PM25  33
#define PIN_LED_STAT  25
#else
#define PIN_TH_SDA    19
#define PIN_TH_SCL    21
#define PIN_PM_SDA    23
#define PIN_PM_SCL    22
#define PIN_CM_TX     17
#define PIN_CM_RX     16
#define PIN_ZE_TX     18
#define PIN_ZE_RX     5
#define PIN_BTN       34
#define PIN_LED_CO2   4
#define PIN_LED_TVOC  32
#define PIN_LED_PM25  33
#define PIN_LED_STAT  25
#endif

#define ADDR_HDC1080  0x40u
#define ADDR_PM25     0x28u
#define ADDR_SGP30    0x58u
#define BB_HALF_US    5
#define BB_SCL_TMO_US 500

#define CM_UART       UART_NUM_1
#define ZE_UART       UART_NUM_2

typedef struct {
    uint16_t co2_base;
    uint16_t tvoc_base;
    uint32_t hours;
    uint32_t magic;
} sgp_nvs_blob_t;

#define SGP_BLOB_MAGIC 0x53475032u

typedef struct {
    int sda;
    int scl;
    SemaphoreHandle_t lock;
} bb_bus_t;

static bb_bus_t s_bus_th = { .sda = PIN_TH_SDA, .scl = PIN_TH_SCL };
static bb_bus_t s_bus_pm = { .sda = PIN_PM_SDA, .scl = PIN_PM_SCL };
static bb_bus_t *s_hdc_bus;
static bb_bus_t *s_sgp_bus;
static bb_bus_t *s_pm_bus;

static SemaphoreHandle_t s_data_lock;
static SemaphoreHandle_t s_cm_lock;
static daikin_user_cfg_t s_cfg;
static daikin_readings_t s_readings;

static bool s_sgp_ready;
static int64_t s_sgp_init_us;
static int64_t s_sgp_retry_us;
static bool s_sgp_hum_set;
static uint16_t s_sgp_last_ah;
static bool s_sgp_base_loaded;
static bool s_sgp_base_restored;
static volatile bool s_sgp_reset_req;
static sgp_nvs_blob_t s_sgp_base;
static int64_t s_last_hour_us;
static bool s_cm_uart_ok;
static bool s_ze_uart_ok;
static airm_cm1106_abc_t s_cm_abc = {
    .enabled = true, .cycle_days = 7, .base_ppm = 400, .df1 = 0x64, .df6 = 0x64
};
static bool s_cm_abc_valid;
static bool s_cm_abc_probed;

typedef struct {
    uint32_t magic;
    uint8_t  enabled;
    uint8_t  cycle_days;
    uint16_t base_ppm;
} co2_abc_nvs_t;

#define CO2_ABC_NVS_MAGIC 0x41424331u

static void bb_delay(void) { esp_rom_delay_us(BB_HALF_US); }

static bool bb_scl_high(bb_bus_t *b)
{
    gpio_set_level(b->scl, 1);
    int64_t dl = esp_timer_get_time() + BB_SCL_TMO_US;
    while (!gpio_get_level(b->scl)) {
        if (esp_timer_get_time() >= dl) return false;
        bb_delay();
    }
    bb_delay();
    return true;
}

static bool bb_release(bb_bus_t *b)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << b->sda) | (1ULL << b->scl),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(b->sda, 1);
    if (!bb_scl_high(b)) return false;
    return gpio_get_level(b->sda) != 0;
}

static void bb_stop(bb_bus_t *b)
{
    gpio_set_level(b->scl, 0);
    gpio_set_level(b->sda, 0);
    bb_delay();
    bb_scl_high(b);
    gpio_set_level(b->sda, 1);
    bb_delay();
}

static bool bb_write_byte(bb_bus_t *b, uint8_t v)
{
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(b->sda, (v >> i) & 1u);
        bb_delay();
        if (!bb_scl_high(b)) return false;
        gpio_set_level(b->scl, 0);
        bb_delay();
    }
    gpio_set_level(b->sda, 1);
    bb_delay();
    if (!bb_scl_high(b)) return false;
    int ack = (gpio_get_level(b->sda) == 0);
    gpio_set_level(b->scl, 0);
    bb_delay();
    return ack;
}

static bool bb_start_rw(bb_bus_t *b, uint8_t addr7, bool read)
{
    if (!bb_release(b)) return false;
    gpio_set_level(b->sda, 0);
    bb_delay();
    gpio_set_level(b->scl, 0);
    bb_delay();
    return bb_write_byte(b, (uint8_t)((addr7 << 1) | (read ? 1u : 0u)));
}

static bool bb_read_byte(bb_bus_t *b, uint8_t *out, bool ack)
{
    uint8_t val = 0;
    gpio_set_level(b->sda, 1);
    for (int i = 0; i < 8; i++) {
        if (!bb_scl_high(b)) return false;
        val = (uint8_t)((val << 1) | (gpio_get_level(b->sda) ? 1u : 0u));
        gpio_set_level(b->scl, 0);
        bb_delay();
    }
    gpio_set_level(b->sda, ack ? 0 : 1);
    bb_delay();
    if (!bb_scl_high(b)) return false;
    gpio_set_level(b->scl, 0);
    gpio_set_level(b->sda, 1);
    bb_delay();
    *out = val;
    return true;
}

static bool bb_probe(bb_bus_t *b, uint8_t addr7)
{
    xSemaphoreTake(b->lock, portMAX_DELAY);
    bool ok = bb_start_rw(b, addr7, false);
    bb_stop(b);
    xSemaphoreGive(b->lock);
    return ok;
}

static bool bb_write(bb_bus_t *b, uint8_t addr7, const uint8_t *data, size_t len)
{
    xSemaphoreTake(b->lock, portMAX_DELAY);
    bool ok = bb_start_rw(b, addr7, false);
    for (size_t i = 0; ok && i < len; i++) ok = bb_write_byte(b, data[i]);
    bb_stop(b);
    xSemaphoreGive(b->lock);
    return ok;
}

static bool bb_read(bb_bus_t *b, uint8_t addr7, uint8_t *data, size_t len)
{
    xSemaphoreTake(b->lock, portMAX_DELAY);
    bool ok = bb_start_rw(b, addr7, true);
    for (size_t i = 0; ok && i < len; i++) {
        ok = bb_read_byte(b, &data[i], i + 1 < len);
    }
    bb_stop(b);
    xSemaphoreGive(b->lock);
    return ok;
}

static bb_bus_t *locate_i2c_dev(uint8_t addr7, const char *name)
{
    if (bb_probe(&s_bus_th, addr7)) {
        ESP_LOGI(TAG, "%s found at 0x%02X on bus(%d/%d)", name, addr7, s_bus_th.sda, s_bus_th.scl);
        return &s_bus_th;
    }
    if (s_bus_pm.sda != s_bus_th.sda && bb_probe(&s_bus_pm, addr7)) {
        ESP_LOGI(TAG, "%s found at 0x%02X on bus(%d/%d)", name, addr7, s_bus_pm.sda, s_bus_pm.scl);
        return &s_bus_pm;
    }
    ESP_LOGW(TAG, "%s (0x%02X) not detected yet", name, addr7);
    return NULL;
}

static bool read_hdc1080(float *raw_t_out, float *raw_h_out, float *t_out, float *h_out)
{
    if (!s_hdc_bus) s_hdc_bus = locate_i2c_dev(ADDR_HDC1080, "HDC1080");
    if (!s_hdc_bus) return false;
    uint8_t reg = 0x00;
    if (!bb_write(s_hdc_bus, ADDR_HDC1080, &reg, 1)) return false;
    vTaskDelay(pdMS_TO_TICKS(20));
    uint8_t raw[4];
    if (!bb_read(s_hdc_bus, ADDR_HDC1080, raw, sizeof(raw))) return false;
    uint16_t tr = (uint16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    uint16_t hr = (uint16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    if (tr == 0u || tr == 0xFFFFu) return false;
    float t_raw = ((float)tr / 65536.0f) * 165.0f - 40.0f;
    float h_raw = ((float)hr / 65536.0f) * 100.0f;
    if (t_raw < -40.0f || t_raw > 85.0f) return false;
    if (raw_t_out) *raw_t_out = t_raw;
    if (raw_h_out) *raw_h_out = h_raw;
    xSemaphoreTake(s_data_lock, portMAX_DELAY);
    int16_t toff = s_cfg.temp_offset_x10;
    int16_t hoff = s_cfg.hum_offset_x10;
    xSemaphoreGive(s_data_lock);
    airm_comp_th(t_raw, h_raw, toff, hoff, t_out, h_out);
    return true;
}

static airm_pm_status_t read_pm25(uint16_t *pm25, uint16_t *pm10)
{
    if (!s_pm_bus) s_pm_bus = locate_i2c_dev(ADDR_PM25, "PM2x05");
    if (!s_pm_bus) return AIRM_PM_INVALID;
    uint8_t buf[13];
    if (!bb_read(s_pm_bus, ADDR_PM25, buf, sizeof(buf))) return AIRM_PM_INVALID;
    return airm_parse_pm_frame(buf, sizeof(buf), pm25, pm10);
}

static bool read_cm1106(uint16_t *co2_ppm)
{
    if (!s_cm_uart_ok) return false;
    uint8_t cmd[4] = { 0x11, 0x01, 0x01, 0x00 };
    cmd[3] = airm_cm1106_crc(cmd, 3);
    xSemaphoreTake(s_cm_lock, portMAX_DELAY);
    uart_flush_input(CM_UART);
    int wr = uart_write_bytes(CM_UART, cmd, sizeof(cmd));
    uint8_t resp[8];
    int rd = (wr == 4) ? uart_read_bytes(CM_UART, resp, sizeof(resp), pdMS_TO_TICKS(300)) : -1;
    xSemaphoreGive(s_cm_lock);
    if (rd != 8) return false;
    if (resp[0] != 0x16u || resp[1] != 0x05u || resp[2] != 0x01u) return false;
    if (resp[7] != airm_cm1106_crc(resp, 7)) return false;
    *co2_ppm = (uint16_t)(((uint16_t)resp[3] << 8) | resp[4]);
    return true;
}

static bool co2_abc_nvs_load(co2_abc_nvs_t *out)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    co2_abc_nvs_t tmp;
    size_t len = sizeof(tmp);
    esp_err_t err = nvs_get_blob(h, AIRM_NVS_KEY_CO2_ABC, &tmp, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(tmp) || tmp.magic != CO2_ABC_NVS_MAGIC) return false;
    if (tmp.cycle_days < DAIKIN_CO2_ABC_MIN_DAYS || tmp.cycle_days > DAIKIN_CO2_ABC_MAX_DAYS) return false;
    if (tmp.base_ppm < DAIKIN_CO2_ABC_MIN_PPM || tmp.base_ppm > DAIKIN_CO2_ABC_MAX_PPM) return false;
    *out = tmp;
    return true;
}

static void co2_abc_nvs_save(bool enabled, uint8_t cycle_days, uint16_t base_ppm)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    co2_abc_nvs_t val = {
        .magic = CO2_ABC_NVS_MAGIC,
        .enabled = enabled ? 1u : 0u,
        .cycle_days = cycle_days,
        .base_ppm = base_ppm,
    };
    if (nvs_set_blob(h, AIRM_NVS_KEY_CO2_ABC, &val, sizeof(val)) == ESP_OK) nvs_commit(h);
    nvs_close(h);
}

static void cm1106_update_abc_cache(const airm_cm1106_abc_t *abc)
{
    xSemaphoreTake(s_data_lock, portMAX_DELAY);
    s_cm_abc = *abc;
    s_cm_abc_valid = true;
    s_readings.co2_abc_valid = true;
    s_readings.co2_abc_enabled = abc->enabled;
    s_readings.co2_abc_days = abc->cycle_days;
    s_readings.co2_abc_ppm = abc->base_ppm;
    xSemaphoreGive(s_data_lock);
}

bool daikin_sensors_query_co2_abc(airm_cm1106_abc_t *out)
{
    if (!s_cm_uart_ok) return false;
    uint8_t cmd[4], resp[10];
    airm_cm1106_build_query_abc(cmd);
    xSemaphoreTake(s_cm_lock, portMAX_DELAY);
    uart_flush_input(CM_UART);
    int wr = uart_write_bytes(CM_UART, cmd, sizeof(cmd));
    int rd = (wr == 4) ? uart_read_bytes(CM_UART, resp, sizeof(resp), pdMS_TO_TICKS(350)) : -1;
    xSemaphoreGive(s_cm_lock);
    airm_cm1106_abc_t abc;
    if (rd <= 0 || !airm_cm1106_parse_abc_resp(resp, (size_t)rd, &abc)) {
        ESP_LOGW(TAG, "CO2 ABC query failed rd=%d", rd);
        return false;
    }
    cm1106_update_abc_cache(&abc);
    if (out) *out = abc;
    return true;
}

static bool cm1106_apply_abc(bool enabled, uint8_t cycle_days, uint16_t base_ppm, bool save_nvs)
{
    if (!s_cm_uart_ok) return false;
    xSemaphoreTake(s_data_lock, portMAX_DELAY);
    bool had_valid = s_cm_abc_valid;
    airm_cm1106_abc_t cfg = s_cm_abc;
    xSemaphoreGive(s_data_lock);
    if (!had_valid) {
        airm_cm1106_abc_t probed;
        if (daikin_sensors_query_co2_abc(&probed)) cfg = probed;
    }
    cfg.enabled = enabled;
    cfg.cycle_days = cycle_days;
    cfg.base_ppm = base_ppm;
    uint8_t cmd[10], resp[4];
    if (!airm_cm1106_build_set_abc(&cfg, cmd)) return false;
    xSemaphoreTake(s_cm_lock, portMAX_DELAY);
    uart_flush_input(CM_UART);
    int wr = uart_write_bytes(CM_UART, cmd, sizeof(cmd));
    int rd = (wr == 10) ? uart_read_bytes(CM_UART, resp, sizeof(resp), pdMS_TO_TICKS(350)) : -1;
    xSemaphoreGive(s_cm_lock);
    if (rd <= 0 || !airm_cm1106_check_set_abc_ack(resp, (size_t)rd)) {
        ESP_LOGW(TAG, "CO2 ABC set failed rd=%d", rd);
        return false;
    }
    if (save_nvs) co2_abc_nvs_save(enabled, cycle_days, base_ppm);
    vTaskDelay(pdMS_TO_TICKS(50));
    if (!daikin_sensors_query_co2_abc(NULL)) {
        cm1106_update_abc_cache(&cfg);
    }
    ESP_LOGI(TAG, "CO2 ABC set ok en=%d days=%u ppm=%u", (int)enabled, cycle_days, base_ppm);
    return true;
}

bool daikin_sensors_set_co2_abc(bool enabled, uint8_t cycle_days, uint16_t base_ppm)
{
    return cm1106_apply_abc(enabled, cycle_days, base_ppm, true);
}

static bool read_ze08(float *hcho_out)
{
    if (!s_ze_uart_ok || PIN_ZE_TX < 0) return false;
    static const uint8_t cmd[9] = { 0xFF, 0x01, 0x86, 0, 0, 0, 0, 0, 0x79 };
    uart_flush_input(ZE_UART);
    if (uart_write_bytes(ZE_UART, cmd, sizeof(cmd)) != 9) return false;
    uint8_t resp[9];
    int rd = uart_read_bytes(ZE_UART, resp, sizeof(resp), pdMS_TO_TICKS(160));
    if (rd != 9) return false;
    return airm_parse_ze08_frame(resp, hcho_out);
}

static void sgp_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(s_sgp_base);
    if (nvs_get_blob(h, AIRM_NVS_KEY_SGP_BASE, &s_sgp_base, &len) == ESP_OK &&
        len == sizeof(s_sgp_base) && s_sgp_base.magic == SGP_BLOB_MAGIC) {
        s_sgp_base_loaded = true;
    } else {
        memset(&s_sgp_base, 0, sizeof(s_sgp_base));
        s_sgp_base_loaded = false;
    }
    nvs_close(h);
}

static void sgp_nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    s_sgp_base.magic = SGP_BLOB_MAGIC;
    if (nvs_set_blob(h, AIRM_NVS_KEY_SGP_BASE, &s_sgp_base, sizeof(s_sgp_base)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static bool sgp_read_words(const uint8_t cmd[2], uint16_t *w0, uint16_t *w1, int nwords)
{
    if (!s_sgp_bus) return false;
    if (!bb_write(s_sgp_bus, ADDR_SGP30, cmd, 2)) return false;
    vTaskDelay(pdMS_TO_TICKS(20));
    uint8_t buf[6];
    size_t need = (size_t)nwords * 3u;
    if (!bb_read(s_sgp_bus, ADDR_SGP30, buf, need)) return false;
    if (airm_sgp30_crc8(buf) != buf[2]) return false;
    if (w0) *w0 = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    if (nwords >= 2) {
        if (airm_sgp30_crc8(buf + 3) != buf[5]) return false;
        if (w1) *w1 = (uint16_t)(((uint16_t)buf[3] << 8) | buf[4]);
    }
    return true;
}

static bool sgp_init_hw(void)
{
    if (!s_sgp_bus) s_sgp_bus = locate_i2c_dev(ADDR_SGP30, "SGP30");
    if (!s_sgp_bus) return false;
    static const uint8_t cmd_feat[2] = { 0x20, 0x2F };
    static const uint8_t cmd_init[2] = { 0x20, 0x03 };
    uint16_t feat = 0;
    if (!sgp_read_words(cmd_feat, &feat, NULL, 1)) return false;
    if (!bb_write(s_sgp_bus, ADDR_SGP30, cmd_init, 2)) return false;
    vTaskDelay(pdMS_TO_TICKS(15));
    s_sgp_ready = true;
    s_sgp_init_us = esp_timer_get_time();
    s_sgp_hum_set = false;
    s_sgp_base_restored = false;
    ESP_LOGI(TAG, "SGP30 init ok feat=0x%04X base_loaded=%d", feat, s_sgp_base_loaded);
    if (s_sgp_base_loaded) {
        uint8_t cmd[8];
        airm_sgp30_build_set_baseline(s_sgp_base.co2_base, s_sgp_base.tvoc_base, cmd);
        if (bb_write(s_sgp_bus, ADDR_SGP30, cmd, sizeof(cmd))) {
            vTaskDelay(pdMS_TO_TICKS(15));
            s_sgp_base_restored = true;
            ESP_LOGI(TAG, "SGP30 baseline restored co2=0x%04X tvoc=0x%04X (%luh)",
                     s_sgp_base.co2_base, s_sgp_base.tvoc_base,
                     (unsigned long)s_sgp_base.hours);
        }
    }
    return true;
}

static void sgp_tick_1hz(bool th_ok, float t_c, float hum_pct,
                         uint16_t *tvoc_ppb_out, float *tvoc_mg_out, uint16_t *flags_io)
{
    int64_t now = esp_timer_get_time();
    if (s_sgp_reset_req) {
        s_sgp_reset_req = false;
        memset(&s_sgp_base, 0, sizeof(s_sgp_base));
        s_sgp_base_loaded = false;
        s_sgp_base_restored = false;
        s_sgp_ready = false;
        s_sgp_retry_us = 0;
        s_last_hour_us = now;
    }
    if (!s_sgp_ready) {
        if (now < s_sgp_retry_us) return;
        s_sgp_retry_us = now + 10000000LL;
        if (!sgp_init_hw()) return;
    }
    if (th_ok) {
        uint16_t ah = airm_sgp30_abs_hum_8_8(t_c, hum_pct);
        if (!s_sgp_hum_set || (ah > s_sgp_last_ah ? ah - s_sgp_last_ah : s_sgp_last_ah - ah) >= 10) {
            uint8_t cmd[5] = { 0x20, 0x61, (uint8_t)(ah >> 8), (uint8_t)ah, 0 };
            cmd[4] = airm_sgp30_crc8(cmd + 2);
            if (bb_write(s_sgp_bus, ADDR_SGP30, cmd, sizeof(cmd))) {
                s_sgp_last_ah = ah;
                s_sgp_hum_set = true;
                vTaskDelay(pdMS_TO_TICKS(15));
            }
        }
    }
    static const uint8_t cmd_meas[2] = { 0x20, 0x08 };
    uint16_t eco2 = 0, tvoc = 0;
    if (!sgp_read_words(cmd_meas, &eco2, &tvoc, 2)) {
        s_sgp_ready = false;
        s_sgp_retry_us = now + 10000000LL;
        return;
    }
    (void)eco2;
    if (now - s_sgp_init_us < 15000000LL) {
        *flags_io = (uint16_t)((*flags_io & ~DAIKIN_F_TVOC) | DAIKIN_F_TVOC_WARMUP);
    } else {
        *flags_io = (uint16_t)((*flags_io & ~DAIKIN_F_TVOC_WARMUP) | DAIKIN_F_TVOC);
        *tvoc_ppb_out = tvoc;
        float scale = (float)s_cfg.tvoc_ug_per_ppb_x10 / 10000.0f;
        *tvoc_mg_out = airm_clamp_gas((float)tvoc * scale);
    }
    if (now - s_last_hour_us >= 3600000000LL) {
        s_last_hour_us = now;
        s_sgp_base.hours++;
        if (s_sgp_base.hours >= 12u) {
            static const uint8_t cmd_base[2] = { 0x20, 0x15 };
            uint16_t b_co2 = 0, b_tvoc = 0;
            if (sgp_read_words(cmd_base, &b_co2, &b_tvoc, 2)) {
                s_sgp_base.co2_base = b_co2;
                s_sgp_base.tvoc_base = b_tvoc;
                s_sgp_base_loaded = true;
                sgp_nvs_save();
                ESP_LOGI(TAG, "SGP30 baseline saved co2=0x%04X tvoc=0x%04X", b_co2, b_tvoc);
            }
        } else {
            sgp_nvs_save();
        }
    }
}

static void sensor_task(void *arg)
{
    (void)arg;
    uint32_t sec = 0;
    bool th_ok = false;
    float t_c = 25.0f, h_pct = 50.0f;

    for (;;) {
        TickType_t tick_start = xTaskGetTickCount();
        int64_t now_us = esp_timer_get_time();

        /* 每 10 秒（及开机第 0 秒）读 HDC1080 与 CM1106 */
        if ((sec % 10u) == 0u) {
            float rt = 0.0f, rh = 0.0f, nt = 0.0f, nh = 0.0f;
            if (read_hdc1080(&rt, &rh, &nt, &nh)) {
                th_ok = true;
                t_c = nt;
                h_pct = nh;
                xSemaphoreTake(s_data_lock, portMAX_DELAY);
                s_readings.raw_temp_c = rt;
                s_readings.raw_hum_pct = rh;
                s_readings.temp_c = nt;
                s_readings.hum_pct = nh;
                s_readings.flags |= DAIKIN_F_TH;
                xSemaphoreGive(s_data_lock);
            }
            uint16_t co2 = 0;
            bool co2_ok = read_cm1106(&co2);
            xSemaphoreTake(s_data_lock, portMAX_DELAY);
            if (now_us < 180000000LL) {
                s_readings.flags = (uint16_t)((s_readings.flags & ~DAIKIN_F_CO2) | DAIKIN_F_CO2_WARMUP);
                if (co2_ok && co2 > 0u) s_readings.co2_ppm = co2;
            } else if (co2_ok) {
                s_readings.co2_ppm = co2;
                s_readings.flags = (uint16_t)((s_readings.flags & ~DAIKIN_F_CO2_WARMUP) | DAIKIN_F_CO2);
            }
            xSemaphoreGive(s_data_lock);
            if (co2_ok && !s_cm_abc_probed) {
                airm_cm1106_abc_t hw;
                if (daikin_sensors_query_co2_abc(&hw)) {
                    s_cm_abc_probed = true;
                    co2_abc_nvs_t saved;
                    if (co2_abc_nvs_load(&saved) &&
                        (hw.enabled != (saved.enabled != 0u) ||
                         hw.cycle_days != saved.cycle_days ||
                         hw.base_ppm != saved.base_ppm)) {
                        ESP_LOGI(TAG, "Restoring NVS CO2 ABC: en=%u days=%u ppm=%u",
                                 saved.enabled, saved.cycle_days, saved.base_ppm);
                        cm1106_apply_abc(saved.enabled != 0u, saved.cycle_days, saved.base_ppm, false);
                    }
                }
            }
        }

        /* 每 2 秒读 PM2105 / PM2005 */
        if ((sec % 2u) == 0u) {
            uint16_t pm25 = 0, pm10 = 0;
            airm_pm_status_t pst = read_pm25(&pm25, &pm10);
            if (pst == AIRM_PM_2105 || pst == AIRM_PM_2005) {
                uint16_t aqi = (s_cfg.aqi_mode == DAIKIN_AQI_MODE_PM25)
                               ? (pm25 > 600u ? 600u : pm25)
                               : airm_pm25_to_iaqi(pm25);
                xSemaphoreTake(s_data_lock, portMAX_DELAY);
                s_readings.pm25_ug_m3 = pm25;
                s_readings.pm10_ug_m3 = pm10;
                s_readings.aqi = aqi;
                s_readings.pm_type = (uint8_t)pst;
                s_readings.flags |= DAIKIN_F_PM25;
                xSemaphoreGive(s_data_lock);
            }
        }

        /* 每 5 秒探测/读取可选 ZE08-CH2O 甲醛传感器 */
        if ((sec % 5u) == 0u && s_cfg.hcho_mode == DAIKIN_HCHO_AUTO) {
            float hcho = 0.0f;
            if (read_ze08(&hcho)) {
                xSemaphoreTake(s_data_lock, portMAX_DELAY);
                s_readings.hcho_mg_m3 = hcho;
                s_readings.flags |= (DAIKIN_F_HCHO | DAIKIN_F_HCHO_DETECTED);
                xSemaphoreGive(s_data_lock);
            }
        }

        /* 每 1 秒严格采样 SGP30 + 更新运行时间 */
        xSemaphoreTake(s_data_lock, portMAX_DELAY);
        th_ok = (s_readings.flags & DAIKIN_F_TH) != 0;
        if (th_ok) {
            t_c = s_readings.temp_c;
            h_pct = s_readings.hum_pct;
        }
        uint16_t s_flags = s_readings.flags;
        xSemaphoreGive(s_data_lock);

        uint16_t t_ppb = 0;
        float t_mg = 0.0f;
        sgp_tick_1hz(th_ok, t_c, h_pct, &t_ppb, &t_mg, &s_flags);

        xSemaphoreTake(s_data_lock, portMAX_DELAY);
        s_readings.flags = (uint16_t)((s_readings.flags & ~(DAIKIN_F_TVOC | DAIKIN_F_TVOC_WARMUP)) |
                                      (s_flags & (DAIKIN_F_TVOC | DAIKIN_F_TVOC_WARMUP)));
        if (s_flags & DAIKIN_F_TVOC) {
            s_readings.tvoc_ppb = t_ppb;
            s_readings.tvoc_mg_m3 = t_mg;
        }
        if (s_cfg.hcho_mode == DAIKIN_HCHO_OFF) {
            s_readings.hcho_mg_m3 = 0.0f;
            s_readings.flags &= ~DAIKIN_F_HCHO;
        }
        s_readings.uptime_sec = (uint32_t)(now_us / 1000000LL);
        s_readings.sgp_hours = s_sgp_base.hours;
        s_readings.sgp_base_valid = s_sgp_base_loaded;
        xSemaphoreGive(s_data_lock);

        sec++;
        vTaskDelayUntil(&tick_start, pdMS_TO_TICKS(1000));
    }
}

static void init_uart_port(uart_port_t port, int tx, int rx)
{
    uart_config_t cfg = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(port, 512, 512, 0, NULL, 0) == ESP_OK &&
        uart_param_config(port, &cfg) == ESP_OK &&
        uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK) {
        if (port == CM_UART) s_cm_uart_ok = true;
        else                 s_ze_uart_ok = true;
    } else {
        ESP_LOGW(TAG, "UART%d init failed", (int)port);
    }
}

void daikin_sensors_init(const daikin_user_cfg_t *cfg)
{
    s_cfg = *cfg;
    s_data_lock = xSemaphoreCreateMutex();
    s_cm_lock = xSemaphoreCreateMutex();
    s_bus_th.lock = xSemaphoreCreateMutex();
    s_bus_pm.lock = (PIN_PM_SDA == PIN_TH_SDA && PIN_PM_SCL == PIN_TH_SCL)
                    ? s_bus_th.lock : xSemaphoreCreateMutex();
    memset(&s_readings, 0, sizeof(s_readings));
    s_readings.co2_ppm = 550;
    s_readings.flags = DAIKIN_F_CO2_WARMUP;

    gpio_config_t led_io = {
        .pin_bit_mask = (1ULL << PIN_LED_CO2) | (1ULL << PIN_LED_TVOC) |
                        (1ULL << PIN_LED_PM25) | (1ULL << PIN_LED_STAT),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led_io);
    gpio_set_level(PIN_LED_CO2, 0);
    gpio_set_level(PIN_LED_TVOC, 0);
    gpio_set_level(PIN_LED_PM25, 0);
    gpio_set_level(PIN_LED_STAT, 0);

    gpio_config_t btn_io = {
        .pin_bit_mask = (1ULL << PIN_BTN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = (PIN_BTN < 34) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&btn_io);
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "RESET button GPIO%d active-low (level=%d)", PIN_BTN, gpio_get_level(PIN_BTN));

    init_uart_port(CM_UART, PIN_CM_TX, PIN_CM_RX);
    if (PIN_ZE_TX >= 0 && PIN_ZE_RX >= 0) {
        init_uart_port(ZE_UART, PIN_ZE_TX, PIN_ZE_RX);
        if (s_ze_uart_ok) {
            static const uint8_t qa[9] = { 0xFF, 0x01, 0x78, 0x41, 0, 0, 0, 0, 0x46 };
            uart_write_bytes(ZE_UART, qa, sizeof(qa));
        }
    }

    sgp_nvs_load();
    s_last_hour_us = esp_timer_get_time();
    s_hdc_bus = locate_i2c_dev(ADDR_HDC1080, "HDC1080");
    s_sgp_bus = locate_i2c_dev(ADDR_SGP30, "SGP30");
    s_pm_bus  = locate_i2c_dev(ADDR_PM25, "PM2x05");

    xTaskCreate(sensor_task, "daikin_sens", 4096, NULL, 4, NULL);
}

void daikin_sensors_apply_cfg(const daikin_user_cfg_t *cfg)
{
    bool th_shifted = false;
    xSemaphoreTake(s_data_lock, portMAX_DELAY);
    int dt = (int)cfg->temp_offset_x10 - (int)s_cfg.temp_offset_x10;
    int dh = (int)cfg->hum_offset_x10 - (int)s_cfg.hum_offset_x10;
    th_shifted = (abs(dt) >= 5 || abs(dh) >= 20);
    s_cfg = *cfg;
    if (s_readings.flags & DAIKIN_F_TH) {
        airm_comp_th(s_readings.raw_temp_c, s_readings.raw_hum_pct,
                     s_cfg.temp_offset_x10, s_cfg.hum_offset_x10,
                     &s_readings.temp_c, &s_readings.hum_pct);
    }
    xSemaphoreGive(s_data_lock);
    if (th_shifted) {
        ESP_LOGI(TAG, "T/H offset shifted (dt=%d dh=%d) -> resetting SGP30 baseline", dt, dh);
        daikin_sensors_reset_tvoc_baseline();
    }
}

void daikin_sensors_get_readings(daikin_readings_t *out)
{
    xSemaphoreTake(s_data_lock, portMAX_DELAY);
    *out = s_readings;
    xSemaphoreGive(s_data_lock);
}

int daikin_sensors_calibrate_co2(uint16_t target_ppm)
{
    if (esp_timer_get_time() < 180000000LL) return 1;
    if (!s_cm_uart_ok) return -1;
    uint8_t cmd[6] = {
        0x11, 0x03, 0x03, (uint8_t)(target_ppm >> 8), (uint8_t)(target_ppm & 0xFFu), 0
    };
    cmd[5] = airm_cm1106_crc(cmd, 5);
    xSemaphoreTake(s_cm_lock, portMAX_DELAY);
    uart_flush_input(CM_UART);
    int wr = uart_write_bytes(CM_UART, cmd, sizeof(cmd));
    uint8_t resp[4];
    int rd = (wr == 6) ? uart_read_bytes(CM_UART, resp, sizeof(resp), pdMS_TO_TICKS(350)) : -1;
    xSemaphoreGive(s_cm_lock);
    if (rd != 4 || resp[0] != 0x16u || resp[1] != 0x01u || resp[2] != 0x03u ||
        resp[3] != airm_cm1106_crc(resp, 3)) {
        ESP_LOGW(TAG, "CO2 calibrate failed rd=%d", rd);
        return -1;
    }
    ESP_LOGI(TAG, "CO2 calibrated to %u ppm", target_ppm);
    return 0;
}

void daikin_sensors_reset_tvoc_baseline(void)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, AIRM_NVS_KEY_SGP_BASE);
        nvs_commit(h);
        nvs_close(h);
    }
    xSemaphoreTake(s_data_lock, portMAX_DELAY);
    s_readings.tvoc_ppb = 0;
    s_readings.tvoc_mg_m3 = 0.0f;
    s_readings.flags = (uint16_t)((s_readings.flags & ~DAIKIN_F_TVOC) | DAIKIN_F_TVOC_WARMUP);
    s_readings.sgp_hours = 0;
    s_readings.sgp_base_valid = false;
    xSemaphoreGive(s_data_lock);
    s_sgp_reset_req = true;
    ESP_LOGI(TAG, "SGP30 baseline cleared");
}

void daikin_sensors_update_leds(const daikin_readings_t *r, bool led_enable,
                                bool portal_mode, bool wake_active, uint8_t hold_stage)
{
    uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    if (hold_stage >= 2u) {
        int on = ((ms / 150u) & 1u) != 0u;
        gpio_set_level(PIN_LED_CO2, on);
        gpio_set_level(PIN_LED_TVOC, on);
        gpio_set_level(PIN_LED_PM25, on);
        gpio_set_level(PIN_LED_STAT, on);
        return;
    }
    if (hold_stage == 1u) {
        gpio_set_level(PIN_LED_CO2, 1);
        gpio_set_level(PIN_LED_TVOC, 1);
        gpio_set_level(PIN_LED_PM25, 1);
        gpio_set_level(PIN_LED_STAT, 0);
        return;
    }
    if (portal_mode) {
        gpio_set_level(PIN_LED_CO2, 0);
        gpio_set_level(PIN_LED_TVOC, 0);
        gpio_set_level(PIN_LED_PM25, 0);
        gpio_set_level(PIN_LED_STAT, ((ms / 500u) & 1u) != 0u);
        return;
    }
    if (!led_enable) {
        gpio_set_level(PIN_LED_CO2, 0);
        gpio_set_level(PIN_LED_TVOC, 0);
        gpio_set_level(PIN_LED_PM25, 0);
        gpio_set_level(PIN_LED_STAT, wake_active ? (((ms / 300u) & 1u) != 0u) : 0);
        return;
    }
    bool hi_co2  = (r->flags & DAIKIN_F_CO2)  && (r->co2_ppm >= 1000u);
    bool hi_pm   = (r->flags & DAIKIN_F_PM25) && (r->pm25_ug_m3 >= 50u);
    bool hi_tvoc = ((r->flags & DAIKIN_F_TVOC) && (r->tvoc_mg_m3 >= 0.60f)) ||
                   ((r->flags & DAIKIN_F_HCHO) && (r->hcho_mg_m3 >= 0.08f));
    gpio_set_level(PIN_LED_CO2, hi_co2 ? 1 : 0);
    gpio_set_level(PIN_LED_TVOC, hi_tvoc ? 1 : 0);
    gpio_set_level(PIN_LED_PM25, hi_pm ? 1 : 0);
    gpio_set_level(PIN_LED_STAT, wake_active ? (((ms / 300u) & 1u) != 0u) : (!hi_co2 && !hi_pm && !hi_tvoc));
}

bool daikin_button_read_pressed(void)
{
    return gpio_get_level(PIN_BTN) == 0;
}

void daikin_sensors_flash_cal_result(bool ok)
{
    int count = ok ? 3 : 2;
    uint32_t on_ms = ok ? 120u : 450u;
    uint32_t off_ms = ok ? 120u : 350u;
    for (int i = 0; i < count; i++) {
        gpio_set_level(PIN_LED_CO2, 1);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        gpio_set_level(PIN_LED_CO2, 0);
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#include "airm_logic.h"
#include "daikin_config.h"
#include "daikin_sensors.h"
#include "esp_efuse.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gatt_miot.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "maint_portal.h"
#include "miot_ble/miot_auth.h"
#include "miot_ble/miot_beacon.h"
#include "miot_ble/miot_device.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

void miot_port_esp32_crypto_init(void);

static const char *TAG = "DAIKIN_AIRM";
#define WAKE_WINDOW_MS      120000u
#define FCNT_RESERVE_STEP   256u

static daikin_user_cfg_t s_cfg;
static uint8_t s_base_mac[6];
static uint8_t s_bt_mac[6];
static uint8_t s_mac_air[6];

static miot_auth_t   s_auth;
static miot_device_t s_dev;
static miot_port_t   s_port;

static airm_sched_t  s_sched;
static airm_btn_t    s_btn;

static uint32_t s_fcnt;
static uint32_t s_fcnt_reserved_end;
static uint8_t  s_frame[32];
static uint8_t  s_flen;
static uint32_t s_wake_until;
static uint32_t s_solicit_until;
static int      s_logged_in;
static uint32_t s_login_cnt;
static int      s_was_bound;
static volatile bool s_portal_req;

static float    p_temp = 0.0f;
static float    p_hum  = 0.0f;
static uint16_t p_aqi  = 0;
static float    p_tvoc = 0.0f;
static uint16_t p_co2  = 0;
static float    p_hcho = 0.0f;
static uint8_t  p_light_buzz = 1;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000LL); }
static bool win_active(void) { return s_wake_until && (int32_t)(s_wake_until - now_ms()) > 0; }
static bool solicit_active(void) { return s_solicit_until && (int32_t)(s_solicit_until - now_ms()) > 0; }
static uint32_t port_time_now(void *u) { (void)u; return now_ms(); }

static void save_cfg_nvs(const daikin_user_cfg_t *cfg)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, AIRM_NVS_KEY_CFG, cfg, sizeof(*cfg)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static void init_nvs_and_cfg(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS init err=0x%x -> erasing NVS", (unsigned)err);
        nvs_flash_erase();
        nvs_flash_init();
    }
    bool valid = false;
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_cfg);
        if (nvs_get_blob(h, AIRM_NVS_KEY_CFG, &s_cfg, &len) == ESP_OK &&
            len == sizeof(s_cfg) && s_cfg.magic == AIRM_MIGRATION_MAGIC) {
            valid = true;
        }
        nvs_close(h);
    }
    if (!valid) {
        ESP_LOGW(TAG, "未检测到本固件迁移标记 -> 自动格式化旧 NVS 分区以确保米家干净识别！");
        nvs_flash_erase();
        nvs_flash_init();
        daikin_cfg_set_defaults(&s_cfg);
        save_cfg_nvs(&s_cfg);
    } else if (s_cfg.co2_cal_ppm < DAIKIN_CO2_CAL_MIN_PPM ||
               s_cfg.co2_cal_ppm > DAIKIN_CO2_CAL_MAX_PPM) {
        s_cfg.co2_cal_ppm = 420u;
    }
}

static void fcnt_init(void)
{
    uint32_t base = 1;
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_get_u32(h, AIRM_NVS_KEY_FCNT, &base) != ESP_OK || base == 0u) base = 1u;
        s_fcnt = base;
        s_fcnt_reserved_end = base + FCNT_RESERVE_STEP;
        nvs_set_u32(h, AIRM_NVS_KEY_FCNT, s_fcnt_reserved_end);
        nvs_commit(h);
        nvs_close(h);
    } else {
        s_fcnt = 1;
        s_fcnt_reserved_end = 1 + FCNT_RESERVE_STEP;
    }
}

static void fcnt_advance(void)
{
    s_fcnt++;
    if (s_fcnt >= s_fcnt_reserved_end) {
        s_fcnt_reserved_end = s_fcnt + FCNT_RESERVE_STEP;
        nvs_handle_t h;
        if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u32(h, AIRM_NVS_KEY_FCNT, s_fcnt_reserved_end);
            nvs_commit(h);
            nvs_close(h);
        }
    }
}

static void id_save(void *user, const miot_auth_identity_t *id)
{
    (void)user;
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, AIRM_NVS_KEY_ID, id, sizeof(*id)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
    ESP_LOGI(TAG, "绑定身份已保存 did=%02X%02X%02X%02X",
             id->did[0], id->did[1], id->did[2], id->did[3]);
}

static bool id_load(void *user, miot_auth_identity_t *id)
{
    (void)user;
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = sizeof(*id);
    esp_err_t err = nvs_get_blob(h, AIRM_NVS_KEY_ID, id, &len);
    nvs_close(h);
    return err == ESP_OK && len == sizeof(*id);
}

static void port_log(void *user, int level, const char *tag, const char *fmt, ...)
{
    (void)user;
    va_list ap;
    va_start(ap, fmt);
    char buf[192];
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (level == MIOT_LOG_ERROR)     ESP_LOGE(tag, "%s", buf);
    else if (level == MIOT_LOG_WARN) ESP_LOGW(tag, "%s", buf);
    else                             ESP_LOGI(tag, "%s", buf);
}

static int port_random(void *user, uint8_t *out, size_t len)
{
    (void)user;
    esp_fill_random(out, len);
    return 0;
}

static miot_prop_t s_props[] = {
    { 3, 1001, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &p_temp, 0, 0, NULL, "temperature" },
    { 3, 1008, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &p_hum,  0, 0, NULL, "humidity" },
    { 3, 1028, MIOT_TYPE_U16,   MIOT_PROP_R,  2, &p_aqi,  0, 600, NULL, "aqi" },
    { 3, 1031, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &p_tvoc, 0, 0, NULL, "tvoc" },
    { 3, 1029, MIOT_TYPE_U16,   MIOT_PROP_R,  2, &p_co2,  0, 8000, NULL, "co2" },
    { 3, 1030, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &p_hcho, 0, 0, NULL, "hcho" },
    { 4, 2,    MIOT_TYPE_U8,    MIOT_PROP_RW, 1, &p_light_buzz, 0, 255, NULL, "light_buzz" },
};

static void sync_prop_vars(const daikin_readings_t *r)
{
    if (r->flags & DAIKIN_F_TH) {
        p_temp = r->temp_c;
        p_hum  = r->hum_pct;
    }
    if (r->flags & DAIKIN_F_PM25) {
        p_aqi = r->aqi > 600u ? 600u : r->aqi;
    }
    if (r->co2_ppm > 0u) {
        p_co2 = r->co2_ppm > 8000u ? 8000u : r->co2_ppm;
    }
    if (r->flags & DAIKIN_F_TVOC) {
        p_tvoc = airm_clamp_gas(r->tvoc_mg_m3);
    }
    p_hcho = airm_clamp_gas(r->hcho_mg_m3);
}

static void push_all_props(void)
{
    if (!s_auth.logged_in || !gatt_miot_is_connected()) return;
    static miot_spec_value_t v[6];
    memset(v, 0, sizeof(v));
    v[0].siid = 3; v[0].piid = 1001; v[0].type = MIOT_TYPE_FLOAT; v[0].val.f = p_temp;
    v[1].siid = 3; v[1].piid = 1008; v[1].type = MIOT_TYPE_FLOAT; v[1].val.f = p_hum;
    v[2].siid = 3; v[2].piid = 1028; v[2].type = MIOT_TYPE_U16;   v[2].val.u16 = p_aqi;
    v[3].siid = 3; v[3].piid = 1031; v[3].type = MIOT_TYPE_FLOAT; v[3].val.f = p_tvoc;
    v[4].siid = 3; v[4].piid = 1029; v[4].type = MIOT_TYPE_U16;   v[4].val.u16 = p_co2;
    v[5].siid = 3; v[5].piid = 1030; v[5].type = MIOT_TYPE_FLOAT; v[5].val.f = p_hcho;
    miot_device_send_props_changed(&s_dev, v, 6);
}

static size_t encode_slot(uint8_t *objs, uint8_t slot)
{
    switch (slot) {
    case AIRM_SLOT_TEMP: return miot_beacon_obj_f32(objs, AIRM_MB_OBJ_TEMP, p_temp);
    case AIRM_SLOT_HUM:  return miot_beacon_obj_f32(objs, AIRM_MB_OBJ_HUM,  p_hum);
    case AIRM_SLOT_AQI:  return miot_beacon_obj_u16(objs, AIRM_MB_OBJ_AQI,  p_aqi);
    case AIRM_SLOT_TVOC: return miot_beacon_obj_f32(objs, AIRM_MB_OBJ_TVOC, p_tvoc);
    case AIRM_SLOT_CO2:  return miot_beacon_obj_u16(objs, AIRM_MB_OBJ_CO2,  p_co2);
    default:             return miot_beacon_obj_f32(objs, AIRM_MB_OBJ_HCHO, p_hcho);
    }
}

static int build_frame(uint8_t slot)
{
    miot_beacon_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.pid = AIRM_PID;
    memcpy(cfg.mac_air, s_mac_air, 6);

    if (!s_auth.bound) {
        int fl = miot_beacon_frame_hello(&cfg, s_fcnt, 2, s_frame, sizeof(s_frame));
        if (fl < 0) {
            ESP_LOGE(TAG, "build_frame hello err=%d", fl);
            return fl;
        }
        s_frame[1] = 0x2A;
        s_flen = (uint8_t)fl;
        return fl;
    }

    memcpy(cfg.beacon_key, s_auth.id.bind_key, 16);
    uint8_t objs[16];
    size_t n = encode_slot(objs, slot);
    int fl = miot_beacon_frame_v5_nomac(&cfg, s_fcnt, objs, n, s_frame, sizeof(s_frame));
    if (fl < 0) {
        ESP_LOGE(TAG, "build_frame v5 err=%d", fl);
        return fl;
    }
    if (solicit_active()) s_frame[1] = 0x5B;
    s_flen = (uint8_t)fl;
    return fl;
}

static int gap_event_cb(struct ble_gap_event *event, void *arg);

static void adv_start(void)
{
    if (ble_gap_adv_active() || gatt_miot_is_connected() || maint_portal_is_active()) return;
    static const ble_uuid16_t uuid_fe95 = BLE_UUID16_INIT(0xFE95);

    uint8_t sd[32];
    int n = 0;
    sd[n++] = 0x95; sd[n++] = 0xFE;
    memcpy(sd + n, s_frame, s_flen);
    n += s_flen;

    struct ble_hs_adv_fields f;
    memset(&f, 0, sizeof(f));
    f.uuids16 = &uuid_fe95;
    f.num_uuids16 = 1;
    f.uuids16_is_complete = 1;
    f.svc_data_uuid16 = sd;
    f.svc_data_uuid16_len = (uint8_t)n;
    if (ble_gap_adv_set_fields(&f) != 0) return;

    static uint8_t mfr[16];
    int m = 0;
    mfr[m++] = 0x8F; mfr[m++] = 0x03;
    mfr[m++] = 0x30;
    mfr[m++] = (uint8_t)(s_auth.bound ? 0x29 : 0x28);
    mfr[m++] = (uint8_t)(AIRM_PID & 0xFF);
    mfr[m++] = (uint8_t)(AIRM_PID >> 8);
    mfr[m++] = (uint8_t)s_fcnt;
    for (int i = 0; i < 6; i++) mfr[m++] = s_mac_air[i];
    mfr[m++] = 0x08;
    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.name = (const uint8_t *)AIRM_BLE_NAME;
    rsp.name_len = sizeof(AIRM_BLE_NAME) - 1;
    rsp.name_is_complete = 1;
    rsp.mfg_data = mfr;
    rsp.mfg_data_len = (uint8_t)m;
    ble_gap_adv_rsp_set_fields(&rsp);

    struct ble_gap_adv_params p;
    memset(&p, 0, sizeof(p));
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    if (win_active() || s_sched.ev_left > 0) {
        p.itvl_min = 48; p.itvl_max = 80;
    } else {
        p.itvl_min = 160;
        p.itvl_max = s_auth.bound ? 160 : 320;
    }
    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &p, gap_event_cb, NULL);
}

static void adv_refresh(void)
{
    if (gatt_miot_is_connected() || maint_portal_is_active()) return;
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    adv_start();
}

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            gatt_miot_on_connect(event->connect.conn_handle, BLE_ATT_MTU_DFLT);
            ble_gap_adv_stop();
            struct ble_gap_upd_params up = {
                .itvl_min = 6,
                .itvl_max = 16,
                .latency = 0,
                .supervision_timeout = 400,
            };
            ble_gap_update_params(event->connect.conn_handle, &up);
#if MYNEWT_VAL(BLE_GATT_CLIENT)
            ble_gattc_exchange_mtu(event->connect.conn_handle, NULL, NULL);
#endif
        } else {
            adv_start();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        gatt_miot_on_disconnect();
        miot_auth_on_disconnect(&s_auth);
        miot_device_session_reset(&s_dev);
        s_logged_in = 0;
        if (s_auth.bound != s_was_bound) {
            s_was_bound = s_auth.bound;
            build_frame(AIRM_SLOT_TEMP);
        }
        adv_start();
        return 0;
    case BLE_GAP_EVENT_MTU:
        gatt_miot_on_mtu(event->mtu.value);
        return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "App 订阅 attr=%u notify=%d",
                 event->subscribe.attr_handle, event->subscribe.cur_notify);
        gatt_miot_on_subscribe(event->subscribe.attr_handle,
                               event->subscribe.cur_notify);
        return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        adv_start();
        return 0;
    default:
        return 0;
    }
}

static void on_sync(void)
{
    uint8_t addr[6];
    if (ble_hs_util_ensure_addr(0) == 0 &&
        ble_hs_id_copy_addr(BLE_ADDR_PUBLIC, addr, NULL) == 0) {
        memcpy(s_mac_air, addr, 6);
        for (int i = 0; i < 6; i++) s_bt_mac[i] = addr[5 - i];
    } else {
        esp_read_mac(s_bt_mac, ESP_MAC_BT);
        for (int i = 0; i < 6; i++) s_mac_air[i] = s_bt_mac[5 - i];
    }
    ESP_LOGI(TAG, "树色 v%s BLE 就绪 MAC=%02X:%02X:%02X:%02X:%02X:%02X %s",
             AIRM_FW_VERSION,
             s_bt_mac[0], s_bt_mac[1], s_bt_mac[2], s_bt_mac[3], s_bt_mac[4], s_bt_mac[5],
             s_auth.bound ? "已绑定" : "未绑定(可添加)");
    gatt_miot_dump_handles();
    build_frame(AIRM_SLOT_TEMP);
    adv_start();
    s_was_bound = s_auth.bound;
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void erase_ident_only(void)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, AIRM_NVS_KEY_ID);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void cli_task(void *arg)
{
    (void)arg;
    char line[64];
    for (;;) {
        if (fgets(line, sizeof(line), stdin) == NULL) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        for (char *p = line; *p; p++) {
            if (*p == '\r' || *p == '\n') { *p = '\0'; break; }
        }
        if (!strcmp(line, "info")) {
            daikin_readings_t r;
            daikin_sensors_get_readings(&r);
            ESP_LOGI(TAG, "MAC=%02X:%02X:%02X:%02X:%02X:%02X bound=%d T=%.1f H=%.1f PM25=%u AQI=%u CO2=%u TVOC=%.3f HCHO=%.3f",
                     s_bt_mac[0], s_bt_mac[1], s_bt_mac[2], s_bt_mac[3], s_bt_mac[4], s_bt_mac[5],
                     s_auth.bound, r.temp_c, r.hum_pct, r.pm25_ug_m3, r.aqi, r.co2_ppm,
                     r.tvoc_mg_m3, r.hcho_mg_m3);
        } else if (!strcmp(line, "cal")) {
            daikin_sensors_calibrate_co2(s_cfg.co2_cal_ppm);
        } else if (!strncmp(line, "cal ", 4)) {
            uint16_t ppm = 0;
            if (airm_parse_co2_cal_ppm(line + 4, &ppm)) {
                s_cfg.co2_cal_ppm = ppm;
                save_cfg_nvs(&s_cfg);
                daikin_sensors_apply_cfg(&s_cfg);
                daikin_sensors_calibrate_co2(ppm);
            } else {
                ESP_LOGW(TAG, "CO2校准基准须为 %u~%u ppm 整数",
                         DAIKIN_CO2_CAL_MIN_PPM, DAIKIN_CO2_CAL_MAX_PPM);
            }
        } else if (!strncmp(line, "cal_th ", 7)) {
            char *p = line + 7;
            while (*p == ' ') p++;
            char *sp = strchr(p, ' ');
            float tt = 0.0f, th = 0.0f;
            daikin_readings_t r;
            daikin_sensors_get_readings(&r);
            int16_t toff = 0, hoff = 0;
            if (sp) { *sp++ = '\0'; }
            if (!sp || !airm_parse_float_range(p, -20.0f, 60.0f, &tt) ||
                !airm_parse_float_range(sp, 1.0f, 99.0f, &th) ||
                !(r.flags & DAIKIN_F_TH) ||
                !airm_solve_th_cal(r.raw_temp_c, r.raw_hum_pct, tt, th, &toff, &hoff)) {
                ESP_LOGW(TAG, "cal_th 失败: 用法 cal_th <T -20..60> <RH 1..99>");
            } else {
                s_cfg.temp_offset_x10 = toff;
                s_cfg.hum_offset_x10 = hoff;
                save_cfg_nvs(&s_cfg);
                daikin_sensors_apply_cfg(&s_cfg);
                ESP_LOGI(TAG, "cal_th OK temp_off=%d hum_off=%d", (int)toff, (int)hoff);
            }
        } else if (!strcmp(line, "co2_abc")) {
            airm_cm1106_abc_t abc;
            if (daikin_sensors_query_co2_abc(&abc)) {
                ESP_LOGI(TAG, "CO2 ABC: %s days=%u ppm=%u (df1=0x%02X df6=0x%02X)",
                         abc.enabled ? "ON" : "OFF", abc.cycle_days, abc.base_ppm, abc.df1, abc.df6);
            } else {
                ESP_LOGW(TAG, "co2_abc 查询失败");
            }
        } else if (!strncmp(line, "co2_abc ", 8)) {
            char *t1 = strtok(line + 8, " ");
            char *t2 = strtok(NULL, " ");
            char *t3 = strtok(NULL, " ");
            daikin_readings_t r;
            daikin_sensors_get_readings(&r);
            long days = r.co2_abc_valid ? r.co2_abc_days : 7;
            long ppm = r.co2_abc_valid ? r.co2_abc_ppm : 400;
            bool en_ok = (t1 && (!strcmp(t1, "on") || !strcmp(t1, "off")));
            bool ok = en_ok;
            if (ok && t2) {
                char *e2 = NULL;
                days = strtol(t2, &e2, 10);
                ok = (t2[0] && e2 && !*e2 && days >= DAIKIN_CO2_ABC_MIN_DAYS && days <= DAIKIN_CO2_ABC_MAX_DAYS);
            }
            if (ok && t3) {
                char *e3 = NULL;
                ppm = strtol(t3, &e3, 10);
                ok = (t3[0] && e3 && !*e3 && ppm >= DAIKIN_CO2_ABC_MIN_PPM && ppm <= DAIKIN_CO2_ABC_MAX_PPM);
            }
            if (!ok) {
                ESP_LOGW(TAG, "用法: co2_abc [on|off [days 1..30] [ppm 400..500]]");
            } else {
                bool res = daikin_sensors_set_co2_abc(!strcmp(t1, "on"), (uint8_t)days, (uint16_t)ppm);
                ESP_LOGI(TAG, "co2_abc set %s (%ldd/%ldppm): %s", t1, days, ppm, res ? "OK" : "FAIL");
            }
        } else if (!strcmp(line, "reset_tvoc")) {
            daikin_sensors_reset_tvoc_baseline();
        } else if (!strcmp(line, "portal")) {
            s_portal_req = true;
        } else if (!strcmp(line, "mac_next")) {
            s_cfg.mac_idx++;
            save_cfg_nvs(&s_cfg);
            erase_ident_only();
            esp_restart();
        } else if (!strcmp(line, "unbind")) {
            erase_ident_only();
            esp_restart();
        } else if (!strcmp(line, "factory")) {
            nvs_flash_erase();
            esp_restart();
        } else if (!strcmp(line, "reboot")) {
            esp_restart();
        } else if (!strcmp(line, "help")) {
            ESP_LOGI(TAG, "CLI: info | cal [400..1500] | cal_th <T> <RH> | co2_abc [on|off [days] [ppm]] | reset_tvoc | portal | mac_next | unbind | factory | reboot");
        }
    }
}

static void init_ble_stack(void)
{
    memset(&s_port, 0, sizeof(s_port));
    s_port.send_notify = gatt_miot_notify_spec;
    s_port.time_now    = port_time_now;
    s_port.random      = port_random;
    s_port.log         = port_log;

    miot_device_init(&s_dev, &s_port);
    miot_device_attach(&s_dev, s_props, sizeof(s_props) / sizeof(s_props[0]),
                       NULL, NULL, NULL);

    miot_auth_port_t ap;
    memset(&ap, 0, sizeof(ap));
    ap.notify_0010 = gatt_miot_notify_auth_0010;
    ap.notify_0019 = gatt_miot_notify_auth_0019;
    ap.save        = id_save;
    ap.load        = id_load;
    ap.random      = port_random;
    miot_auth_init(&s_auth, &ap);
    miot_auth_prepare(&s_auth);

    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed");
        return;
    }
    esp_log_level_set("NimBLE", ESP_LOG_WARN);
    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(AIRM_BLE_NAME);
    gatt_miot_set_pid(AIRM_PID);
    gatt_miot_register_svcs();
    gatt_miot_bind(&s_auth, &s_dev);
    ble_att_set_preferred_mtu(247);
    nimble_port_freertos_init(host_task);
}

static void handle_btn_event(airm_btn_event_t ev, uint32_t t)
{
    if (ev == AIRM_BTN_CLICK_1) {
        if (maint_portal_is_active()) { esp_restart(); }
        s_wake_until = t + WAKE_WINDOW_MS;
        s_solicit_until = t + WAKE_WINDOW_MS;
        ESP_LOGI(TAG, "短按1下 -> 唤醒 120s BLE 连接窗口");
        if (build_frame(AIRM_SLOT_TEMP) >= 0) adv_refresh();
    } else if (ev == AIRM_BTN_CLICK_2) {
        if (!maint_portal_is_active()) {
            ESP_LOGW(TAG, "短按2下 -> 开启 Wi-Fi 维护门户");
            s_portal_req = true;
        }
    } else if (ev == AIRM_BTN_CLICK_4) {
        ESP_LOGW(TAG, "连按4下 -> 触发 CO2 手动校准 (%u ppm)", s_cfg.co2_cal_ppm);
        int rc = daikin_sensors_calibrate_co2(s_cfg.co2_cal_ppm);
        daikin_sensors_flash_cal_result(rc == 0);
    } else if (ev == AIRM_BTN_HOLD_2S) {
        ESP_LOGW(TAG, "长按 2 秒 -> 仅清除米家绑定并重启");
        erase_ident_only();
        esp_restart();
    } else if (ev == AIRM_BTN_HOLD_5S) {
        ESP_LOGW(TAG, "长按 5 秒 -> 全片清空 NVS 恢复出厂");
        nvs_flash_erase();
        esp_restart();
    }
}

void app_main(void)
{
    init_nvs_and_cfg();
    fcnt_init();

    uint8_t efuse_mac[6];
    esp_efuse_mac_get_default(efuse_mac);
    airm_derive_base_mac(efuse_mac, s_cfg.mac_idx, s_base_mac);
    esp_base_mac_addr_set(s_base_mac);
    esp_read_mac(s_bt_mac, ESP_MAC_BT);
    for (int i = 0; i < 6; i++) s_mac_air[i] = s_bt_mac[5 - i];

    daikin_sensors_init(&s_cfg);
    if (daikin_button_read_pressed()) {
        for (int i = 0; i < 60 && daikin_button_read_pressed(); i++) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (daikin_button_read_pressed()) {
            ESP_LOGW(TAG, "开机按住 RESET 3 秒 -> 启动急救 Wi-Fi 维护门户");
            s_portal_req = true;
        }
    }

    uint32_t t_boot = now_ms();
    s_wake_until = t_boot + WAKE_WINDOW_MS;
    miot_port_esp32_crypto_init();
    init_ble_stack();

    airm_sched_init(&s_sched, t_boot);
    airm_btn_init_state(&s_btn, daikin_button_read_pressed());
    xTaskCreate(cli_task, "cli", 3072, NULL, 3, NULL);

    uint32_t last_sens = t_boot, last_gatt = t_boot, last_adv_wd = t_boot;
    uint32_t next_login_push = 0;
    int login_pushes_left = 0;
    bool win_was = true, sol_was = false;

    for (;;) {
        uint32_t t = now_ms();
        airm_btn_event_t ev = airm_btn_tick(&s_btn, t, daikin_button_read_pressed());
        if (ev != AIRM_BTN_NONE) handle_btn_event(ev, t);

        daikin_readings_t r;
        daikin_sensors_get_readings(&r);
        daikin_sensors_update_leds(&r, s_cfg.led_enable != 0, maint_portal_is_active(),
                                   win_active(), airm_btn_hold_stage(&s_btn, t));

        if (s_portal_req && !maint_portal_is_active()) {
            s_portal_req = false;
            char did_disp[32] = "none";
            if (s_auth.bound) {
                airm_format_did_display(s_auth.id.did, did_disp, sizeof(did_disp));
            }
            maint_portal_start(&s_cfg, s_bt_mac, s_auth.bound, did_disp, s_login_cnt);
        }

        if (!maint_portal_is_active()) {
            miot_auth_poll(&s_auth, t);
            if (s_auth.logged_in && !s_logged_in) {
                s_logged_in = 1;
                s_login_cnt++;
                miot_device_set_session_keys(&s_dev, miot_auth_session_keys(&s_auth));
                sync_prop_vars(&r);
                last_gatt = t;
                login_pushes_left = 3;
                next_login_push = t + 350u;
            }
            if (login_pushes_left > 0 && (int32_t)(t - next_login_push) >= 0) {
                sync_prop_vars(&r);
                push_all_props();
                login_pushes_left--;
                next_login_push = t + ((login_pushes_left == 2) ? 650u : 1000u);
            }
            if (s_auth.bound != s_was_bound) {
                s_was_bound = s_auth.bound;
                if (build_frame(AIRM_SLOT_TEMP) >= 0) adv_refresh();
            }
            bool win_now = win_active(), sol_now = solicit_active();
            if (((win_was && !win_now) || (sol_was && !sol_now)) &&
                build_frame(AIRM_SLOT_TEMP) >= 0) adv_refresh();
            win_was = win_now; sol_was = sol_now;

            if ((uint32_t)(t - last_sens) >= 2000u) {
                last_sens = t;
                sync_prop_vars(&r);
                if ((r.flags & DAIKIN_F_TH) != 0 || (uint32_t)(t - t_boot) >= 4000u) {
                    airm_sched_update_values(&s_sched, t, p_temp, p_hum, p_aqi, p_tvoc, p_co2,
                                             p_hcho, (r.flags & DAIKIN_F_TVOC) != 0);
                }
            }
            if (gatt_miot_is_connected() && s_logged_in && (uint32_t)(t - last_gatt) >= 4000u) {
                last_gatt = t;
                sync_prop_vars(&r);
                push_all_props();
            }
            uint8_t slot = 0; bool is_ev = false;
            if (airm_sched_next(&s_sched, t, gatt_miot_is_connected(), &slot, &is_ev)) {
                (void)is_ev;
                fcnt_advance();
                if (build_frame(slot) >= 0) adv_refresh();
            }
            if ((uint32_t)(t - last_adv_wd) >= 2000u) {
                last_adv_wd = t;
                if (!gatt_miot_is_connected() && !ble_gap_adv_active()) {
                    adv_start();
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

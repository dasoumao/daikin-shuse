#include "airm_logic.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void airm_derive_base_mac(const uint8_t efuse_mac[6], uint8_t mac_idx, uint8_t out_base[6])
{
    uint8_t b5 = efuse_mac[5];
    /* ESP32 四MAC模式下 BT MAC = base[5] + 2，保证 +2 后绝不向 b4 进位冲突 */
    if (b5 > 0xFCu) b5 = (uint8_t)(b5 - 4u);
    out_base[0] = 0x10;
    out_base[1] = 0x00;
    out_base[2] = (uint8_t)(0x3Bu ^ mac_idx);
    out_base[3] = efuse_mac[3];
    out_base[4] = efuse_mac[4];
    out_base[5] = b5;
}

void airm_base_to_bt_air_mac(const uint8_t base_mac[6], uint8_t out_air[6])
{
    uint8_t bt[6];
    memcpy(bt, base_mac, 6);
    bt[5] = (uint8_t)(bt[5] + 2u); /* ESP_MAC_BT offset in universal 4-MAC mode */
    for (int i = 0; i < 6; i++) {
        out_air[i] = bt[5 - i];
    }
}

float airm_clamp_gas(float val)
{
    if (isnan(val) || isinf(val) || val < 0.0f) return 0.0f;
    if (val > 2.0f) return 2.0f;
    return val;
}

static float magnus_es(float t_c)
{
    return expf(17.62f * t_c / (243.12f + t_c));
}

void airm_comp_th(float t_raw, float rh_raw, int16_t temp_off_x10, int16_t hum_off_x10,
                  float *t_out, float *h_out)
{
    float t_comp = t_raw - (float)temp_off_x10 / 10.0f;
    float h_comp = rh_raw * magnus_es(t_raw) / magnus_es(t_comp);
    h_comp += (float)hum_off_x10 / 10.0f;
    if (h_comp < 0.0f) h_comp = 0.0f;
    if (h_comp > 100.0f) h_comp = 100.0f;
    if (t_out) *t_out = t_comp;
    if (h_out) *h_out = h_comp;
}

uint16_t airm_sgp30_abs_hum_8_8(float t_c, float rh_pct)
{
    if (rh_pct < 0.0f) rh_pct = 0.0f;
    if (rh_pct > 100.0f) rh_pct = 100.0f;
    float vapor = rh_pct * 0.06112f * magnus_es(t_c);
    float abs_gm3 = 216.7f * vapor / (273.15f + t_c);
    float scaled = abs_gm3 * 256.0f + 0.5f;
    if (scaled < 0.0f) return 0;
    if (scaled > 65535.0f) return 65535u;
    return (uint16_t)scaled;
}

uint8_t airm_sgp30_crc8(const uint8_t data[2])
{
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x31u : 0x00u));
        }
    }
    return crc;
}

void airm_sgp30_build_set_baseline(uint16_t eco2_base, uint16_t tvoc_base, uint8_t out_cmd[8])
{
    if (!out_cmd) return;
    /* SGP30 0x2015 读回顺序为 [eCO2, TVOC]，但 0x201E 写回顺序规定相反：[TVOC, eCO2] */
    out_cmd[0] = 0x20u;
    out_cmd[1] = 0x1Eu;
    out_cmd[2] = (uint8_t)(tvoc_base >> 8);
    out_cmd[3] = (uint8_t)(tvoc_base & 0xFFu);
    out_cmd[4] = airm_sgp30_crc8(out_cmd + 2);
    out_cmd[5] = (uint8_t)(eco2_base >> 8);
    out_cmd[6] = (uint8_t)(eco2_base & 0xFFu);
    out_cmd[7] = airm_sgp30_crc8(out_cmd + 5);
}
uint8_t airm_cm1106_crc(const uint8_t *buf, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) sum += buf[i];
    return (uint8_t)(256u - sum);
}

void airm_cm1106_build_query_abc(uint8_t out_cmd[4])
{
    if (!out_cmd) return;
    out_cmd[0] = 0x11u;
    out_cmd[1] = 0x01u;
    out_cmd[2] = 0x0Fu;
    out_cmd[3] = airm_cm1106_crc(out_cmd, 3);
}

bool airm_cm1106_parse_abc_resp(const uint8_t *resp, size_t len, airm_cm1106_abc_t *out)
{
    if (!resp || len != 10u || !out) return false;
    if (resp[0] != 0x16u || resp[1] != 0x07u || resp[2] != 0x0Fu) return false;
    if (resp[9] != airm_cm1106_crc(resp, 9u)) return false;
    if (resp[4] != 0x00u && resp[4] != 0x02u) return false;
    out->df1 = resp[3];
    out->enabled = (resp[4] == 0x00u);
    out->cycle_days = resp[5];
    out->base_ppm = (uint16_t)(((uint16_t)resp[6] << 8) | resp[7]);
    out->df6 = resp[8];
    return true;
}

bool airm_cm1106_build_set_abc(const airm_cm1106_abc_t *cfg, uint8_t out_cmd[10])
{
    if (!cfg || !out_cmd) return false;
    if (cfg->cycle_days < DAIKIN_CO2_ABC_MIN_DAYS ||
        cfg->cycle_days > DAIKIN_CO2_ABC_MAX_DAYS) return false;
    if (cfg->base_ppm < DAIKIN_CO2_ABC_MIN_PPM ||
        cfg->base_ppm > DAIKIN_CO2_ABC_MAX_PPM) return false;
    out_cmd[0] = 0x11u;
    out_cmd[1] = 0x07u;
    out_cmd[2] = 0x10u;
    out_cmd[3] = cfg->df1 ? cfg->df1 : 0x64u;
    out_cmd[4] = cfg->enabled ? 0x00u : 0x02u;
    out_cmd[5] = cfg->cycle_days;
    out_cmd[6] = (uint8_t)(cfg->base_ppm >> 8);
    out_cmd[7] = (uint8_t)(cfg->base_ppm & 0xFFu);
    out_cmd[8] = cfg->df6 ? cfg->df6 : 0x64u;
    out_cmd[9] = airm_cm1106_crc(out_cmd, 9u);
    return true;
}

bool airm_cm1106_check_set_abc_ack(const uint8_t *resp, size_t len)
{
    if (!resp || len != 4u) return false;
    return resp[0] == 0x16u && resp[1] == 0x01u && resp[2] == 0x10u &&
           resp[3] == airm_cm1106_crc(resp, 3u);
}

uint8_t airm_ze08_crc(const uint8_t frame[9])
{
    uint8_t sum = 0;
    for (int i = 1; i <= 7; i++) sum += frame[i];
    return (uint8_t)((~sum) + 1u);
}

bool airm_parse_ze08_frame(const uint8_t frame[9], float *hcho_mg_m3)
{
    if (!frame || frame[0] != 0xFFu || frame[1] != 0x86u) return false;
    if (frame[8] != airm_ze08_crc(frame)) return false;
    uint16_t ugm3 = (uint16_t)(((uint16_t)frame[2] << 8) | frame[3]);
    if (hcho_mg_m3) *hcho_mg_m3 = airm_clamp_gas((float)ugm3 / 1000.0f);
    return true;
}

airm_pm_status_t airm_parse_pm_frame(const uint8_t *buf, size_t len,
                                     uint16_t *pm25_out, uint16_t *pm10_out)
{
    if (!buf || len < 12) return AIRM_PM_INVALID;
    /* PM2005 第一字节可能是前导哑字节，真正帧头 0x16 在 buf[1] */
    if (len >= 13 && buf[1] == 0x16u &&
        (buf[3] == 0x80u || buf[3] == 0x03u || buf[3] == 0x01u || buf[3] == 0x02u)) {
        if (buf[3] == 0x03u) return AIRM_PM_MEASURING;
        if (buf[3] != 0x80u) return AIRM_PM_INVALID;
        if (pm25_out) *pm25_out = (uint16_t)(((uint16_t)buf[6] << 8) | buf[7]);
        if (pm10_out) *pm10_out = (uint16_t)(((uint16_t)buf[8] << 8) | buf[9]);
        return AIRM_PM_2005;
    }
    if (buf[0] == 0x16u) {
        if (buf[2] == 0x03u) return AIRM_PM_MEASURING;
        if (buf[2] != 0x80u) return AIRM_PM_INVALID;
        if (pm25_out) *pm25_out = (uint16_t)(((uint16_t)buf[5] << 8) | buf[6]);
        if (pm10_out) *pm10_out = (uint16_t)(((uint16_t)buf[7] << 8) | buf[8]);
        return AIRM_PM_2105;
    }
    return AIRM_PM_INVALID;
}

uint16_t airm_pm25_to_iaqi(uint16_t pm25)
{
    static const uint16_t c_bp[] = { 0, 35, 75, 115, 150, 250, 350, 500 };
    static const uint16_t i_bp[] = { 0, 50, 100, 150, 200, 300, 400, 500 };
    if (pm25 >= 500u) return 500u;
    for (int k = 0; k < 7; k++) {
        if (pm25 <= c_bp[k + 1]) {
            uint32_t dc = (uint32_t)(c_bp[k + 1] - c_bp[k]);
            uint32_t di = (uint32_t)(i_bp[k + 1] - i_bp[k]);
            uint32_t num = di * (uint32_t)(pm25 - c_bp[k]);
            return (uint16_t)(i_bp[k] + (num + dc / 2u) / dc);
        }
    }
    return 500u;
}
static bool time_reached(uint32_t now_ms, uint32_t target_ms)
{
    return (int32_t)(now_ms - target_ms) >= 0;
}

static void queue_gas_slot(airm_sched_t *s, uint32_t now_ms, uint8_t slot)
{
    uint8_t bit = (uint8_t)(1u << slot);
    s->gas_want_mask |= bit;
    if (!(s->ev_left > 0 && s->ev_slot == slot)) {
        s->gas_queue_mask |= bit;
    }
    if (s->gas_rounds_left == 0) {
        s->gas_rounds_left = AIRM_GAS_ROUNDS;
        s->gas_intermission_until_ms = now_ms;
    }
}

void airm_sched_init(airm_sched_t *s, uint32_t now_ms)
{
    memset(s, 0, sizeof(*s));
    s->last_rot_ms = (uint32_t)(now_ms - AIRM_ADV_PERIOD_MS);
    s->last_ev_ms = (uint32_t)(now_ms - AIRM_EVENT_GAP_MS);
    s->last_gas_start_ms[0] = (uint32_t)(now_ms - AIRM_GAS_COOLDOWN_MS);
    s->last_gas_start_ms[1] = (uint32_t)(now_ms - AIRM_GAS_COOLDOWN_MS);
}

void airm_sched_update_values(airm_sched_t *s, uint32_t now_ms,
                              float t, float h, uint16_t aqi,
                              float tvoc, uint16_t co2, float hcho,
                              bool allow_gas_burst)
{
    tvoc = airm_clamp_gas(tvoc);
    hcho = airm_clamp_gas(hcho);
    if (!s->has_baseline) {
        s->last_temp = t; s->last_hum = h; s->last_aqi = aqi;
        s->last_tvoc = tvoc; s->last_co2 = co2; s->last_hcho = hcho;
        s->has_baseline = true;
        s->fast_mask |= (1u << AIRM_SLOT_TEMP) | (1u << AIRM_SLOT_HUM) |
                        (1u << AIRM_SLOT_AQI)  | (1u << AIRM_SLOT_CO2);
        if (allow_gas_burst) {
            s->last_gas_start_ms[0] = now_ms;
            queue_gas_slot(s, now_ms, AIRM_SLOT_TVOC);
            if (hcho > 0.005f) {
                s->last_gas_start_ms[1] = now_ms;
                queue_gas_slot(s, now_ms, AIRM_SLOT_HCHO);
            }
        }
        return;
    }
    if (fabsf(t - s->last_temp) >= 0.5f) {
        s->last_temp = t; s->fast_mask |= (1u << AIRM_SLOT_TEMP);
    }
    if (fabsf(h - s->last_hum) >= 1.5f) {
        s->last_hum = h; s->fast_mask |= (1u << AIRM_SLOT_HUM);
    }
    if (abs((int)aqi - (int)s->last_aqi) >= 5) {
        s->last_aqi = aqi; s->fast_mask |= (1u << AIRM_SLOT_AQI);
    }
    if (abs((int)co2 - (int)s->last_co2) >= 25) {
        s->last_co2 = co2; s->fast_mask |= (1u << AIRM_SLOT_CO2);
    }
    if (allow_gas_burst && fabsf(tvoc - s->last_tvoc) >= 0.02f &&
        (uint32_t)(now_ms - s->last_gas_start_ms[0]) >= AIRM_GAS_COOLDOWN_MS) {
        s->last_tvoc = tvoc; s->last_gas_start_ms[0] = now_ms;
        queue_gas_slot(s, now_ms, AIRM_SLOT_TVOC);
    }
    if (allow_gas_burst && fabsf(hcho - s->last_hcho) >= 0.01f &&
        (uint32_t)(now_ms - s->last_gas_start_ms[1]) >= AIRM_GAS_COOLDOWN_MS) {
        s->last_hcho = hcho; s->last_gas_start_ms[1] = now_ms;
        queue_gas_slot(s, now_ms, AIRM_SLOT_HCHO);
    }
}
void airm_sched_force_slot(airm_sched_t *s, uint32_t now_ms, uint8_t slot)
{
    if (slot == AIRM_SLOT_TVOC || slot == AIRM_SLOT_HCHO) {
        uint8_t idx = (slot == AIRM_SLOT_TVOC) ? 0u : 1u;
        s->last_gas_start_ms[idx] = now_ms;
        queue_gas_slot(s, now_ms, slot);
    } else if (slot < AIRM_SLOT_COUNT) {
        s->fast_mask |= (uint8_t)(1u << slot);
    }
}

static int lowest_bit(uint8_t mask)
{
    for (int i = 0; i < 8; i++) {
        if (mask & (1u << i)) return i;
    }
    return -1;
}

bool airm_sched_next(airm_sched_t *s, uint32_t now_ms, bool connected,
                     uint8_t *out_slot, bool *out_is_event)
{
    if (connected) return false;
    if (s->ev_left > 0) {
        if ((uint32_t)(now_ms - s->last_ev_ms) < AIRM_EVENT_GAP_MS) return false;
        s->last_ev_ms = now_ms;
        s->ev_left--;
        if (s->ev_left == 0 &&
            (s->ev_slot == AIRM_SLOT_TVOC || s->ev_slot == AIRM_SLOT_HCHO) &&
            s->gas_queue_mask == 0) {
            if (s->gas_rounds_left > 0) s->gas_rounds_left--;
            if (s->gas_rounds_left > 0) {
                s->gas_intermission_until_ms = now_ms + AIRM_GAS_INTERMISSION_MS;
                s->gas_queue_mask = s->gas_want_mask;
            } else {
                if (s->gas_want_mask & (1u << AIRM_SLOT_TVOC)) s->last_gas_start_ms[0] = now_ms;
                if (s->gas_want_mask & (1u << AIRM_SLOT_HCHO)) s->last_gas_start_ms[1] = now_ms;
                s->gas_want_mask = 0;
            }
        }
        *out_slot = s->ev_slot;
        *out_is_event = true;
        return true;
    }
    if (s->fast_mask && (uint32_t)(now_ms - s->last_ev_ms) >= AIRM_EVENT_GAP_MS) {
        int b = lowest_bit(s->fast_mask);
        s->fast_mask &= (uint8_t)~(1u << b);
        s->ev_slot = (uint8_t)b;
        s->ev_left = AIRM_EVENT_REPEAT_NORM - 1u;
        s->last_ev_ms = now_ms;
        *out_slot = s->ev_slot;
        *out_is_event = true;
        return true;
    }
    if (s->gas_rounds_left > 0 && s->gas_queue_mask != 0 &&
        time_reached(now_ms, s->gas_intermission_until_ms) &&
        (uint32_t)(now_ms - s->last_ev_ms) >= AIRM_EVENT_GAP_MS) {
        int b = lowest_bit(s->gas_queue_mask);
        s->gas_queue_mask &= (uint8_t)~(1u << b);
        s->ev_slot = (uint8_t)b;
        s->ev_left = AIRM_EVENT_REPEAT_GAS - 1u;
        s->last_ev_ms = now_ms;
        *out_slot = s->ev_slot;
        *out_is_event = true;
        return true;
    }
    if ((uint32_t)(now_ms - s->last_rot_ms) >= AIRM_ADV_PERIOD_MS) {
        s->last_rot_ms = now_ms;
        *out_slot = s->rot_idx;
        s->rot_idx = (uint8_t)((s->rot_idx + 1u) % AIRM_SLOT_COUNT);
        *out_is_event = false;
        return true;
    }
    return false;
}
void airm_btn_init_state(airm_btn_t *b, bool pressed_at_boot)
{
    memset(b, 0, sizeof(*b));
    b->boot_ignore_release = pressed_at_boot;
}

void airm_btn_init(airm_btn_t *b)
{
    airm_btn_init_state(b, false);
}

airm_btn_event_t airm_btn_tick(airm_btn_t *b, uint32_t now_ms, bool is_pressed)
{
    if (b->boot_ignore_release) {
        if (!is_pressed) b->boot_ignore_release = false;
        return AIRM_BTN_NONE;
    }
    if (!b->pressed && is_pressed) {
        b->pressed = true;
        b->hold5_emitted = false;
        b->press_start_ms = now_ms;
        return AIRM_BTN_NONE;
    }
    if (b->pressed && is_pressed) {
        uint32_t dur = (uint32_t)(now_ms - b->press_start_ms);
        if (!b->hold5_emitted && dur >= 5000u) {
            b->hold5_emitted = true;
            b->click_count = 0;
            return AIRM_BTN_HOLD_5S;
        }
        return AIRM_BTN_NONE;
    }
    if (b->pressed && !is_pressed) {
        b->pressed = false;
        uint32_t dur = (uint32_t)(now_ms - b->press_start_ms);
        if (b->hold5_emitted) return AIRM_BTN_NONE;
        if (dur >= 2000u) {
            b->click_count = 0;
            return AIRM_BTN_HOLD_2S;
        }
        if (dur >= 1500u) {
            b->click_count = 0;
            return AIRM_BTN_NONE;
        }
        if (dur >= 50u) {
            if (b->click_count < 20u) b->click_count++;
            b->last_release_ms = now_ms;
        }
        return AIRM_BTN_NONE;
    }
    if (b->click_count > 0 && (uint32_t)(now_ms - b->last_release_ms) >= 650u) {
        uint8_t n = b->click_count;
        b->click_count = 0;
        if (n == 1u) return AIRM_BTN_CLICK_1;
        if (n == 2u) return AIRM_BTN_CLICK_2;
        if (n == 4u) return AIRM_BTN_CLICK_4;
        return AIRM_BTN_NONE;
    }
    return AIRM_BTN_NONE;
}

uint8_t airm_btn_hold_stage(const airm_btn_t *b, uint32_t now_ms)
{
    if (!b->pressed || b->boot_ignore_release) return 0u;
    uint32_t dur = (uint32_t)(now_ms - b->press_start_ms);
    if (dur >= 5000u) return 2u;
    if (dur >= 2000u) return 1u;
    return 0u;
}

bool airm_parse_co2_cal_ppm(const char *s, uint16_t *out_ppm)
{
    if (!s || !out_ppm) return false;
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
    if (*s < '0' || *s > '9') return false;
    uint32_t val = 0;
    while (*s >= '0' && *s <= '9') {
        val = val * 10u + (uint32_t)(*s - '0');
        if (val > DAIKIN_CO2_CAL_MAX_PPM) return false;
        s++;
    }
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
    if (*s != '\0' || val < DAIKIN_CO2_CAL_MIN_PPM) return false;
    *out_ppm = (uint16_t)val;
    return true;
}

bool airm_parse_float_range(const char *s, float min_v, float max_v, float *out_v)
{
    if (!s || !out_v) return false;
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
    if (*s == '\0') return false;
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || !isfinite(v)) return false;
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') end++;
    if (*end != '\0' || v < min_v || v > max_v) return false;
    *out_v = v;
    return true;
}

static int16_t clamp_i16(long v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

bool airm_solve_th_cal(float raw_t, float raw_rh, float target_t, float target_rh,
                       int16_t *out_temp_off_x10, int16_t *out_hum_off_x10)
{
    if (!out_temp_off_x10 || !out_hum_off_x10) return false;
    if (!isfinite(raw_t) || !isfinite(raw_rh) ||
        !isfinite(target_t) || !isfinite(target_rh)) return false;
    if (raw_t < -40.0f || raw_t > 85.0f || raw_rh < 0.0f || raw_rh > 100.0f) return false;
    if (target_t < -20.0f || target_t > 60.0f || target_rh < 1.0f || target_rh > 99.0f) return false;

    int16_t toff = clamp_i16(lroundf((raw_t - target_t) * 10.0f), -50, 150);
    float t_comp = raw_t - (float)toff / 10.0f;
    float h_mag = raw_rh * magnus_es(raw_t) / magnus_es(t_comp);
    int16_t hoff = clamp_i16(lroundf((target_rh - h_mag) * 10.0f), -200, 200);
    *out_temp_off_x10 = toff;
    *out_hum_off_x10 = hoff;
    return true;
}

void airm_format_did_display(const uint8_t did[20], char *out, size_t cap)
{
    if (!out || cap == 0u) return;
    if (!did) {
        snprintf(out, cap, "none");
        return;
    }
    size_t start = 0u, end = 20u;
    while (start < end && did[start] == 0x00u) start++;
    while (end > start && did[end - 1u] == 0x00u) end--;
    size_t n = end - start;
    if (n == 0u) {
        snprintf(out, cap, "00000000(异常需重绑)");
        return;
    }
    bool ascii = true;
    for (size_t i = start; i < end; i++) {
        if (did[i] < 0x20u || did[i] > 0x7Eu || did[i] == '"' || did[i] == '\\') {
            ascii = false;
            break;
        }
    }
    if (ascii) {
        size_t copy = n < (cap - 1u) ? n : (cap - 1u);
        memcpy(out, did + start, copy);
        out[copy] = '\0';
        return;
    }
    size_t pos = 0u;
    for (size_t i = start; i < end && pos + 2u < cap; i++) {
        pos += (size_t)snprintf(out + pos, cap - pos, "%02X", did[i]);
    }
    out[pos] = '\0';
}

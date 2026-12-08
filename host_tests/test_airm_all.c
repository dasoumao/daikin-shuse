#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "airm_logic.h"
#include "daikin_config.h"
#include "miot_ble/miot_auth.h"
#include "miot_ble/miot_beacon.h"
#include "miot_ble/miot_crypto.h"
#include "miot_ble/miot_device.h"

static int g_fail = 0;
static int g_tests = 0;

#define CHECK(cond, msg) do { \
    g_tests++; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [line %d]: %s\n", __LINE__, (msg)); \
        g_fail++; \
    } \
} while (0)

static int mock_hmac(void *ctx, const uint8_t *key, size_t klen,
                     const uint8_t *data, size_t dlen, uint8_t out[32])
{
    (void)ctx; (void)key; (void)klen;
    memset(out, 0x5A, 32);
    for (size_t i = 0; i < dlen; i++) out[i % 32] ^= data[i];
    return 0;
}

static int mock_aes_ccm(void *ctx, int enc, const uint8_t key[16], const uint8_t nonce[12],
                        const uint8_t *aad, size_t aad_len,
                        const uint8_t *in, size_t len, uint8_t *out, uint8_t tag[4])
{
    (void)ctx; (void)enc; (void)aad; (void)aad_len;
    for (size_t i = 0; i < len; i++) out[i] = (uint8_t)(in[i] ^ key[i % 16] ^ nonce[i % 12]);
    for (int i = 0; i < 4; i++) tag[i] = (uint8_t)(key[i] ^ nonce[i] ^ 0xA5u);
    return 0;
}

static size_t g_notify_count = 0;
static size_t g_last_notify_len = 0;
static uint8_t g_ag_rx[256];
static size_t g_ag_len = 0;
static int mock_notify(void *u, const uint8_t *d, size_t len)
{
    (void)u;
    g_notify_count++;
    g_last_notify_len = len;
    if (len > 2 && !(len >= 4 && d[0] == 0 && d[1] == 0) &&
        g_ag_len + (len - 2) <= sizeof(g_ag_rx)) {
        memcpy(g_ag_rx + g_ag_len, d + 2, len - 2);
        g_ag_len += len - 2;
    }
    return 0;
}

static void test_mac_derivation(void)
{
    uint8_t ef1[6] = { 0x9C, 0x9C, 0x1F, 0xF7, 0x67, 0x48 };
    uint8_t ef2[6] = { 0x9C, 0x9C, 0x1F, 0xF7, 0x67, 0xFE };
    uint8_t b1[6], b2[6], b3[6], air1[6], air2[6];
    airm_derive_base_mac(ef1, 0, b1);
    airm_derive_base_mac(ef2, 0, b2);
    airm_derive_base_mac(ef1, 1, b3);
    CHECK((b1[0] & 0x01u) == 0u, "derived MAC is unicast");
    CHECK(b1[0] == 0x10u && b1[1] == 0x00u && b1[2] == 0x3Bu, "isolated prefix");
    CHECK(b2[5] == 0xFAu && b2[5] <= 0xFCu, "BT +2 no-carry wrap guard");
    CHECK(memcmp(b1, b2, 6) != 0, "distinct eFuse -> distinct MAC");
    CHECK(memcmp(b1, b3, 6) != 0, "mac_idx rotation changes MAC");
    airm_base_to_bt_air_mac(b1, air1);
    airm_base_to_bt_air_mac(b2, air2);
    CHECK(air1[0] == 0x4Au && air1[5] == 0x10u, "BT MAC reversed air order +2");
    CHECK(air2[0] == 0xFCu, "wrapped BT MAC stays in byte 0");
}

static void test_gas_and_math(void)
{
    CHECK(airm_clamp_gas(-0.5f) == 0.0f, "negative gas clamped to 0");
    CHECK(airm_clamp_gas(0.42f) > 0.41f && airm_clamp_gas(0.42f) < 0.43f, "valid gas preserved");
    CHECK(airm_clamp_gas(2.15f) == 2.0f, "over-range gas clamped to 2.0");
    CHECK(airm_clamp_gas(NAN) == 0.0f, "NaN gas clamped to 0");
    CHECK(airm_clamp_gas(INFINITY) == 0.0f, "Inf gas clamped to 0");

    float t = 0.0f, h = 0.0f;
    airm_comp_th(29.5f, 40.0f, 45, 0, &t, &h);
    CHECK(fabsf(t - 25.0f) < 0.01f, "temp offset -4.5C");
    CHECK(h > 50.0f && h < 55.0f, "Magnus humidity compensation rises on cooling");

    uint16_t ah = airm_sgp30_abs_hum_8_8(25.0f, 50.0f);
    CHECK(ah > 2800u && ah < 3100u, "SGP30 absolute humidity ~11.5g/m3 * 256");

    const uint8_t sgp_sample[2] = { 0xBE, 0xEF };
    CHECK(airm_sgp30_crc8(sgp_sample) == 0x92u, "Sensirion CRC8 0xBEEF == 0x92");

    uint8_t sgp_cmd[8];
    airm_sgp30_build_set_baseline(0x1234u, 0xBEEFu, sgp_cmd);
    CHECK(sgp_cmd[0] == 0x20u && sgp_cmd[1] == 0x1Eu &&
          sgp_cmd[2] == 0xBEu && sgp_cmd[3] == 0xEFu && sgp_cmd[4] == 0x92u &&
          sgp_cmd[5] == 0x12u && sgp_cmd[6] == 0x34u &&
          sgp_cmd[7] == airm_sgp30_crc8(sgp_cmd + 5),
          "SGP30 0x201E writes tvoc_base before eco2_base with CRCs");

    uint8_t cm420[6] = { 0x11, 0x03, 0x03, 0x01, 0xA4, 0x00 };
    cm420[5] = airm_cm1106_crc(cm420, 5);
    CHECK(cm420[5] == 0x44u, "CM1106 420ppm cal frame checksum");

    uint8_t cm400[6] = { 0x11, 0x03, 0x03, 0x01, 0x90, 0x00 };
    cm400[5] = airm_cm1106_crc(cm400, 5);
    CHECK(cm400[5] == 0x58u, "CM1106 400ppm cal frame checksum");

    uint8_t ze[9] = { 0xFF, 0x86, 0x00, 0x50, 0x00, 0x00, 0x00, 0x43, 0x00 };
    ze[8] = airm_ze08_crc(ze);
    float hcho = -1.0f;
    CHECK(airm_parse_ze08_frame(ze, &hcho) && fabsf(hcho - 0.08f) < 0.001f, "ZE08 80ug/m3 -> 0.08mg/m3");
}

static void test_pm_and_iaqi(void)
{
    uint8_t pm2105[13] = { 0x16, 0x0B, 0x80, 0, 0, 0x00, 35, 0x00, 50, 0, 0, 0, 0 };
    uint16_t pm25 = 0, pm10 = 0;
    CHECK(airm_parse_pm_frame(pm2105, 13, &pm25, &pm10) == AIRM_PM_2105, "PM2105 detected");
    CHECK(pm25 == 35u && pm10 == 50u, "PM2105 values parsed");

    uint8_t pm2005[13] = { 0x00, 0x16, 0x0B, 0x80, 0, 0, 0x00, 75, 0x00, 99, 0, 0, 0 };
    CHECK(airm_parse_pm_frame(pm2005, 13, &pm25, &pm10) == AIRM_PM_2005, "PM2005 leading byte detected");
    CHECK(pm25 == 75u && pm10 == 99u, "PM2005 values parsed");

    uint8_t meas[13] = { 0x00, 0x16, 0x0B, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    CHECK(airm_parse_pm_frame(meas, 13, &pm25, &pm10) == AIRM_PM_MEASURING, "PM measuring status");

    CHECK(airm_pm25_to_iaqi(0) == 0u, "IAQI 0->0");
    CHECK(airm_pm25_to_iaqi(35) == 50u, "IAQI 35->50");
    CHECK(airm_pm25_to_iaqi(75) == 100u, "IAQI 75->100");
    CHECK(airm_pm25_to_iaqi(115) == 150u, "IAQI 115->150");
    CHECK(airm_pm25_to_iaqi(600) == 500u, "IAQI clamped at 500");
}

static void test_scheduler(void)
{
    airm_sched_t s;
    uint32_t t = 1000;
    airm_sched_init(&s, t);
    airm_sched_update_values(&s, t, 25.0f, 50.0f, 30, 0.12f, 520, 0.00f, true);

    uint8_t slot = 255; bool is_ev = false;
    int fast_cnt = 0, gas_r1 = 0, intermission_rot = 0, gas_r2 = 0;
    for (uint32_t step = 0; step < 3000; step++) {
        t += 200;
        if (airm_sched_next(&s, t, false, &slot, &is_ev)) {
            if (is_ev && slot != AIRM_SLOT_TVOC && gas_r1 == 0) fast_cnt++;
            else if (is_ev && slot == AIRM_SLOT_TVOC && intermission_rot == 0) gas_r1++;
            else if (!is_ev && gas_r1 > 0 && gas_r2 == 0) intermission_rot++;
            else if (is_ev && slot == AIRM_SLOT_TVOC && intermission_rot > 0) {
                gas_r2++;
                if (gas_r2 == (int)AIRM_EVENT_REPEAT_GAS) break;
            }
        }
    }
    CHECK(fast_cnt == 12, "4 initial non-gas slots * 3 event frames = 12");
    CHECK(gas_r1 == (int)AIRM_EVENT_REPEAT_GAS, "TVOC round 1 emits 180 frames");
    CHECK(intermission_rot >= 10, "45s intermission rotates normal slots without starvation");
    CHECK(gas_r2 == (int)AIRM_EVENT_REPEAT_GAS, "TVOC round 2 emits 180 frames");
    CHECK(!airm_sched_next(&s, t + 5000u, true, &slot, &is_ev), "connected suppresses adv");

    uint32_t cooldown_t = t;
    airm_sched_update_values(&s, cooldown_t, 25.0f, 50.0f, 30, 0.30f, 520, 0.00f, true);
    CHECK(s.gas_rounds_left == 0, "cooldown blocks immediate TVOC re-trigger");
    airm_sched_update_values(&s, cooldown_t + AIRM_GAS_COOLDOWN_MS + 1000u,
                             25.0f, 50.0f, 30, 0.45f, 520, 0.00f, true);
    CHECK(s.gas_rounds_left == AIRM_GAS_ROUNDS, "TVOC re-triggers after 180s cooldown");
}

static airm_btn_event_t sim_clicks(airm_btn_t *b, uint32_t *t, int clicks)
{
    airm_btn_event_t got = AIRM_BTN_NONE;
    for (int i = 0; i < clicks; i++) {
        *t += 100; airm_btn_tick(b, *t, true);
        *t += 120; airm_btn_tick(b, *t, false);
    }
    for (int i = 0; i < 10; i++) {
        *t += 100;
        airm_btn_event_t e = airm_btn_tick(b, *t, false);
        if (e != AIRM_BTN_NONE) got = e;
    }
    return got;
}

static void test_button_fsm(void)
{
    airm_btn_t b;
    airm_btn_init(&b);
    uint32_t t = 1000;
    CHECK(sim_clicks(&b, &t, 1) == AIRM_BTN_CLICK_1, "1-click wakes BLE");
    CHECK(sim_clicks(&b, &t, 2) == AIRM_BTN_CLICK_2, "2-click opens Wi-Fi portal");
    CHECK(sim_clicks(&b, &t, 3) == AIRM_BTN_NONE, "3-click safely ignored as misclick guard");
    CHECK(sim_clicks(&b, &t, 4) == AIRM_BTN_CLICK_4, "4-click triggers CO2 cal");
    CHECK(sim_clicks(&b, &t, 5) == AIRM_BTN_NONE, "5-click safely ignored");

    t += 200; airm_btn_tick(&b, t, true);
    t += 2200;
    CHECK(airm_btn_hold_stage(&b, t) == 1u, "2s hold stage 1");
    t += 100;
    CHECK(airm_btn_tick(&b, t, false) == AIRM_BTN_HOLD_2S, "2~5s release -> unbind");

    t += 200; airm_btn_tick(&b, t, true);
    t += 5000;
    CHECK(airm_btn_hold_stage(&b, t) == 2u, "5s hold stage 2");
    CHECK(airm_btn_tick(&b, t, true) == AIRM_BTN_HOLD_5S, "5s hold -> full erase");

    airm_btn_init_state(&b, true);
    t += 100; CHECK(airm_btn_tick(&b, t, true) == AIRM_BTN_NONE, "boot hold ignored");
    t += 6000;
    CHECK(airm_btn_tick(&b, t, true) == AIRM_BTN_NONE, "boot hold >=5s ignored");
    CHECK(airm_btn_hold_stage(&b, t) == 0u, "boot hold stage stays 0");
    t += 100; CHECK(airm_btn_tick(&b, t, false) == AIRM_BTN_NONE, "boot release no spurious click");
    CHECK(sim_clicks(&b, &t, 1) == AIRM_BTN_CLICK_1, "normal click works after boot release");
}

static void test_mibeacon_and_spec(void)
{
    static const miot_crypto_ops_t ops = {
        .hmac_sha256 = mock_hmac,
        .aes_ccm = mock_aes_ccm,
    };
    miot_crypto_set_ops(&ops);

    uint8_t efuse[6] = { 0x9C, 0x9C, 0x1F, 0xF7, 0x67, 0x48 };
    uint8_t base[6], air[6];
    airm_derive_base_mac(efuse, 0, base);
    airm_base_to_bt_air_mac(base, air);

    miot_beacon_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.pid = AIRM_PID;
    memcpy(cfg.mac_air, air, 6);
    memset(cfg.beacon_key, 0x33, 16);

    uint8_t frame[32];
    int fl = miot_beacon_frame_hello(&cfg, 1, 2, frame, sizeof(frame));
    CHECK(fl == 16, "hello frame is 16B (includes 0x1011 object)");
    frame[1] = 0x2A;

    for (uint8_t slot = 0; slot < AIRM_SLOT_COUNT; slot++) {
        uint8_t objs[16];
        size_t n = 0;
        if (slot == 0) n = miot_beacon_obj_f32(objs, AIRM_MB_OBJ_TEMP, 25.6f);
        else if (slot == 1) n = miot_beacon_obj_f32(objs, AIRM_MB_OBJ_HUM, 55.0f);
        else if (slot == 2) n = miot_beacon_obj_u16(objs, AIRM_MB_OBJ_AQI, 42u);
        else if (slot == 3) n = miot_beacon_obj_f32(objs, AIRM_MB_OBJ_TVOC, airm_clamp_gas(0.66f));
        else if (slot == 4) n = miot_beacon_obj_u16(objs, AIRM_MB_OBJ_CO2, 520u);
        else n = miot_beacon_obj_f32(objs, AIRM_MB_OBJ_HCHO, airm_clamp_gas(0.03f));

        fl = miot_beacon_frame_v5_nomac(&cfg, 10u + slot, objs, n, frame, sizeof(frame));
        CHECK(fl >= 13 && fl <= 20, "v5_nomac frame fits <=20B (adv <=28B)");
    }

    float pt = 25.6f, ph = 55.0f, ptv = 0.12f, phc = 0.03f;
    uint16_t paqi = 42, pco2 = 520;
    uint8_t plb = 1;
    miot_prop_t props[7] = {
        { 3, 1001, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &pt,   0, 0, NULL, "t" },
        { 3, 1008, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &ph,   0, 0, NULL, "h" },
        { 3, 1028, MIOT_TYPE_U16,   MIOT_PROP_R,  2, &paqi, 0, 600, NULL, "aqi" },
        { 3, 1031, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &ptv,  0, 0, NULL, "tvoc" },
        { 3, 1029, MIOT_TYPE_U16,   MIOT_PROP_R,  2, &pco2, 0, 8000, NULL, "co2" },
        { 3, 1030, MIOT_TYPE_FLOAT, MIOT_PROP_R,  4, &phc,  0, 0, NULL, "hcho" },
        { 4, 2,    MIOT_TYPE_U8,    MIOT_PROP_RW, 1, &plb,  0, 255, NULL, "lb" },
    };
    miot_port_t port = { .send_notify = mock_notify };
    miot_device_t dev;
    miot_device_init(&dev, &port);
    miot_device_attach(&dev, props, 7, NULL, NULL, NULL);
    uint8_t keys[40];
    memset(keys, 0x77, sizeof(keys));
    miot_device_set_session_keys(&dev, keys);

    miot_spec_value_t sv[6];
    memset(sv, 0, sizeof(sv));
    sv[0].siid = 3; sv[0].piid = 1001; sv[0].type = MIOT_TYPE_FLOAT; sv[0].val.f = pt;
    sv[1].siid = 3; sv[1].piid = 1008; sv[1].type = MIOT_TYPE_FLOAT; sv[1].val.f = ph;
    sv[2].siid = 3; sv[2].piid = 1028; sv[2].type = MIOT_TYPE_U16;   sv[2].val.u16 = paqi;
    sv[3].siid = 3; sv[3].piid = 1031; sv[3].type = MIOT_TYPE_FLOAT; sv[3].val.f = ptv;
    sv[4].siid = 3; sv[4].piid = 1029; sv[4].type = MIOT_TYPE_U16;   sv[4].val.u16 = pco2;
    sv[5].siid = 3; sv[5].piid = 1030; sv[5].type = MIOT_TYPE_FLOAT; sv[5].val.f = phc;
    g_notify_count = 0; g_ag_len = 0;
    CHECK(miot_device_send_props_changed(&dev, sv, 6) >= 0 && g_notify_count > 0, "spec props_changed notify ok");

    const uint8_t get_req[] = {
        0x12, 0x20, 0x05, 0x00, MIOT_OP_GET, 4,
        3, 0xE9, 0x03,  3, 0x04, 0x04,  3, 0x05, 0x04,  4, 0x02, 0x00
    };
    g_ag_len = 0;
    miot_device_dispatch_plain(&dev, get_req, sizeof(get_req));
    uint8_t dec[128] = { 0 };
    CHECK(g_ag_len > 6 &&
          miot_spec_frame_decrypt(keys, keys + 32, 1, g_ag_rx + 2, g_ag_len - 6, dec) == 0,
          "spec GET reply decrypts");
    CHECK(dec[4] == MIOT_OP_GET_REPLY && dec[5] == 4, "spec GET reply returns 4 items");
    float got_t = 0.0f; memcpy(&got_t, dec + 13, 4);
    uint16_t got_aqi = (uint16_t)(dec[24] | (dec[25] << 8));
    uint16_t got_co2 = (uint16_t)(dec[33] | (dec[34] << 8));
    uint8_t got_lb = dec[42];
    CHECK(fabsf(got_t - 25.6f) < 0.01f && got_aqi == 42u && got_co2 == 520u && got_lb == 1u,
          "spec handle_get reads float, u16(size=2), and u8(4.2) cleanly");
}

static void test_co2_cal_parser(void)
{
    uint16_t ppm = 0;
    CHECK(airm_parse_co2_cal_ppm("400", &ppm) && ppm == 400u, "parse min 400");
    CHECK(airm_parse_co2_cal_ppm("420", &ppm) && ppm == 420u, "parse default 420");
    CHECK(airm_parse_co2_cal_ppm(" 850 ", &ppm) && ppm == 850u, "parse trimmed 850");
    CHECK(airm_parse_co2_cal_ppm("1500", &ppm) && ppm == 1500u, "parse max 1500");
    CHECK(!airm_parse_co2_cal_ppm(NULL, &ppm), "reject NULL");
    CHECK(!airm_parse_co2_cal_ppm("", &ppm), "reject empty");
    CHECK(!airm_parse_co2_cal_ppm("399", &ppm), "reject 399");
    CHECK(!airm_parse_co2_cal_ppm("1501", &ppm), "reject 1501");
    CHECK(!airm_parse_co2_cal_ppm("420ppm", &ppm), "reject trailing text");
    CHECK(!airm_parse_co2_cal_ppm("420 5", &ppm), "reject trailing number");
    CHECK(!airm_parse_co2_cal_ppm("-400", &ppm), "reject negative");
}

static void test_did_display(void)
{
    char out[48];
    uint8_t z[20] = { 0 };
    airm_format_did_display(z, out, sizeof(out));
    CHECK(strstr(out, "00000000") != NULL, "all-zero did warns corrupt bind");

    uint8_t blt[20] = { 0 };
    memcpy(blt + 1, "blt.3.1qtul47fk4o00", 19);
    airm_format_did_display(blt, out, sizeof(out));
    CHECK(strcmp(out, "blt.3.1qtul47fk4o00") == 0, "blt did trims leading/trailing zero");

    uint8_t bin[20] = { 0xAB, 0xCD, 0x01, 0xEF };
    airm_format_did_display(bin, out, sizeof(out));
    CHECK(strcmp(out, "ABCD01EF") == 0, "binary did formats uppercase hex");
}

static uint8_t g_last_0010_code = 0;
static int mock_notify_0010(void *u, const uint8_t *d, size_t len)
{
    (void)u;
    if (len >= 1) g_last_0010_code = d[0];
    return 0;
}
static int mock_keygen(void *ctx, uint8_t pk[64]) { (void)ctx; memset(pk, 0x42, 64); return 0; }
static int mock_shared(void *ctx, const uint8_t pk[64], uint8_t sec[32])
{
    (void)ctx; (void)pk; memset(sec, 0x24, 32); return 0;
}
static void feed_ag2_parcel(miot_auth_t *a, uint8_t pkg, size_t total)
{
    uint8_t cnt = (uint8_t)((total + 17u) / 18u);
    uint8_t st[6] = { 0x00, 0x00, 0x00, pkg, cnt, 0x00 };
    miot_auth_on_0019(a, st, sizeof(st));
    for (uint8_t i = 1; i <= cnt; i++) {
        uint8_t f[20] = { i, 0x00 };
        size_t chunk = (i < cnt) ? 18u : (total - (size_t)(i - 1u) * 18u);
        miot_auth_on_0019(a, f, 2u + chunk);
    }
}

static void test_auth_reg_variants(void)
{
    static const miot_crypto_ops_t ops = {
        .hmac_sha256 = mock_hmac, .aes_ccm = mock_aes_ccm,
        .ecdh_keygen = mock_keygen, .ecdh_shared = mock_shared,
    };
    miot_crypto_set_ops(&ops);
    miot_auth_t a;
    miot_auth_port_t ap = { .notify_0010 = mock_notify_0010, .notify_0019 = mock_notify };
    miot_auth_init(&a, &ap);
    miot_auth_prepare(&a);
    g_last_0010_code = 0;
    const uint8_t cmd_reg[4] = { 0xA2, 0, 0, 0 };
    miot_auth_on_0010(&a, cmd_reg, 4);
    CHECK(a.state == MIOT_AUTH_ST_REG_PUBKEY, "A2 enters REG_PUBKEY");
    uint8_t ch_pk[4 + 64] = { 0x00, 0x00, 0x02, 0x00 };
    miot_auth_on_0019(&a, ch_pk, sizeof(ch_pk));
    CHECK(a.state == MIOT_AUTH_ST_REG_ENCDATA, "64B pubkey enters REG_ENCDATA");
    uint8_t s16[4 + 16] = { 0x00, 0x00, 0x02, 0x01 };
    miot_auth_on_0019(&a, s16, sizeof(s16));
    CHECK(a.state == MIOT_AUTH_ST_REG_CERT, "16B encdata enters REG_CERT");
    feed_ag2_parcel(&a, 0x07, 96u);
    CHECK(a.bound == 1, "96B encrypted did variant sets bound=1");
    feed_ag2_parcel(&a, 0x07, 180u);
    CHECK(g_last_0010_code == MIOT_AUTH_R_REG_OK && a.state == MIOT_AUTH_ST_IDLE,
          "180B cert variant completes registration with 0x11");
}

static void test_aes_ccm_vectors(void)
{
    CHECK(miot_aes128_ccm_selftest() == 0, "AES-128-CCM-4 selftest passes");
    static const uint8_t key[16] = { 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15 };
    static const uint8_t nonce[12] = { 0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1a,0x1b };
    static const uint8_t aad_b[1] = { 0x11 };
    static const uint8_t pt_b[7] = { 0x01,0x4c,0x04,0xcd,0xcc,0xdc,0x41 };
    static const uint8_t exp_ct_b[7] = { 0x22,0xf9,0xbd,0x6d,0x8e,0x28,0x6c };
    static const uint8_t exp_tg_b[4] = { 0x23,0x2b,0x39,0x82 };
    uint8_t ct[92], dec[92], tag[4];
    CHECK(miot_aes128_ccm_4(1, key, nonce, aad_b, 1, pt_b, 7, ct, tag) == 0 &&
          memcmp(ct, exp_ct_b, 7) == 0 && memcmp(tag, exp_tg_b, 4) == 0,
          "MiBeacon aad=1B CCM vector matches RFC3610");
    CHECK(miot_aes128_ccm_4(0, key, nonce, aad_b, 1, ct, 7, dec, tag) == 0 &&
          memcmp(dec, pt_b, 7) == 0, "MiBeacon CCM decrypt round-trip");

    static const uint8_t pt_s[5] = { 0x05,0x20,0x01,0x00,0x02 };
    static const uint8_t exp_ct_s[5] = { 0x26,0x95,0xb8,0xa0,0x40 };
    static const uint8_t exp_tg_s[4] = { 0x2f,0x06,0xfb,0x75 };
    CHECK(miot_aes128_ccm_4(1, key, nonce, NULL, 0, pt_s, 5, ct, tag) == 0 &&
          memcmp(ct, exp_ct_s, 5) == 0 && memcmp(tag, exp_tg_s, 4) == 0,
          "Spec aad=0B CCM vector matches RFC3610");
    ct[0] ^= 0x80u;
    CHECK(miot_aes128_ccm_4(0, key, nonce, NULL, 0, ct, 5, dec, tag) != 0,
          "Spec CCM rejects tampered ciphertext");

    uint8_t devid_pt[88], devid_dec[88], bad_key[16];
    for (size_t i = 0; i < 88; i++) devid_pt[i] = (uint8_t)(i * 3u + 1u);
    CHECK(miot_aes128_ccm_4(1, key, nonce, (const uint8_t *)"devID", 5, devid_pt, 88, ct, tag) == 0 &&
          miot_aes128_ccm_4(0, key, nonce, (const uint8_t *)"devID", 5, ct, 88, devid_dec, tag) == 0 &&
          memcmp(devid_pt, devid_dec, 88) == 0, "88B devID CCM round-trip ok");
    memcpy(bad_key, key, 16); bad_key[0] ^= 1u;
    CHECK(miot_aes128_ccm_4(0, bad_key, nonce, (const uint8_t *)"devID", 5, ct, 88, devid_dec, tag) != 0,
          "88B devID CCM rejects wrong key");
}

static void test_th_target_cal(void)
{
    float v = 0.0f;
    CHECK(airm_parse_float_range(" 23.8 ", -20.0f, 60.0f, &v) && fabsf(v - 23.8f) < 0.001f, "parse 23.8");
    CHECK(airm_parse_float_range("-5.5", -20.0f, 60.0f, &v) && fabsf(v + 5.5f) < 0.001f, "parse -5.5");
    CHECK(!airm_parse_float_range("", -20.0f, 60.0f, &v), "reject empty float");
    CHECK(!airm_parse_float_range("23.8C", -20.0f, 60.0f, &v), "reject trailing C");
    CHECK(!airm_parse_float_range("nan", -20.0f, 60.0f, &v), "reject nan");
    CHECK(!airm_parse_float_range("60.1", -20.0f, 60.0f, &v), "reject above max");

    int16_t toff = 0, hoff = 0;
    float ot = 0.0f, oh = 0.0f;
    CHECK(airm_solve_th_cal(29.7f, 36.2f, 24.0f, 50.0f, &toff, &hoff) && toff == 57,
          "solve positive self-heating offset");
    airm_comp_th(29.7f, 36.2f, toff, hoff, &ot, &oh);
    CHECK(fabsf(ot - 24.0f) <= 0.1f && fabsf(oh - 50.0f) <= 0.15f,
          "solved T/H round-trips cleanly via airm_comp_th");

    CHECK(airm_solve_th_cal(22.0f, 55.0f, 23.5f, 50.0f, &toff, &hoff) && toff == -15,
          "solve negative temp offset");
    airm_comp_th(22.0f, 55.0f, toff, hoff, &ot, &oh);
    CHECK(fabsf(ot - 23.5f) <= 0.1f && fabsf(oh - 50.0f) <= 0.15f,
          "negative T/H cal round-trips cleanly");

    CHECK(!airm_solve_th_cal(25.0f, 50.0f, 24.0f, 100.0f, &toff, &hoff), "reject out-of-range rh");
    CHECK(!airm_solve_th_cal(NAN, 50.0f, 24.0f, 50.0f, &toff, &hoff), "reject NaN raw");
    CHECK(airm_solve_th_cal(45.0f, 30.0f, 20.0f, 50.0f, &toff, &hoff) && toff == 150,
          "clamp temp_off at 150");
}

static void test_cm1106_abc_protocol(void)
{
    uint8_t qcmd[4];
    static const uint8_t exp_q[4] = { 0x11, 0x01, 0x0F, 0xDF };
    airm_cm1106_build_query_abc(qcmd);
    CHECK(memcmp(qcmd, exp_q, 4) == 0, "CM1106 0x0F query frame matches datasheet");

    static const uint8_t resp_closed[10] = { 0x16, 0x07, 0x0F, 0x64, 0x02, 0x07, 0x01, 0x90, 0x64, 0x72 };
    airm_cm1106_abc_t abc = {0};
    CHECK(airm_cm1106_parse_abc_resp(resp_closed, 10, &abc) &&
          !abc.enabled && abc.cycle_days == 7 && abc.base_ppm == 400 &&
          abc.df1 == 0x64 && abc.df6 == 0x64,
          "parse 0x0F closed 7d/400ppm response");

    static const uint8_t resp_open_15d[10] = { 0x16, 0x07, 0x0F, 0x64, 0x00, 0x0F, 0x01, 0xA4, 0x64, 0x58 };
    CHECK(airm_cm1106_parse_abc_resp(resp_open_15d, 10, &abc) &&
          abc.enabled && abc.cycle_days == 15 && abc.base_ppm == 420,
          "parse 0x0F open 15d/420ppm response");

    uint8_t bad_crc[10] = { 0x16, 0x07, 0x0F, 0x64, 0x02, 0x07, 0x01, 0x90, 0x64, 0x73 };
    CHECK(!airm_cm1106_parse_abc_resp(bad_crc, 10, &abc), "reject bad 0x0F checksum");
    uint8_t bad_df2[10] = { 0x16, 0x07, 0x0F, 0x64, 0x01, 0x07, 0x01, 0x90, 0x64, 0x73 };
    CHECK(!airm_cm1106_parse_abc_resp(bad_df2, 10, &abc), "reject invalid 0x0F switch byte");

    uint8_t scmd[10];
    airm_cm1106_abc_t cfg_on = { .enabled = true, .cycle_days = 7, .base_ppm = 400 };
    static const uint8_t exp_on[10] = { 0x11, 0x07, 0x10, 0x64, 0x00, 0x07, 0x01, 0x90, 0x64, 0x78 };
    CHECK(airm_cm1106_build_set_abc(&cfg_on, scmd) && memcmp(scmd, exp_on, 10) == 0,
          "build 0x10 open 7d/400ppm matches datasheet");

    airm_cm1106_abc_t cfg_off = { .enabled = false, .cycle_days = 7, .base_ppm = 400, .df1 = 0x64, .df6 = 0x64 };
    static const uint8_t exp_off[10] = { 0x11, 0x07, 0x10, 0x64, 0x02, 0x07, 0x01, 0x90, 0x64, 0x76 };
    CHECK(airm_cm1106_build_set_abc(&cfg_off, scmd) && memcmp(scmd, exp_off, 10) == 0,
          "build 0x10 close 7d/400ppm matches datasheet");

    airm_cm1106_abc_t bad_days = { .enabled = true, .cycle_days = 0, .base_ppm = 400 };
    CHECK(!airm_cm1106_build_set_abc(&bad_days, scmd), "reject 0 cycle days");
    bad_days.cycle_days = 31;
    CHECK(!airm_cm1106_build_set_abc(&bad_days, scmd), "reject 31 cycle days");
    airm_cm1106_abc_t bad_ppm = { .enabled = true, .cycle_days = 7, .base_ppm = 399 };
    CHECK(!airm_cm1106_build_set_abc(&bad_ppm, scmd), "reject 399 baseline ppm");
    bad_ppm.base_ppm = 501;
    CHECK(!airm_cm1106_build_set_abc(&bad_ppm, scmd), "reject 501 baseline ppm");

    static const uint8_t ack_ok[4] = { 0x16, 0x01, 0x10, 0xD9 };
    static const uint8_t ack_bad[4] = { 0x16, 0x01, 0x10, 0xD8 };
    CHECK(airm_cm1106_check_set_abc_ack(ack_ok, 4), "accept 0x10 ack 16 01 10 D9");
    CHECK(!airm_cm1106_check_set_abc_ack(ack_bad, 4), "reject bad 0x10 ack checksum");
    CHECK(!airm_cm1106_check_set_abc_ack(ack_ok, 3), "reject truncated 0x10 ack");
}

int main(void)
{
    test_th_target_cal();
    test_cm1106_abc_protocol();
    test_aes_ccm_vectors();
    test_mac_derivation();
    test_gas_and_math();
    test_pm_and_iaqi();
    test_scheduler();
    test_button_fsm();
    test_co2_cal_parser();
    test_did_display();
    test_mibeacon_and_spec();
    test_auth_reg_variants();
    printf("Executed %d assertions, failures=%d\n", g_tests, g_fail);
    return g_fail == 0 ? 0 : 1;
}

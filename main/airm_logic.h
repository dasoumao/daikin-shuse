#ifndef AIRM_LOGIC_H
#define AIRM_LOGIC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "daikin_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 树色 MiBeacon 属性对象 ID（新式 eid = 0x4000 | (siid<<10) | (piid-1000)） */
#define AIRM_MB_OBJ_TEMP  0x4C01u
#define AIRM_MB_OBJ_HUM   0x4C08u
#define AIRM_MB_OBJ_AQI   0x4C1Cu
#define AIRM_MB_OBJ_CO2   0x4C1Du
#define AIRM_MB_OBJ_HCHO  0x4C1Eu
#define AIRM_MB_OBJ_TVOC  0x4C1Fu

/* 广播调度时间常量（毫秒） */
#define AIRM_ADV_PERIOD_MS       4000u
#define AIRM_EVENT_GAP_MS        400u
#define AIRM_EVENT_REPEAT_NORM   3u
#define AIRM_EVENT_REPEAT_GAS    180u
#define AIRM_GAS_ROUNDS          2u
#define AIRM_GAS_INTERMISSION_MS 45000u
#define AIRM_GAS_COOLDOWN_MS     180000u

typedef enum {
    AIRM_PM_INVALID = 0,
    AIRM_PM_MEASURING = 1,
    AIRM_PM_2105 = 2,
    AIRM_PM_2005 = 3,
} airm_pm_status_t;

typedef enum {
    AIRM_BTN_NONE = 0,
    AIRM_BTN_CLICK_1 = 1,
    AIRM_BTN_CLICK_2 = 2,
    AIRM_BTN_CLICK_4 = 4,
    AIRM_BTN_HOLD_2S = 20,
    AIRM_BTN_HOLD_5S = 50,
} airm_btn_event_t;

typedef struct {
    uint32_t last_rot_ms;
    uint32_t last_ev_ms;
    uint32_t gas_intermission_until_ms;
    uint32_t last_gas_start_ms[2]; /* 0=TVOC, 1=HCHO */
    float    last_temp;
    float    last_hum;
    uint16_t last_aqi;
    uint16_t last_co2;
    float    last_tvoc;
    float    last_hcho;
    bool     has_baseline;
    uint8_t  rot_idx;
    uint8_t  fast_mask;
    uint8_t  gas_want_mask;
    uint8_t  gas_queue_mask;
    uint8_t  gas_rounds_left;
    uint8_t  ev_slot;
    uint16_t ev_left;
} airm_sched_t;

typedef struct {
    bool     pressed;
    bool     hold5_emitted;
    bool     boot_ignore_release;
    uint32_t press_start_ms;
    uint32_t last_release_ms;
    uint8_t  click_count;
} airm_btn_t;

/* MAC 派生：从本机 eFuse 唯一 MAC 与 mac_idx 派生互不冲突且隔离原厂/t3pro 的 Base MAC */
void airm_derive_base_mac(const uint8_t efuse_mac[6], uint8_t mac_idx, uint8_t out_base[6]);
void airm_base_to_bt_air_mac(const uint8_t base_mac[6], uint8_t out_air[6]);

/* HCHO / TVOC 强制钳位到 [0.00, 2.00] mg/m3，防止米家云端 -704220043 锁死 */
float airm_clamp_gas(float val);

/* HDC1080 温湿度补偿（温度减偏移 + Magnus 饱和水汽压联动湿度 + 湿度微调） */
void airm_comp_th(float t_raw, float rh_raw, int16_t temp_off_x10, int16_t hum_off_x10,
                  float *t_out, float *h_out);

/* SGP30 绝对湿度补偿值（8.8 定点数 g/m3 * 256）、CRC8 与 0x201E 基线写回帧 */
uint16_t airm_sgp30_abs_hum_8_8(float t_c, float rh_pct);
uint8_t airm_sgp30_crc8(const uint8_t data[2]);
void airm_sgp30_build_set_baseline(uint16_t eco2_base, uint16_t tvoc_base, uint8_t out_cmd[8]);

typedef struct {
    bool     enabled;
    uint8_t  cycle_days;
    uint16_t base_ppm;
    uint8_t  df1;
    uint8_t  df6;
} airm_cm1106_abc_t;

/* CM1106 / ZE08 校验与帧解析 / ABC 自动基线协议 */
uint8_t airm_cm1106_crc(const uint8_t *buf, size_t len);
void airm_cm1106_build_query_abc(uint8_t out_cmd[4]);
bool airm_cm1106_parse_abc_resp(const uint8_t *resp, size_t len, airm_cm1106_abc_t *out);
bool airm_cm1106_build_set_abc(const airm_cm1106_abc_t *cfg, uint8_t out_cmd[10]);
bool airm_cm1106_check_set_abc_ack(const uint8_t *resp, size_t len);
uint8_t airm_ze08_crc(const uint8_t frame[9]);
bool airm_parse_ze08_frame(const uint8_t frame[9], float *hcho_mg_m3);

/* 自动识别 PM2105 (12B buf[0]==0x16) 与 PM2005 (13B 含前导字节 buf[1]==0x16) */
airm_pm_status_t airm_parse_pm_frame(const uint8_t *buf, size_t len,
                                     uint16_t *pm25_out, uint16_t *pm10_out);

/* 国标 HJ 633-2012 PM2.5 -> IAQI（0..500） */
uint16_t airm_pm25_to_iaqi(uint16_t pm25);

/* 校验并解析手动 CO2 校准浓度（400~1500 ppm 纯整数字符串） */
bool airm_parse_co2_cal_ppm(const char *s, uint16_t *out_ppm);

/* 校验并解析区间内浮点数 */
bool airm_parse_float_range(const char *s, float min_v, float max_v, float *out_v);

/* 由稳态原始读数和参考表真实温湿度反算 temp_off_x10(-50..150) 与 hum_off_x10(-200..200) */
bool airm_solve_th_cal(float raw_t, float raw_rh, float target_t, float target_rh,
                       int16_t *out_temp_off_x10, int16_t *out_hum_off_x10);

/* 将 20 字节 MIoT did 格式化为可读字符串（blt.xxx 或全零异常提示） */
void airm_format_did_display(const uint8_t did[20], char *out, size_t cap);

/* 6 槽位 MiBeacon 广播调度器（防饥饿顺序 2 轮气体突发 + 45s 穿插 + 180s 冷却） */
void airm_sched_init(airm_sched_t *s, uint32_t now_ms);
void airm_sched_update_values(airm_sched_t *s, uint32_t now_ms,
                              float t, float h, uint16_t aqi,
                              float tvoc, uint16_t co2, float hcho,
                              bool allow_gas_burst);
void airm_sched_force_slot(airm_sched_t *s, uint32_t now_ms, uint8_t slot);
bool airm_sched_next(airm_sched_t *s, uint32_t now_ms, bool connected,
                     uint8_t *out_slot, bool *out_is_event);

/* RESET 多击与长按手势状态机 */
void airm_btn_init(airm_btn_t *b);
void airm_btn_init_state(airm_btn_t *b, bool pressed_at_boot);
airm_btn_event_t airm_btn_tick(airm_btn_t *b, uint32_t now_ms, bool is_pressed);
uint8_t airm_btn_hold_stage(const airm_btn_t *b, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
#endif /* AIRM_LOGIC_H */

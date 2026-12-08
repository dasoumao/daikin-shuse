#ifndef DAIKIN_SENSORS_H
#define DAIKIN_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include "daikin_config.h"
#include "airm_logic.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DAIKIN_F_TH             (1u << 0)
#define DAIKIN_F_CO2            (1u << 1)
#define DAIKIN_F_CO2_WARMUP     (1u << 2)
#define DAIKIN_F_PM25           (1u << 3)
#define DAIKIN_F_TVOC           (1u << 4)
#define DAIKIN_F_TVOC_WARMUP    (1u << 5)
#define DAIKIN_F_HCHO           (1u << 6)
#define DAIKIN_F_HCHO_DETECTED  (1u << 7)

typedef struct {
    float    raw_temp_c;
    float    raw_hum_pct;
    float    temp_c;
    float    hum_pct;
    float    tvoc_mg_m3;
    float    hcho_mg_m3;
    uint16_t pm25_ug_m3;
    uint16_t pm10_ug_m3;
    uint16_t aqi;
    uint16_t co2_ppm;
    uint16_t tvoc_ppb;
    uint16_t flags;
    uint8_t  pm_type;      /* airm_pm_status_t */
    uint32_t uptime_sec;
    uint32_t sgp_hours;
    bool     sgp_base_valid;
    bool     co2_abc_valid;
    bool     co2_abc_enabled;
    uint8_t  co2_abc_days;
    uint16_t co2_abc_ppm;
} daikin_readings_t;

/* 初始化所有板载总线、指示灯、按钮并启动 1Hz SGP30 + 传感器后台任务 */
void daikin_sensors_init(const daikin_user_cfg_t *cfg);

/* 热更新补偿/系数/开关配置 */
void daikin_sensors_apply_cfg(const daikin_user_cfg_t *cfg);

/* 获取线程安全的最新传感器快照 */
void daikin_sensors_get_readings(daikin_readings_t *out);

/* 手动校准 CM1106 CO2 至 target_ppm (400..1500)。返回 0=成功, 1=预热中(<180s), -1=通信失败 */
int daikin_sensors_calibrate_co2(uint16_t target_ppm);

/* 查询 / 设置 CM1106 硬件 ABC 自动基线校准状态（周期 1..30 天，基准 400..500 ppm） */
bool daikin_sensors_query_co2_abc(airm_cm1106_abc_t *out);
bool daikin_sensors_set_co2_abc(bool enabled, uint8_t cycle_days, uint16_t base_ppm);

/* 清除已持久化的 SGP30 基线并重新初始化 SGP30 */
void daikin_sensors_reset_tvoc_baseline(void);

/* 刷新面板 4 个 LED 状态（阈值报警 / 门户模式 / 唤醒窗口 / 长按阶段） */
void daikin_sensors_update_leds(const daikin_readings_t *r, bool led_enable,
                                bool portal_mode, bool wake_active, uint8_t hold_stage);

/* 室外三击 CO2 校准视觉反馈（成功：CO2 灯快闪 3 次；失败：慢闪 2 次） */
void daikin_sensors_flash_cal_result(bool ok);

/* 读取背面 RESET 键是否处于按下状态（自动适配开机空闲电平极性） */
bool daikin_button_read_pressed(void);

#ifdef __cplusplus
}
#endif
#endif /* DAIKIN_SENSORS_H */

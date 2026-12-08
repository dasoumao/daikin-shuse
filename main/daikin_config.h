#ifndef DAIKIN_CONFIG_H
#define DAIKIN_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 硬件型号开关：0 = BRY88AB151K（2代，含 SGP30 + 可选甲醛）；1 = BRY88AA151K（1代） */
#ifndef DAIKIN_MODEL_AA
#define DAIKIN_MODEL_AA         0
#endif

/* 树色空气检测仪（BLE）shuse.airm.ss006 官方 MIoT PID、广播名与固件版本 */
#define AIRM_FW_VERSION         "1.2.7"
#define AIRM_PID                0x6651
#define AIRM_BLE_NAME           "SS006"

/* 独立 NVS 命名空间与首次从原厂迁移魔数（用于免拆自动洗白旧 NVS） */
#define AIRM_NVS_NS             "dk_airm"
#define AIRM_NVS_KEY_CFG        "cfg"
#define AIRM_NVS_KEY_ID         "ident"
#define AIRM_NVS_KEY_FCNT       "fcnt"
#define AIRM_NVS_KEY_SGP_BASE   "sgp_base"
#define AIRM_NVS_KEY_CO2_ABC    "co2_abc"
#define AIRM_MIGRATION_MAGIC    0x6651DA1Bu

/* 米家树色 6 个属性槽位（顺序与 eid 对应） */
#define AIRM_SLOT_TEMP          0   /* 0x4C01 f32  3.1001 ℃ */
#define AIRM_SLOT_HUM           1   /* 0x4C08 f32  3.1008 % */
#define AIRM_SLOT_AQI           2   /* 0x4C1C u16  3.1028 AQI */
#define AIRM_SLOT_TVOC          3   /* 0x4C1F f32  3.1031 mg/m3 [0,2] */
#define AIRM_SLOT_CO2           4   /* 0x4C1D u16  3.1029 ppm */
#define AIRM_SLOT_HCHO          5   /* 0x4C1E f32  3.1030 mg/m3 [0,2] */
#define AIRM_SLOT_COUNT         6

/* AQI 上报模式：0 = 国标 HJ 633 IAQI；1 = 直接透传 PM2.5 (ug/m3) */
#define DAIKIN_AQI_MODE_IAQI    0
#define DAIKIN_AQI_MODE_PM25    1

/* 甲醛模式：0 = 自动探测 ZE08-CH2O；1 = 强制禁用（始终上报 0.00） */
#define DAIKIN_HCHO_AUTO        0
#define DAIKIN_HCHO_OFF         1

/* CM1106 手动 CO2 校准与硬件 ABC 合法范围 */
#define DAIKIN_CO2_CAL_MIN_PPM  400u
#define DAIKIN_CO2_CAL_MAX_PPM  1500u
#define DAIKIN_CO2_ABC_MIN_DAYS 1u
#define DAIKIN_CO2_ABC_MAX_DAYS 30u
#define DAIKIN_CO2_ABC_MIN_PPM  400u
#define DAIKIN_CO2_ABC_MAX_PPM  500u

/* 持久化用户配置（通过 Wi-Fi 维护网页或串口 CLI 修改） */
typedef struct {
    uint32_t magic;                /* AIRM_MIGRATION_MAGIC */
    int16_t  temp_offset_x10;      /* 温度负偏移 0.1℃，默认 45（即 -4.5℃） */
    int16_t  hum_offset_x10;       /* 湿度微调 0.1%，默认 0 */
    uint16_t tvoc_ug_per_ppb_x10;  /* SGP30 换算系数，默认 30 (= 3.0 ug/m3/ppb = 0.003 mg/m3/ppb) */
    uint16_t co2_cal_ppm;          /* 手动 CO2 校准基准（400~1500 ppm，默认 420） */
    uint8_t  aqi_mode;             /* 0=IAQI, 1=PM2.5 原始值 */
    uint8_t  hcho_mode;            /* 0=自动探测, 1=禁用 */
    uint8_t  led_enable;           /* 1=启用前面板空气指示灯，0=熄灭 */
    uint8_t  mac_idx;              /* 0..255：重绑/防冲突 MAC 轮换索引 */
} daikin_user_cfg_t;

static inline void daikin_cfg_set_defaults(daikin_user_cfg_t *cfg)
{
    cfg->magic = AIRM_MIGRATION_MAGIC;
    cfg->temp_offset_x10 = 45;
    cfg->hum_offset_x10 = 0;
    cfg->tvoc_ug_per_ppb_x10 = 30;
    cfg->co2_cal_ppm = 420;
    cfg->aqi_mode = DAIKIN_AQI_MODE_IAQI;
    cfg->hcho_mode = DAIKIN_HCHO_AUTO;
    cfg->led_enable = 1;
    cfg->mac_idx = 0;
}

#ifdef __cplusplus
}
#endif
#endif /* DAIKIN_CONFIG_H */

#ifndef MAINT_PORTAL_H
#define MAINT_PORTAL_H

#include <stdbool.h>
#include <stdint.h>

#include "daikin_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 是否已进入 Wi-Fi 维护与 OTA 网页模式 */
bool maint_portal_is_active(void);

/* 停止 BLE 协议栈并拉起临时 Wi-Fi SoftAP 维护网页（10 分钟无操作自动重启回纯 BLE） */
void maint_portal_start(const daikin_user_cfg_t *cfg, const uint8_t bt_mac_msb[6],
                        bool bound, const char *did_hex, uint32_t login_cnt);

#ifdef __cplusplus
}
#endif
#endif /* MAINT_PORTAL_H */

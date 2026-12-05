#ifndef GATT_MIOT_H
#define GATT_MIOT_H

#include <stddef.h>
#include <stdint.h>

#include "miot_ble/miot_auth.h"
#include "miot_ble/miot_device.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t conn_cnt;
    uint32_t disc_cnt;
    uint32_t wr10;
    uint32_t wr19;
    uint32_t wr1a;
    uint32_t wr1b;
} gatt_miot_stats_t;

void gatt_miot_register_svcs(void);
void gatt_miot_bind(miot_auth_t *auth, miot_device_t *dev);
void gatt_miot_set_pid(uint16_t pid);
void gatt_miot_on_connect(uint16_t conn_handle, uint16_t mtu);
void gatt_miot_on_disconnect(void);
void gatt_miot_on_mtu(uint16_t mtu);
void gatt_miot_on_subscribe(uint16_t attr_handle, int notify);
void gatt_miot_dump_handles(void);
void gatt_miot_get_stats(gatt_miot_stats_t *out);
int  gatt_miot_is_connected(void);

int gatt_miot_notify_spec(void *user, const uint8_t *d, size_t len);
int gatt_miot_notify_auth_0010(void *user, const uint8_t *d, size_t len);
int gatt_miot_notify_auth_0019(void *user, const uint8_t *d, size_t len);

#ifdef __cplusplus
}
#endif
#endif /* GATT_MIOT_H */

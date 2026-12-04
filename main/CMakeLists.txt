idf_component_register(
    SRCS "app_main.c"
         "airm_logic.c"
         "daikin_sensors.c"
         "gatt_miot.c"
         "maint_portal.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        miot_ble
        bt
        nvs_flash
        mbedtls
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_uart
        esp_timer
        esp_rom
        efuse
        app_update
        esp_hw_support
        esp_system
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
)

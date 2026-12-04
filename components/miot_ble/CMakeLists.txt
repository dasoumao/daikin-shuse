idf_component_register(
    SRCS "src/miot_beacon.c"
         "src/miot_crypto.c"
         "src/miot_auth.c"
         "src/miot_device.c"
         "src/miot_ag2.c"
         "src/miot_spec.c"
         "src/miot_props.c"
         "src/miot_profiles.c"
         "port/esp32/miot_port_esp32.c"
    INCLUDE_DIRS "include"
    REQUIRES mbedtls
    PRIV_REQUIRES esp_hw_support esp_system
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE MBEDTLS_DECLARE_PRIVATE_IDENTIFIERS)

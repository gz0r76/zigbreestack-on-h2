idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_uart
        nvs_flash
        esp-zigbee-lib
        esp-zboss-lib
)

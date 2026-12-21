idf_component_register(SRCS "main.c" "vusb_bridge.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_tinyusb esp_driver_sdspi esp_driver_spi esp_driver_gpio esp_driver_i2c esp_lcd fatfs sdmmc)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=format-truncation)

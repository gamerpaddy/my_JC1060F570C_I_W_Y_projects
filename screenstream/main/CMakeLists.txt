idf_component_register(SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd esp_driver_ledc esp_driver_i2c esp_driver_gpio esp_psram esp_eth esp_netif esp_event
             nvs_flash esp_wifi esp_driver_jpeg esp_timer esp_hw_support esp_system esp_common esp_mm
             lwip driver)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation)

idf_component_register(SRCS "main.c" "eth.c" "cam.c" "ui.c" "board.c" "gfx.c"
    INCLUDE_DIRS "."
    REQUIRES esp_eth esp_netif esp_event nvs_flash lwip esp_timer esp_hw_support esp_psram esp_mm
             esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_lcd fatfs sdmmc esp_driver_sdmmc esp_system esp_common driver)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation -Wno-unused-function)

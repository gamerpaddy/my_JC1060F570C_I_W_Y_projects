idf_component_register(SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd esp_driver_i2c esp_driver_i2s esp_driver_ledc esp_driver_gpio
             esp_driver_uart esp_driver_usb_serial_jtag esp_adc esp_psram esp_eth
             esp_netif esp_event fatfs sdmmc esp_driver_sdmmc nvs_flash esp_wifi
             esp_driver_jpeg esp_rom esp_timer esp_hw_support espressif__esp_tinyusb spi_flash esp_system esp_common driver)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation)

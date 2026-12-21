idf_component_register(SRCS "main.c" "board.c" "gfx.c" "font.c" "radio.c" "lan.c" "oui.c" "r3d.c" "scene.c" "ui.c"
    INCLUDE_DIRS "."
    EMBED_FILES "oui.bin"
    REQUIRES esp_lcd esp_driver_usb_serial_jtag esp_driver_ledc esp_driver_i2c esp_driver_gpio esp_psram esp_netif esp_event
             nvs_flash esp_wifi esp_timer esp_hal_lcd soc esp_hw_support esp_system esp_common lwip)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation)

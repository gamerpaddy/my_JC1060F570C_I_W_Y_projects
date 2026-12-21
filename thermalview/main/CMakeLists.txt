idf_component_register(
    SRCS "main.c" "board.c" "gfx.c" "uvc_host.c" "render.c" "gui.c" "save.c" "net.c" "web.c" "wifiui.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash esp_timer usb esp_lcd esp_driver_i2c esp_driver_ledc esp_driver_gpio esp_psram
             esp_hw_support esp_mm esp_system esp_wifi esp_netif esp_event esp_http_server esp_driver_jpeg esp_driver_dma lwip esp_common driver fatfs sdmmc esp_driver_sdmmc
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation -Wno-unused-function)

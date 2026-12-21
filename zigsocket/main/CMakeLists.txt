idf_component_register(
    SRCS "main.c" "board.c" "zb.c" "nw.c" "cam.c" "det.c" "gui.c"
    INCLUDE_DIRS "."
    REQUIRES esp_coex nvs_flash esp_timer esp_lcd esp_driver_i2c esp_driver_ledc esp_driver_gpio esp_psram
             esp_hw_support esp_system esp_common driver ieee802154 openthread esp_wifi esp_netif esp_event esp_http_client lwip esp_driver_jpeg mbedtls
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation -Wno-cpp)

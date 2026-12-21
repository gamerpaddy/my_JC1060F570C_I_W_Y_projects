idf_component_register(
    SRCS "main.c" "board.c" "rsp1.c" "dsp.c" "spectrum.c" "demod.c" "gui.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash esp_timer usb esp_lcd esp_driver_i2c esp_driver_i2s esp_driver_ledc
             esp_driver_gpio esp_psram esp_hw_support esp_system esp_common driver
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-misleading-indentation -Wno-unused-variable -Wno-format-truncation)

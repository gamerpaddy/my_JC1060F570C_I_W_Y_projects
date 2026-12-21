#include "nvs_flash.h"
#include "esp_log.h"
#include "board.h"
#include "gfx.h"
#include "eth.h"
#include "cam.h"
#include "ui.h"

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }
    cam_load_settings();
    ESP_ERROR_CHECK(board_init());
    gfx_init();
    gfx_fill(0, 0, LCD_W, LCD_H, C_BG); gfx_flush(0, LCD_H);
    eth_start();
    cam_start();
    ui_start();
}

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_system.h"
#include "board.h"
#include "rsp1.h"
#include "demod.h"
#include "gui.h"

static const char *TAG = "main";

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_LOGI(TAG, "RSP1 touch SDR starting (reset reason %d)", (int)esp_reset_reason());
    ESP_ERROR_CHECK(board_init());          /* LCD, touch, codec/I2S */
    ESP_ERROR_CHECK(rsp1_init());           /* USB host on the HS OTG port + driver tasks */
    demod_init();                           /* demodulator + speaker output */
    gui_start();                            /* GUI + controller tasks */
}

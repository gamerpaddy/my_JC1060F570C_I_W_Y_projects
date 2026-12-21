#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_system.h"
#include "board.h"
#include "gfx.h"
#include "uvc_host.h"
#include "render.h"
#include "save.h"
#include "gui.h"
#include "net.h"

static const char *TAG = "main";

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_LOGI(TAG, "thermal viewer starting (reset reason %d)", (int)esp_reset_reason());
    net_init();                             /* Wi-Fi with saved credentials + web server: first, it needs a lot of internal RAM */
    ESP_ERROR_CHECK(board_init());          /* LCD, touch */
    gfx_init();
    gui_start();                            /* loads settings into g_view first */
    ESP_ERROR_CHECK(uvc_init());            /* USB host on the HS OTG port + driver tasks */
    ESP_ERROR_CHECK(render_init());
    save_init();
}

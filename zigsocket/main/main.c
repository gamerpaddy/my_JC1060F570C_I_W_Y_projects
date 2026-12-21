#include "nvs_flash.h"
#include "esp_log.h"
#include "board.h"
#include "zb.h"
#include "gui.h"
#include "nw.h"

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(board_init());
    nw_start();
    cam_init();
    zb_start();
    gui_start();
#ifdef ZS_DEBUG_CAM
    extern void dbg_start(void); dbg_start();
#endif
}

#ifdef ZS_DEBUG_CAM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static void dbg_cam(void *a)
{
    nw_info_t i;
    do { vTaskDelay(pdMS_TO_TICKS(1000)); nw_info(&i); } while (i.state != NW_CONNECTED);
    vTaskDelay(pdMS_TO_TICKS(3000));
    { extern void det_start(int); det_start(0); }
    vTaskDelete(NULL);
}
void dbg_start(void) { xTaskCreate(dbg_cam, "dbgcam", 4096, NULL, 2, NULL); }
#endif

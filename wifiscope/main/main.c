/*
 * WifiScope: a Wi-Fi monitor for the JC1060F570C (ESP32-S31, 7" 1024x600 touch).
 * Everything comes from the board's own 2.4 GHz radio: the networks around, and the devices behind the joined one.
 */
#include <stdio.h>
#include "nvs_flash.h"
#include "board.h"
#include "radio.h"
#include "lan.h"
#include "ui.h"

void app_main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("\n=== wifiscope ===\n");
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND)
        printf("NVS unusable (%s): settings are not available, nothing erased\n", esp_err_to_name(e));
    if (board_init() != ESP_OK) { printf("board init failed\n"); return; }
    lan_start();
    radio_start();
    ui_start();
    printf("ready\n");
}

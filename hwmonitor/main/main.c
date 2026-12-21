/*
 * PC hardware monitor on the JC1060F570C (ESP32-S31, 7" 1024x600 touch).
 * The PC app in ../pc sends about 40 updates per second over Ethernet or Wi-Fi; see net.c for the protocol.
 */
#include <stdio.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "board.h"
#include "data.h"
#include "net.h"
#include "ui.h"

void app_main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("\n=== hwmonitor ===\n");
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    if (board_init() != ESP_OK) { printf("board init failed\n"); return; }
    data_init();
    net_start();
    ui_start();
    printf("ready: tcp %d, udp discovery %d\n", TCP_PORT, DISC_PORT);
}

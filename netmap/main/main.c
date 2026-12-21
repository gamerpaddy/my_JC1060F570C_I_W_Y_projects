/*
 * NetMap: a live 3D picture of the home network on the JC1060F570C (ESP32-S31, 7" 1024x600 touch).
 * Devices float around the router, their packets fly between them, coloured by protocol.
 * Sources: the board's own Ethernet / Wi-Fi (broadcasts, discovery) and the FRITZ!Box live capture (everything).
 */
#include <stdio.h>
#include "nvs_flash.h"
#include "board.h"
#include "cap.h"
#include "net.h"
#include "disc.h"
#include "fritz.h"
#include "ui.h"

void app_main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("\n=== netmap ===\n");
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    if (board_init() != ESP_OK) { printf("board init failed\n"); return; }
    cap_init();
    net_start();
    disc_start();
    fritz_start();
    ui_start();
    printf("ready\n");
}

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "eth.h"

static const char *TAG = "eth";
static esp_eth_handle_t g_eth;
static volatile bool g_link;
static char g_ip[16], g_speed[16] = "";

static void evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) {
            eth_speed_t sp; eth_duplex_t du;
            esp_eth_ioctl(g_eth, ETH_CMD_G_SPEED, &sp); esp_eth_ioctl(g_eth, ETH_CMD_G_DUPLEX_MODE, &du);
            snprintf(g_speed, sizeof g_speed, "%s %s", sp == ETH_SPEED_100M ? "100M" : "10M", du == ETH_DUPLEX_FULL ? "full" : "HALF");
            g_link = true; ESP_LOGI(TAG, "link up %s", g_speed);
        } else if (id == ETHERNET_EVENT_DISCONNECTED) { g_link = false; g_ip[0] = 0; ESP_LOGW(TAG, "link down"); }
    } else if (base == IP_EVENT && id == IP_EVENT_ETH_GOT_IP) {
        esp_netif_ip_info_t *i = &((ip_event_got_ip_t *)data)->ip_info;
        snprintf(g_ip, sizeof g_ip, IPSTR, IP2STR(&i->ip)); ESP_LOGI(TAG, "ip %s", g_ip);
    }
}

esp_err_t eth_start(void)
{
    esp_netif_init(); esp_event_loop_create_default();
    eth_esp32_emac_config_t emac = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac.smi_gpio.mdc_num = 53; emac.smi_gpio.mdio_num = 10;
    emac.interface = EMAC_DATA_INTERFACE_RMII;
    emac.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emac.clock_config.rmii.clock_gpio = 13;
    emac.emac_dataif_gpio.rmii.tx_en_num = 12; emac.emac_dataif_gpio.rmii.txd0_num = 8; emac.emac_dataif_gpio.rmii.txd1_num = 9;
    emac.emac_dataif_gpio.rmii.crs_dv_num = 15; emac.emac_dataif_gpio.rmii.rxd0_num = 19; emac.emac_dataif_gpio.rmii.rxd1_num = 18;
    eth_mac_config_t mc = ETH_MAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac, &mc);
    eth_phy_config_t pc = ETH_PHY_DEFAULT_CONFIG();
    pc.phy_addr = ESP_ETH_PHY_ADDR_AUTO; pc.reset_gpio_num = 17;
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&pc);
    esp_eth_config_t ec = ETH_DEFAULT_CONFIG(mac, phy);
    esp_err_t e = esp_eth_driver_install(&ec, &g_eth);
    if (e != ESP_OK) { ESP_LOGE(TAG, "driver install: %s", esp_err_to_name(e)); return e; }
    esp_netif_config_t nc = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *netif = esp_netif_new(&nc);
    esp_netif_attach(netif, esp_eth_new_netif_glue(g_eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, evt, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, evt, NULL);
    return esp_eth_start(g_eth);
}
bool eth_link(void) { return g_link; }
const char *eth_ip(void) { return g_ip; }
const char *eth_speed(void) { return g_speed; }

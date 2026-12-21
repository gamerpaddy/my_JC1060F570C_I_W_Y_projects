/*
 * lanspeed - Ethernet (IP101 RMII) throughput test for the JC1060F570C / ESP32-S31 board.
 *
 * Board side: brings up the EMAC like hwtest, then runs a TCP control server on :5001
 * and a UDP beacon on :5000 so the PC script (lanspeed.py) can find it.
 *   SINK            board receives until the PC half-closes, replies "OK bytes us cpu0 cpu1"
 *   SRC <secs>      board sends zeros for <secs>, then closes; stats via LAST
 *   RAW <secs> <mac> board pushes raw 1514 B frames straight into the EMAC (no lwIP/TCP)
 *   LAST            stats of the previous SRC/RAW test
 *   INFO            link speed/duplex, phy regs, heap, build knobs
 * Everything also logs on the USB-Serial-JTAG console.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "lwip/sockets.h"

static const char *TAG = "lanspeed";

static esp_eth_handle_t g_eth;
static esp_eth_mac_t *g_mac;
static volatile bool g_link, g_ip;
static esp_ip4_addr_t g_addr;
static uint8_t g_mymac[6];
static char g_last[200] = "none yet";

static void evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) {
            g_link = true;
            eth_speed_t sp; eth_duplex_t du;
            esp_eth_ioctl(g_eth, ETH_CMD_G_SPEED, &sp); esp_eth_ioctl(g_eth, ETH_CMD_G_DUPLEX_MODE, &du);
            ESP_LOGI(TAG, "link UP  %s %s", sp == ETH_SPEED_100M ? "100M" : "10M", du == ETH_DUPLEX_FULL ? "full" : "HALF");
        } else if (id == ETHERNET_EVENT_DISCONNECTED) { g_link = false; ESP_LOGW(TAG, "link DOWN"); }
    } else if (base == IP_EVENT && id == IP_EVENT_ETH_GOT_IP) {
        g_addr = ((ip_event_got_ip_t *)data)->ip_info.ip; g_ip = true;
        ESP_LOGI(TAG, "got IP " IPSTR, IP2STR(&g_addr));
    }
}

static esp_err_t eth_up(void)
{
    nvs_flash_init(); esp_netif_init(); esp_event_loop_create_default();
    eth_esp32_emac_config_t emac = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac.smi_gpio.mdc_num = 53; emac.smi_gpio.mdio_num = 10;
    emac.interface = EMAC_DATA_INTERFACE_RMII;
    emac.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emac.clock_config.rmii.clock_gpio = 13;
    emac.emac_dataif_gpio.rmii.tx_en_num = 12; emac.emac_dataif_gpio.rmii.txd0_num = 8; emac.emac_dataif_gpio.rmii.txd1_num = 9;
    emac.emac_dataif_gpio.rmii.crs_dv_num = 15; emac.emac_dataif_gpio.rmii.rxd0_num = 19; emac.emac_dataif_gpio.rmii.rxd1_num = 18;
    eth_mac_config_t mc = ETH_MAC_DEFAULT_CONFIG();
    g_mac = esp_eth_mac_new_esp32(&emac, &mc);
    eth_phy_config_t pc = ETH_PHY_DEFAULT_CONFIG();
    pc.phy_addr = ESP_ETH_PHY_ADDR_AUTO; pc.reset_gpio_num = 17;
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&pc);
    esp_eth_config_t ec = ETH_DEFAULT_CONFIG(g_mac, phy);
    esp_err_t e = esp_eth_driver_install(&ec, &g_eth);
    if (e != ESP_OK) { ESP_LOGE(TAG, "eth driver install: %s", esp_err_to_name(e)); return e; }
    esp_eth_ioctl(g_eth, ETH_CMD_G_MAC_ADDR, g_mymac);
    esp_netif_config_t nc = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *netif = esp_netif_new(&nc);
    esp_netif_attach(netif, esp_eth_new_netif_glue(g_eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, evt, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, evt, NULL);
    return esp_eth_start(g_eth);
}

/* ---- per-core CPU load between two points ---- */
typedef struct { uint32_t idle[2], total; } cpu_snap_t;
static void cpu_snap(cpu_snap_t *s)
{
    UBaseType_t n = uxTaskGetNumberOfTasks();
    TaskStatus_t *ts = malloc(n * sizeof *ts);
    s->idle[0] = s->idle[1] = 0;
    if (!ts) return;
    uint32_t tot;
    n = uxTaskGetSystemState(ts, n, &tot);
    for (UBaseType_t i = 0; i < n; i++)
        for (int c = 0; c < 2; c++)
            if (ts[i].xHandle == xTaskGetIdleTaskHandleForCore(c)) s->idle[c] = ts[i].ulRunTimeCounter;
    s->total = (uint32_t)esp_timer_get_time();
    free(ts);
}
static void cpu_pct(const cpu_snap_t *a, const cpu_snap_t *b, int *c0, int *c1)
{
    uint32_t dt = b->total - a->total; if (!dt) dt = 1;
    *c0 = 100 - (int)((uint64_t)(b->idle[0] - a->idle[0]) * 100 / dt);
    *c1 = 100 - (int)((uint64_t)(b->idle[1] - a->idle[1]) * 100 / dt);
    if (*c0 < 0) *c0 = 0; if (*c1 < 0) *c1 = 0;
}

static int send_all(int s, const char *m) { return send(s, m, strlen(m), 0); }
static int read_line(int s, char *b, int max)
{
    int n = 0; char c;
    while (n < max - 1 && recv(s, &c, 1, 0) == 1) { if (c == '\n') break; if (c != '\r') b[n++] = c; }
    b[n] = 0; return n;
}

static uint8_t *g_buf;
#define BUFSZ 16384

static void do_sink(int s)
{
    cpu_snap_t a, b; cpu_snap(&a);
    uint64_t total = 0; int64_t t0 = 0, t1 = 0; int n;
    while ((n = recv(s, g_buf, BUFSZ, 0)) > 0) { if (!t0) t0 = esp_timer_get_time(); total += n; t1 = esp_timer_get_time(); }
    cpu_snap(&b); int c0, c1; cpu_pct(&a, &b, &c0, &c1);
    int64_t us = t1 - t0; if (us <= 0) us = 1;
    char o[160];
    snprintf(o, sizeof o, "OK %" PRIu64 " %" PRId64 " %d %d\n", total, us, c0, c1);
    ESP_LOGI(TAG, "SINK  %.2f Mbit/s  (%" PRIu64 " B in %.2f s)  cpu0=%d%% cpu1=%d%%", total * 8.0 / us, total, us / 1e6, c0, c1);
    send_all(s, o);
}

static void do_src(int s, int secs)
{
    memset(g_buf, 0x5a, BUFSZ);
    cpu_snap_t a, b; cpu_snap(&a);
    uint64_t total = 0; int64_t t0 = esp_timer_get_time(), end = t0 + (int64_t)secs * 1000000;
    while (esp_timer_get_time() < end) { int n = send(s, g_buf, BUFSZ, 0); if (n <= 0) break; total += n; }
    int64_t us = esp_timer_get_time() - t0;
    cpu_snap(&b); int c0, c1; cpu_pct(&a, &b, &c0, &c1);
    snprintf(g_last, sizeof g_last, "SRC %" PRIu64 " %" PRId64 " %d %d", total, us, c0, c1);
    ESP_LOGI(TAG, "SRC   %.2f Mbit/s  (queued by lwIP)  cpu0=%d%% cpu1=%d%%", total * 8.0 / us, c0, c1);
}

static void do_raw(int s, int secs, const char *macs)
{
    uint8_t dst[6] = {0};
    if (sscanf(macs, "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", &dst[0], &dst[1], &dst[2], &dst[3], &dst[4], &dst[5]) != 6) { send_all(s, "ERR bad mac\n"); return; }
    uint8_t *f = heap_caps_malloc(1514, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!f) { send_all(s, "ERR nomem\n"); return; }
    memcpy(f, dst, 6); memcpy(f + 6, g_mymac, 6); f[12] = 0x88; f[13] = 0xB5; memset(f + 14, 0xa5, 1500);
    cpu_snap_t a, b; cpu_snap(&a);
    uint64_t frames = 0, fails = 0; int64_t t0 = esp_timer_get_time(), end = t0 + (int64_t)secs * 1000000;
    while (esp_timer_get_time() < end) {
        if (esp_eth_transmit(g_eth, f, 1514) == ESP_OK) frames++; else { fails++; taskYIELD(); }
    }
    int64_t us = esp_timer_get_time() - t0;
    cpu_snap(&b); int c0, c1; cpu_pct(&a, &b, &c0, &c1);
    free(f);
    char o[200];
    snprintf(o, sizeof o, "OK %" PRIu64 " %" PRId64 " %d %d %" PRIu64 "\n", frames * 1514, us, c0, c1, fails);
    snprintf(g_last, sizeof g_last, "RAW %s", o + 3);
    ESP_LOGI(TAG, "RAW   %.2f Mbit/s on the wire (L2 incl hdr)  fails=%" PRIu64 "  cpu0=%d%% cpu1=%d%%", frames * 1514 * 8.0 / us, fails, c0, c1);
    send_all(s, o);
}

static void do_info(int s)
{
    eth_speed_t sp = 0; eth_duplex_t du = 0; esp_eth_ioctl(g_eth, ETH_CMD_G_SPEED, &sp); esp_eth_ioctl(g_eth, ETH_CMD_G_DUPLEX_MODE, &du);
    int pa = -1; esp_eth_ioctl(g_eth, ETH_CMD_G_PHY_ADDR, &pa);
    uint32_t r0 = 0, r4 = 0, r5 = 0;                       /* BMCR, ANAR, ANLPAR */
    g_mac->read_phy_reg(g_mac, pa, 0, &r0); g_mac->read_phy_reg(g_mac, pa, 4, &r4); g_mac->read_phy_reg(g_mac, pa, 5, &r5);
    char o[400];
    snprintf(o, sizeof o, "OK link=%s speed=%s duplex=%s bmcr=%04" PRIx32 " anar=%04" PRIx32 " anlpar=%04" PRIx32
             " ethdma=%dx%d tcpwnd=%d snd=%d heap_int=%u psram=%u\n",
             g_link ? "up" : "down", sp == ETH_SPEED_100M ? "100M" : "10M", du == ETH_DUPLEX_FULL ? "full" : "HALF", r0, r4, r5,
             CONFIG_ETH_DMA_BUFFER_SIZE, CONFIG_ETH_DMA_RX_BUFFER_NUM, CONFIG_LWIP_TCP_WND_DEFAULT, CONFIG_LWIP_TCP_SND_BUF_DEFAULT,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    ESP_LOGI(TAG, "%s", o);
    send_all(s, o);
}

static void server_task(void *p)
{
    g_buf = heap_caps_malloc(BUFSZ, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    int ls = socket(AF_INET, SOCK_STREAM, 0); int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(5001), .sin_addr.s_addr = htonl(INADDR_ANY) };
    bind(ls, (struct sockaddr *)&a, sizeof a); listen(ls, 2);
    for (;;) {
        int s = accept(ls, NULL, NULL); if (s < 0) continue;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        struct timeval tv = { .tv_sec = 30 }; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv); setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        char line[96]; read_line(s, line, sizeof line);
        int secs; char mac[32];
        if (!strcmp(line, "SINK")) do_sink(s);
        else if (sscanf(line, "SRC %d", &secs) == 1) do_src(s, secs);
        else if (sscanf(line, "RAW %d %31s", &secs, mac) == 2) do_raw(s, secs, mac);
        else if (!strcmp(line, "LAST")) { char o[220]; snprintf(o, sizeof o, "%s\n", g_last); send_all(s, o); }
        else if (!strcmp(line, "INFO")) do_info(s);
        else send_all(s, "ERR unknown\n");
        shutdown(s, SHUT_RDWR); close(s);
    }
}

static void beacon_task(void *p)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0); int one = 1;
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, &one, sizeof one);
    struct sockaddr_in d = { .sin_family = AF_INET, .sin_port = htons(5000), .sin_addr.s_addr = htonl(INADDR_BROADCAST) };
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (!g_ip) continue;
        char m[80]; snprintf(m, sizeof m, "LANSPEED " IPSTR " %02x:%02x:%02x:%02x:%02x:%02x", IP2STR(&g_addr), g_mymac[0], g_mymac[1], g_mymac[2], g_mymac[3], g_mymac[4], g_mymac[5]);
        sendto(s, m, strlen(m), 0, (struct sockaddr *)&d, sizeof d);
    }
}

void app_main(void)
{
    if (eth_up() != ESP_OK) return;
    xTaskCreate(server_task, "srv", 6144, NULL, 5, NULL);
    xTaskCreate(beacon_task, "beacon", 3072, NULL, 3, NULL);
}

/*
 * Wire protocol
 *   TCP TCP_PORT, PC -> board: "HWM1" + u32 LE length + <length> bytes of UTF-8 text (one snapshot, see data.c)
 *                 board -> PC: 'A' once the snapshot is taken
 *   UDP DISC_PORT: PC broadcasts "HWMON?", board answers "HWMON <tcp port> <ethernet ip|-> <wifi ip|->"
 *
 * One task owns the Wi-Fi driver: it runs the commands from the UI and reconnects to the strongest saved network.
 */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_eth.h"
#include "nvs.h"
#include "lwip/sockets.h"
#include "net.h"
#include "data.h"

static const char *TAG = "net";
#define MAX_MSG (32 * 1024)

typedef struct { char ssid[33], pass[65]; } cred_t;
typedef struct { uint8_t n; cred_t e[NET_SAVED]; } creds_t;
typedef enum { CMD_SCAN, CMD_CONNECT, CMD_SAVED, CMD_FORGET } cmd_kind_t;
typedef struct { cmd_kind_t kind; int index; cred_t cred; } cmd_t;

#define BIT_IP   BIT0
#define BIT_DOWN BIT1

static net_status_t s_st;
static creds_t s_creds;
static net_ap_t s_ap[NET_SCAN];
static int s_nap;
static SemaphoreHandle_t s_lock;
static QueueHandle_t s_cmds;
static EventGroupHandle_t s_ev;
static volatile uint32_t s_ver;
static volatile bool s_hold;
static esp_eth_handle_t s_eth;

void net_ethernet(bool on)
{
    esp_err_t e = !s_eth ? ESP_ERR_INVALID_STATE : on ? esp_eth_start(s_eth) : esp_eth_stop(s_eth);
    ESP_LOGW(TAG, "debug: Ethernet %s: %s", on ? "start" : "stop", esp_err_to_name(e));
}

#define LOCK()   xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() do { s_ver++; xSemaphoreGive(s_lock); } while (0)

uint32_t net_version(void) { return s_ver; }

void net_status(net_status_t *st)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *st = s_st;
    xSemaphoreGive(s_lock);
    if (st->wl == WL_CONNECTED) {
        wifi_ap_record_t r;
        if (esp_wifi_sta_get_ap_info(&r) == ESP_OK) st->rssi = r.rssi;
    }
}

int net_scan_results(net_ap_t *out, int max)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_nap < max ? s_nap : max;
    memcpy(out, s_ap, n * sizeof *out);
    xSemaphoreGive(s_lock);
    return n;
}

int net_saved(char ssids[NET_SAVED][33])
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_creds.n;
    for (int i = 0; i < n; i++) strlcpy(ssids[i], s_creds.e[i].ssid, 33);
    xSemaphoreGive(s_lock);
    return n;
}

void net_hold(bool h) { s_hold = h; }

static void send_cmd(const cmd_t *c) { xQueueSend(s_cmds, c, 0); }
void net_scan(void)
{
    LOCK(); s_st.scanning = true; s_nap = 0; UNLOCK();
    cmd_t c = { .kind = CMD_SCAN };
    send_cmd(&c);
}
void net_connect(const char *ssid, const char *pass)
{
    cmd_t c = { .kind = CMD_CONNECT };
    strlcpy(c.cred.ssid, ssid, sizeof c.cred.ssid);
    strlcpy(c.cred.pass, pass, sizeof c.cred.pass);
    LOCK(); s_st.wl = WL_CONNECTING; strlcpy(s_st.ssid, ssid, sizeof s_st.ssid); s_st.msg[0] = 0; UNLOCK();
    send_cmd(&c);
}
void net_connect_saved(int i) { cmd_t c = { .kind = CMD_SAVED, .index = i }; send_cmd(&c); }
void net_forget(int i) { cmd_t c = { .kind = CMD_FORGET, .index = i }; send_cmd(&c); }

/* ---- saved networks ---- */
static void creds_store(void)
{
    nvs_handle_t h;
    if (nvs_open("hwmon", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "nets", &s_creds, sizeof s_creds);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void creds_load(void)
{
    nvs_handle_t h;
    size_t n = sizeof s_creds;
    if (nvs_open("hwmon", NVS_READONLY, &h) == ESP_OK) {
        esp_err_t e = nvs_get_blob(h, "nets", &s_creds, &n);
        nvs_close(h);
        if (e == ESP_OK && n == sizeof s_creds && s_creds.n <= NET_SAVED) return;
    }
    memset(&s_creds, 0, sizeof s_creds);
    if (nvs_open("wifi", NVS_READONLY, &h) == ESP_OK) {     /* take over the network saved by earlier firmware */
        size_t a = sizeof s_creds.e[0].ssid, b = sizeof s_creds.e[0].pass;
        if (nvs_get_str(h, "ssid", s_creds.e[0].ssid, &a) == ESP_OK && nvs_get_str(h, "pass", s_creds.e[0].pass, &b) == ESP_OK
            && s_creds.e[0].ssid[0]) { s_creds.n = 1; creds_store(); }
        nvs_close(h);
    }
}

/* most recently used first */
static void creds_remember(const cred_t *c)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int i;
    for (i = 0; i < s_creds.n; i++) if (!strcmp(s_creds.e[i].ssid, c->ssid)) break;
    bool same = i == 0 && s_creds.n && !strcmp(s_creds.e[0].pass, c->pass);
    if (!same) {
        if (i == s_creds.n && s_creds.n < NET_SAVED) s_creds.n++;
        if (i >= NET_SAVED) i = NET_SAVED - 1;
        memmove(&s_creds.e[1], &s_creds.e[0], i * sizeof s_creds.e[0]);
        s_creds.e[0] = *c;
    }
    xSemaphoreGive(s_lock);
    if (!same) creds_store();
}

/* ---- events ---- */
static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) { LOCK(); s_st.eth_link = true; UNLOCK(); ESP_LOGI(TAG, "Ethernet link up"); }
        else if (id == ETHERNET_EVENT_DISCONNECTED || id == ETHERNET_EVENT_STOP) { LOCK(); s_st.eth_link = false; s_st.eth_ip[0] = 0; UNLOCK(); ESP_LOGI(TAG, "Ethernet link down"); }
    } else if (base == IP_EVENT) {
        ip_event_got_ip_t *e = data;
        LOCK();
        if (id == IP_EVENT_ETH_GOT_IP) { snprintf(s_st.eth_ip, sizeof s_st.eth_ip, IPSTR, IP2STR(&e->ip_info.ip)); ESP_LOGI(TAG, "Ethernet IP %s", s_st.eth_ip); }
        else if (id == IP_EVENT_STA_GOT_IP) { snprintf(s_st.wl_ip, sizeof s_st.wl_ip, IPSTR, IP2STR(&e->ip_info.ip)); ESP_LOGI(TAG, "Wi-Fi IP %s", s_st.wl_ip); }
        UNLOCK();
        if (id == IP_EVENT_STA_GOT_IP) xEventGroupSetBits(s_ev, BIT_IP);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "Wi-Fi disconnected, reason %d", d->reason);
        LOCK();
        s_st.wl_ip[0] = 0;
        if (s_st.wl == WL_CONNECTED) s_st.wl = WL_IDLE;
        UNLOCK();
        xEventGroupSetBits(s_ev, BIT_DOWN);
    }
}

/* ---- Wi-Fi task ---- */
static void do_scan(void)
{
    static wifi_ap_record_t recs[30];
    uint16_t n = 30;
    esp_err_t e = esp_wifi_scan_start(NULL, true);
    if (e == ESP_OK) e = esp_wifi_scan_get_ap_records(&n, recs);
    if (e != ESP_OK) { ESP_LOGW(TAG, "scan: %s", esp_err_to_name(e)); n = 0; }
    for (int i = 1; i < n; i++) {                                     /* strongest first */
        wifi_ap_record_t t = recs[i];
        int j = i - 1;
        while (j >= 0 && recs[j].rssi < t.rssi) { recs[j + 1] = recs[j]; j--; }
        recs[j + 1] = t;
    }
    LOCK();
    s_nap = 0;
    for (int i = 0; i < n && s_nap < NET_SCAN; i++) {
        const char *ss = (const char *)recs[i].ssid;
        if (!ss[0]) continue;
        bool dup = false;
        for (int k = 0; k < s_nap; k++) if (!strcmp(s_ap[k].ssid, ss)) dup = true;
        if (dup) continue;
        net_ap_t *a = &s_ap[s_nap++];
        strlcpy(a->ssid, ss, sizeof a->ssid);
        a->rssi = recs[i].rssi;
        a->open = recs[i].authmode == WIFI_AUTH_OPEN;
        a->saved = false;
        for (int k = 0; k < s_creds.n; k++) if (!strcmp(s_creds.e[k].ssid, ss)) a->saved = true;
    }
    s_st.scanning = false;
    UNLOCK();
    ESP_LOGI(TAG, "scan: %d networks", s_nap);
}

static void drop(void)
{
    xEventGroupClearBits(s_ev, BIT_DOWN);
    if (esp_wifi_disconnect() == ESP_OK) xEventGroupWaitBits(s_ev, BIT_DOWN, pdTRUE, pdFALSE, pdMS_TO_TICKS(400));
}

static bool try_connect(const cred_t *c, bool user)
{
    drop();
    LOCK(); s_st.wl = WL_CONNECTING; s_st.wl_ip[0] = 0; strlcpy(s_st.ssid, c->ssid, sizeof s_st.ssid); if (user) s_st.msg[0] = 0; UNLOCK();
    wifi_config_t wc = { 0 };
    memcpy(wc.sta.ssid, c->ssid, strnlen(c->ssid, sizeof wc.sta.ssid));
    memcpy(wc.sta.password, c->pass, strnlen(c->pass, sizeof wc.sta.password));
    wc.sta.pmf_cfg.capable = true;
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    bool ok = false;
    int64_t end = esp_timer_get_time() + 15000000;
    for (int attempt = 0; attempt < 3 && !ok && esp_timer_get_time() < end; attempt++) {
        xEventGroupClearBits(s_ev, BIT_IP | BIT_DOWN);
        if (esp_wifi_connect() != ESP_OK) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        int64_t left = (end - esp_timer_get_time()) / 1000;
        EventBits_t b = xEventGroupWaitBits(s_ev, BIT_IP | BIT_DOWN, pdTRUE, pdFALSE, pdMS_TO_TICKS(left > 0 ? left : 1));
        ok = b & BIT_IP;
        if (!b) break;
    }
    LOCK();
    s_st.wl = ok ? WL_CONNECTED : user ? WL_FAILED : WL_IDLE;
    if (user) {
        s_st.msg_bad = !ok;
        if (ok) snprintf(s_st.msg, sizeof s_st.msg, "Connected to %s - saved", c->ssid);
        else snprintf(s_st.msg, sizeof s_st.msg, "Could not connect to %s - wrong password?", c->ssid);
    }
    UNLOCK();
    if (ok) creds_remember(c);
    else drop();
    ESP_LOGI(TAG, "connect '%s': %s", c->ssid, ok ? "ok" : "failed");
    return ok;
}

static void auto_connect(void)
{
    if (!s_creds.n) return;
    do_scan();
    int pick = -1;
    for (int a = 0; a < s_nap && pick < 0; a++)                       /* scan list is sorted by signal */
        for (int k = 0; k < s_creds.n; k++) if (!strcmp(s_ap[a].ssid, s_creds.e[k].ssid)) { pick = k; break; }
    static int rotate;
    if (pick < 0) pick = rotate++ % s_creds.n;                        /* not seen: may be hidden */
    cred_t c = s_creds.e[pick];
    try_connect(&c, false);
}

static void wifi_task(void *arg)
{
    int64_t next_auto = 0;
    int backoff = 5;
    for (;;) {
        cmd_t c;
        if (xQueueReceive(s_cmds, &c, pdMS_TO_TICKS(500)) == pdTRUE) {
            switch (c.kind) {
            case CMD_SCAN:
                if (s_st.wl == WL_CONNECTING) drop();
                do_scan();
                break;
            case CMD_CONNECT:
                try_connect(&c.cred, true);
                break;
            case CMD_SAVED:
                if (c.index < s_creds.n) { cred_t cr = s_creds.e[c.index]; try_connect(&cr, true); }
                break;
            case CMD_FORGET:
                if (c.index < s_creds.n) {
                    bool active = !strcmp(s_st.ssid, s_creds.e[c.index].ssid);
                    LOCK();
                    memmove(&s_creds.e[c.index], &s_creds.e[c.index + 1], (s_creds.n - c.index - 1) * sizeof s_creds.e[0]);
                    memset(&s_creds.e[--s_creds.n], 0, sizeof s_creds.e[0]);
                    snprintf(s_st.msg, sizeof s_st.msg, "Network removed");
                    s_st.msg_bad = false;
                    UNLOCK();
                    creds_store();
                    if (active) { drop(); LOCK(); s_st.wl = WL_IDLE; s_st.ssid[0] = 0; s_st.wl_ip[0] = 0; UNLOCK(); }
                }
                break;
            }
            next_auto = esp_timer_get_time() + 4000000;
            backoff = 5;
            continue;
        }
        if (s_st.wl == WL_CONNECTED) { backoff = 5; next_auto = 0; continue; }
        if (!s_hold && esp_timer_get_time() >= next_auto) {
            auto_connect();
            next_auto = esp_timer_get_time() + (int64_t)backoff * 1000000;
            if (backoff < 40) backoff *= 2;                           /* scanning disturbs Ethernet-only use: slow down */
        }
    }
}

/* ---- server ---- */
static bool recv_all(int fd, void *p, size_t n)
{
    uint8_t *b = p;
    while (n) {
        int r = recv(fd, b, n, 0);
        if (r <= 0) return false;
        b += r; n -= r;
    }
    return true;
}

static void server_task(void *arg)
{
    char *buf = heap_caps_malloc(MAX_MSG + 1, MALLOC_CAP_SPIRAM);
    int one = 1, ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(TCP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (!buf || bind(ls, (struct sockaddr *)&sa, sizeof sa) != 0 || listen(ls, 2) != 0) { ESP_LOGE(TAG, "server start failed"); vTaskDelete(NULL); }
    for (;;) {
        struct sockaddr_in ca; socklen_t cl = sizeof ca;
        int fd = accept(ls, (struct sockaddr *)&ca, &cl);
        if (fd < 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        struct timeval tmo = { .tv_sec = 5 };
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tmo, sizeof tmo);
        char ip[16];
        inet_ntoa_r(ca.sin_addr, ip, sizeof ip);
        ESP_LOGI(TAG, "PC connected: %s", ip);
        LOCK(); strlcpy(s_st.peer, ip, sizeof s_st.peer); UNLOCK();
        data_new_connection();
        int64_t last = esp_timer_get_time();
        uint32_t count = 0, bytes = 0;
        int64_t t_log = last;
        for (;;) {
            fd_set rs; FD_ZERO(&rs); FD_SET(fd, &rs); FD_SET(ls, &rs);
            struct timeval tv = { .tv_sec = 1 };
            int sr = select((fd > ls ? fd : ls) + 1, &rs, NULL, NULL, &tv);
            if (sr < 0) break;
            if (esp_timer_get_time() - last > 10000000) { ESP_LOGW(TAG, "PC went silent"); break; }
            if (sr == 0) continue;
            if (FD_ISSET(ls, &rs)) break;                             /* a new client takes over */
            uint8_t h[8];
            if (!recv_all(fd, h, 8) || memcmp(h, "HWM1", 4)) break;
            uint32_t len = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
            if (len > MAX_MSG || !recv_all(fd, buf, len)) break;
            buf[len] = 0;
            data_feed(buf);
            last = esp_timer_get_time();
            count++;
            bytes += len;
            if (last - t_log >= 5000000) {
                ESP_LOGI(TAG, "receiving %.1f snapshots/s, %.1f KB/s", count * 1e6 / (last - t_log), bytes * 1e6 / 1024 / (last - t_log));
                count = bytes = 0;
                t_log = last;
            }
            if (send(fd, "A", 1, 0) != 1) break;
        }
        close(fd);
        ESP_LOGI(TAG, "PC disconnected");
        LOCK(); s_st.peer[0] = 0; UNLOCK();
    }
}

static void disc_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(DISC_PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(s, (struct sockaddr *)&sa, sizeof sa) != 0) { ESP_LOGE(TAG, "discovery bind failed"); vTaskDelete(NULL); }
    for (;;) {
        char b[32]; struct sockaddr_in from; socklen_t fl = sizeof from;
        int r = recvfrom(s, b, sizeof b, 0, (struct sockaddr *)&from, &fl);
        if (r < 6 || memcmp(b, "HWMON?", 6)) continue;
        net_status_t st;
        net_status(&st);
        char reply[64];
        int n = snprintf(reply, sizeof reply, "HWMON %d %s %s", TCP_PORT, st.eth_ip[0] ? st.eth_ip : "-", st.wl_ip[0] ? st.wl_ip : "-");
        sendto(s, reply, n, 0, (struct sockaddr *)&from, fl);
    }
}

/* ---- start ---- */
static void eth_start(void)
{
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
    esp_eth_handle_t eth = NULL;
    if (!mac || !phy || esp_eth_driver_install(&ec, &eth) != ESP_OK) { ESP_LOGE(TAG, "Ethernet init failed"); return; }
    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_ETH();
    base.route_prio = 150;                                            /* prefer the cable over Wi-Fi */
    esp_netif_config_t nc = { .base = &base, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH };
    esp_netif_t *netif = esp_netif_new(&nc);
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, on_event, NULL);
    esp_eth_start(eth);
    s_eth = eth;
}

void net_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_cmds = xQueueCreate(4, sizeof(cmd_t));
    s_ev = xEventGroupCreate();
    creds_load();
    esp_netif_init();
    esp_event_loop_create_default();
    eth_start();

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t c = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&c) != ESP_OK) {
        ESP_LOGE(TAG, "wifi init failed");
    } else {
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
        esp_wifi_set_storage(WIFI_STORAGE_RAM);
        esp_wifi_set_mode(WIFI_MODE_STA);
        esp_wifi_start();
        esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "%d saved network(s)", s_creds.n);
        xTaskCreate(wifi_task, "wifi_mgr", 5120, NULL, 4, NULL);
    }
    xTaskCreate(server_task, "server", 6144, NULL, 5, NULL);
    xTaskCreate(disc_task, "disc", 4096, NULL, 4, NULL);
}

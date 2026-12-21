#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs.h"
#include "nw.h"
#include "zb.h"

static const char *TAG = "nw";
#define MAX_AP 24

static nw_ap_t s_ap[MAX_AP];
static int s_ap_n;
static volatile bool s_scanning, s_started;
static volatile nw_state_t s_state = NW_IDLE;
static char s_ssid[33], s_pass[65], s_ip[16];
static bool s_saved, s_want_conn;
static int s_retry;
static bool s_saved_pause;
static volatile bool s_cam_busy;

/* Wi-Fi and the Zigbee coordinator share one radio. Zigbee normally has priority (its receiver is always on and
 * would starve Wi-Fi scans/association); while Wi-Fi needs the air (scan, connect, camera traffic) Zigbee yields. */
static void radio_update(void)
{
    zb_radio_wifi_first(s_scanning || s_state == NW_CONNECTING || s_cam_busy);
}
void nw_cam_busy(bool b) { s_cam_busy = b; radio_update(); }
static SemaphoreHandle_t s_mx;
static esp_netif_t *s_netif;

static void load_saved(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK) return;
    size_t a = sizeof s_ssid, b = sizeof s_pass;
    if (nvs_get_str(h, "ssid", s_ssid, &a) == ESP_OK && nvs_get_str(h, "pass", s_pass, &b) == ESP_OK && s_ssid[0]) s_saved = true;
    nvs_close(h);
}

static void do_connect(void)
{
    wifi_config_t c;
    memset(&c, 0, sizeof c);
    strlcpy((char *)c.sta.ssid, s_ssid, sizeof c.sta.ssid);
    strlcpy((char *)c.sta.password, s_pass, sizeof c.sta.password);
    c.sta.threshold.authmode = s_pass[0] ? WIFI_AUTH_WEP : WIFI_AUTH_OPEN;
    c.sta.pmf_cfg.capable = true;
    esp_wifi_disconnect();
    esp_wifi_set_config(WIFI_IF_STA, &c);
    s_state = NW_CONNECTING;
    radio_update();
    esp_wifi_connect();
}

static void on_scan_done(void)
{
    uint16_t n = 0;
    esp_wifi_scan_get_ap_num(&n);
    ESP_LOGI(TAG, "scan done: %d APs", n);
    if (n > 40) n = 40;
    wifi_ap_record_t *r = calloc(n ? n : 1, sizeof *r);
    if (!r) { s_scanning = false; return; }
    esp_wifi_scan_get_ap_records(&n, r);
    xSemaphoreTake(s_mx, portMAX_DELAY);
    s_ap_n = 0;
    for (int i = 0; i < n; i++) {
        if (!r[i].ssid[0]) continue;
        int k;
        for (k = 0; k < s_ap_n; k++) if (!strcmp(s_ap[k].ssid, (char *)r[i].ssid)) break;
        if (k < s_ap_n) { if (r[i].rssi > s_ap[k].rssi) s_ap[k].rssi = r[i].rssi; continue; }
        if (s_ap_n >= MAX_AP) break;
        strlcpy(s_ap[s_ap_n].ssid, (char *)r[i].ssid, sizeof s_ap[0].ssid);
        s_ap[s_ap_n].rssi = r[i].rssi;
        s_ap[s_ap_n].secured = r[i].authmode != WIFI_AUTH_OPEN;
        s_ap[s_ap_n].chan = r[i].primary;
        s_ap_n++;
    }
    for (int i = 1; i < s_ap_n; i++) {                       /* strongest first */
        nw_ap_t t = s_ap[i]; int j = i - 1;
        while (j >= 0 && s_ap[j].rssi < t.rssi) { s_ap[j + 1] = s_ap[j]; j--; }
        s_ap[j + 1] = t;
    }
    xSemaphoreGive(s_mx);
    free(r);
    s_scanning = false;
    radio_update();
}

static void ev(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_START:
            s_started = true;
            if (s_saved) { s_retry = 0; do_connect(); }
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            ESP_LOGW(TAG, "disconnected reason %d", ((wifi_event_sta_disconnected_t *)data)->reason);
            s_ip[0] = 0;
            if (s_want_conn || (s_saved && !s_saved_pause)) {
                if (s_retry < 6) { s_retry++; s_state = NW_CONNECTING; esp_wifi_connect(); }
                else { s_state = NW_FAILED; s_want_conn = false; radio_update(); }
            } else s_state = NW_IDLE;
            break;
        case WIFI_EVENT_SCAN_DONE: on_scan_done(); break;
        default: break;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(s_ip, sizeof s_ip, IPSTR, IP2STR(&e->ip_info.ip));
        s_state = NW_CONNECTED;
        s_retry = 0;
        radio_update();
        ESP_LOGI(TAG, "got ip %s", s_ip);
    }
}

void nw_start(void)
{
    s_mx = xSemaphoreCreateMutex();
    load_saved();
    s_want_conn = false;
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_netif = esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, ev, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, ev, NULL);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
}

void nw_scan(void)
{
    if (!s_started || s_scanning) return;
    wifi_scan_config_t sc;
    memset(&sc, 0, sizeof sc);
    sc.scan_time.active.min = 120; sc.scan_time.active.max = 200; sc.show_hidden = false;
    if (s_state == NW_CONNECTING) return;          /* the driver refuses scans while associating; try again later */
    s_scanning = true;
    radio_update();
    esp_err_t e = esp_wifi_scan_start(&sc, false);
    ESP_LOGI(TAG, "scan start: %s", esp_err_to_name(e));
    if (e != ESP_OK) { s_scanning = false; radio_update(); }
}

int nw_aps(nw_ap_t *out, int max)
{
    xSemaphoreTake(s_mx, portMAX_DELAY);
    int n = s_ap_n < max ? s_ap_n : max;
    memcpy(out, s_ap, n * sizeof *out);
    xSemaphoreGive(s_mx);
    return n;
}

void nw_connect(const char *ssid, const char *pass, bool save)
{
    strlcpy(s_ssid, ssid, sizeof s_ssid);
    strlcpy(s_pass, pass, sizeof s_pass);
    s_want_conn = true; s_retry = 0; s_saved_pause = false;
    if (save) {
        nvs_handle_t h;
        if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_str(h, "ssid", s_ssid); nvs_set_str(h, "pass", s_pass); nvs_commit(h); nvs_close(h);
        }
        s_saved = true;
    }
    do_connect();
}

void nw_forget(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_all(h); nvs_commit(h); nvs_close(h); }
    s_saved = false; s_want_conn = false; s_ssid[0] = s_pass[0] = 0;
    esp_wifi_disconnect();
    s_state = NW_IDLE;
}

void nw_info(nw_info_t *i)
{
    memset(i, 0, sizeof *i);
    i->state = s_state; i->scanning = s_scanning; i->saved = s_saved;
    strlcpy(i->ssid, s_ssid, sizeof i->ssid);
    strlcpy(i->ip, s_ip, sizeof i->ip);
    if (s_state == NW_CONNECTED) {
        wifi_ap_record_t r;
        if (esp_wifi_sta_get_ap_info(&r) == ESP_OK) i->rssi = r.rssi;
    }
    i->ap_count = s_ap_n;
}

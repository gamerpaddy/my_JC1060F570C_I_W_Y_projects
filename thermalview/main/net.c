#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "net.h"

static const char *TAG = "net";
static char s_ip[16], s_ssid[33], s_pass[65];
static volatile bool s_auto;
static volatile int s_fails, s_ver;

const char *net_ip(void) { return s_ip; }
const char *net_saved_ssid(void) { return s_ssid; }
int net_version(void) { return s_ver; }

static void evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(s_ip, sizeof s_ip, IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "Wi-Fi IP %s", s_ip);
    } else if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) { if (s_auto) esp_wifi_connect(); }
        else if (id == WIFI_EVENT_STA_DISCONNECTED) { s_ip[0] = 0; s_fails++; if (s_auto) esp_wifi_connect(); }
    }
    s_ver++;
}

static void creds_load(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) == ESP_OK) {
        size_t n = sizeof s_ssid; if (nvs_get_str(h, "ssid", s_ssid, &n) != ESP_OK) s_ssid[0] = 0;
        n = sizeof s_pass;        if (nvs_get_str(h, "pass", s_pass, &n) != ESP_OK) s_pass[0] = 0;
        nvs_close(h);
    }
}

static void creds_save(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid); nvs_set_str(h, "pass", pass); nvs_commit(h); nvs_close(h);
    }
    strlcpy(s_ssid, ssid, sizeof s_ssid); strlcpy(s_pass, pass, sizeof s_pass);
}

void net_forget(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_all(h); nvs_commit(h); nvs_close(h); }
    s_ssid[0] = s_pass[0] = 0;
    s_auto = false; esp_wifi_disconnect(); s_ip[0] = 0; s_ver++;
}

static void apply(const char *ssid, const char *pass)
{
    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, ssid, sizeof wc.sta.ssid);
    strlcpy((char *)wc.sta.password, pass, sizeof wc.sta.password);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
}

void net_resume(void)
{
    if (!s_ssid[0]) { s_auto = false; return; }
    apply(s_ssid, s_pass);
    s_fails = 0; s_auto = true;
    esp_wifi_disconnect();
    esp_wifi_connect();
}

int net_scan(net_ap_t *out, int max)
{
    s_auto = false; esp_wifi_disconnect(); vTaskDelay(pdMS_TO_TICKS(200));
    wifi_ap_record_t recs[24]; uint16_t n = 24;
    int cnt = 0;
    if (esp_wifi_scan_start(NULL, true) == ESP_OK && esp_wifi_scan_get_ap_records(&n, recs) == ESP_OK) {
        for (int i = 0; i < n - 1; i++) for (int j = i + 1; j < n; j++)
            if (recs[j].rssi > recs[i].rssi) { wifi_ap_record_t t = recs[i]; recs[i] = recs[j]; recs[j] = t; }
        for (int i = 0; i < n && cnt < max; i++) {
            const char *ss = (const char *)recs[i].ssid;
            if (!ss[0]) continue;
            bool dup = false;
            for (int k = 0; k < cnt; k++) if (!strcmp(out[k].ssid, ss)) dup = true;
            if (dup) continue;
            strlcpy(out[cnt].ssid, ss, sizeof out[0].ssid);
            out[cnt].rssi = recs[i].rssi;
            out[cnt].open = recs[i].authmode == WIFI_AUTH_OPEN;
            cnt++;
        }
    }
    return cnt;
}

bool net_connect(const char *ssid, const char *pass)
{
    s_auto = false; esp_wifi_disconnect(); vTaskDelay(pdMS_TO_TICKS(300));
    s_ip[0] = 0;
    apply(ssid, pass);
    s_fails = 0;
    esp_wifi_connect();
    for (int t = 0; t < 150 && !s_ip[0] && s_fails < 3; t++) vTaskDelay(pdMS_TO_TICKS(100));
    if (s_ip[0]) { creds_save(ssid, pass); s_auto = true; ESP_LOGI(TAG, "connected to '%s', saved", ssid); return true; }
    esp_wifi_disconnect();
    ESP_LOGW(TAG, "connect to '%s' failed", ssid);
    return false;
}

static void start_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_wifi_start();
    web_start();
    vTaskDelete(NULL);
}

void net_init(void)
{
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t c = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&c) != ESP_OK) { ESP_LOGE(TAG, "wifi init failed"); return; }
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, evt, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, evt, NULL);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);   /* only used if the AP offers 40 MHz on 2.4 GHz */
    esp_wifi_set_ps(WIFI_PS_NONE);                     /* power save adds latency and cuts throughput */
    creds_load();
    if (s_ssid[0]) { apply(s_ssid, s_pass); s_auto = true; ESP_LOGI(TAG, "using saved network '%s'", s_ssid); }
    else ESP_LOGI(TAG, "no saved network");
    /* The radio start-up (PHY calibration) is a big current spike; do it after the camera has enumerated. The Wi-Fi
     * driver itself is initialised above, early, because it needs a lot of internal RAM. */
    xTaskCreate(start_task, "wifi_start", 4096, NULL, 3, NULL);
}

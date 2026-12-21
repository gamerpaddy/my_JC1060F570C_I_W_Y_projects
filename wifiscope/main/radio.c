/*
 * One task owns the Wi-Fi driver. Not connected: it steps through the channels and reads every beacon (receive only).
 * Connected: the radio has to stay on the network's channel, so it runs a short background scan now and then.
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
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_private/wifi.h"
#include "nvs.h"
#include "radio.h"
#include "lan.h"

static const char *TAG = "radio";
const char *const SEC_NAME[SEC_COUNT] = { "Open", "OWE", "WEP", "WPA", "WPA2", "WPA2/3", "WPA3", "Enterprise", "Secured" };

#define NSAVED 6                    /* same record as the earlier firmware keeps in NVS "hwmon" */
typedef struct { char ssid[33], pass[65]; } cred_t;
typedef struct { uint8_t n; cred_t e[NSAVED]; } creds_t;
typedef struct { uint8_t kind; cred_t cred; } cmd_t;
enum { CMD_CONNECT, CMD_DISCONNECT };
#define BIT_IP   BIT0
#define BIT_DOWN BIT1
#define NSTA 192

static EXT_RAM_BSS_ATTR ap_t s_ap[MAXAP];
static EXT_RAM_BSS_ATTR struct { uint8_t sta[6], bssid[6]; uint32_t at; } s_sta[NSTA];
static creds_t s_creds;
static SemaphoreHandle_t s_lock;
static QueueHandle_t s_cmds;
static EventGroupHandle_t s_ev;
static link_t s_link;
static air_t s_air = { .hop = 1 };
static volatile uint32_t s_frames;
static char s_auto[33];
static esp_netif_t *s_wl;
static volatile bool s_have_wl_ip;

#define LOCK()   xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_lock)

/* ---- access point table ---- */
static ap_t *slot_for(const uint8_t *bssid, int64_t now)
{
    ap_t *free_ = NULL, *old = NULL;
    for (int i = 0; i < MAXAP; i++) {
        ap_t *a = &s_ap[i];
        if (!a->used) { if (!free_) free_ = a; continue; }
        if (!memcmp(a->bssid, bssid, 6)) return a;
        if (!old || a->last_seen < old->last_seen) old = a;
    }
    ap_t *a = free_ ? free_ : old;
    memset(a, 0, sizeof *a);
    a->used = true;
    memcpy(a->bssid, bssid, 6);
    a->stations = -1;
    a->busy = -1;
    a->width = 20;
    a->sec = SEC_UNKNOWN;
    a->first_seen = now;
    a->rssi_min = 0;
    a->rssi_max = -127;
    return a;
}

static void signal_in(ap_t *a, int rssi, int64_t now)
{
    a->level = a->last_seen && now - a->last_seen < 20000000 ? a->level + (rssi - a->level) * 0.2f : rssi;
    a->rssi = rssi;
    if (rssi > a->rssi_max) a->rssi_max = rssi;
    if (rssi < a->rssi_min) a->rssi_min = rssi;
    a->last_seen = now;
}

static inline uint16_t le16(const uint8_t *p) { return p[0] | p[1] << 8; }
static inline uint16_t be16(const uint8_t *p) { return p[0] << 8 | p[1]; }

static void wps_attrs(ap_t *a, const uint8_t *p, int n)
{
    char maker[20] = "", model[24] = "";
    while (n >= 4) {
        int id = be16(p), len = be16(p + 2);
        if (len > n - 4) break;
        if (id == 0x1021) { int k = len < 19 ? len : 19; memcpy(maker, p + 4, k); maker[k] = 0; }
        if (id == 0x1023 || (id == 0x1011 && !model[0])) { int k = len < 23 ? len : 23; memcpy(model, p + 4, k); model[k] = 0; }
        p += 4 + len;
        n -= 4 + len;
    }
    if (model[0]) {
        for (char *c = model; *c; c++) if ((uint8_t)*c < 32 || (uint8_t)*c > 126) *c = ' ';
        for (char *c = maker; *c; c++) if ((uint8_t)*c < 32 || (uint8_t)*c > 126) *c = ' ';
        if (maker[0] && !strstr(model, maker)) snprintf(a->model, sizeof a->model, "%s %s", maker, model);
        else strlcpy(a->model, model, sizeof a->model);
    }
}

/* RSN or WPA element body: version, group cipher, pairwise list, key management list, capabilities */
static void rsn_parse(ap_t *a, const uint8_t *p, int n, bool *psk, bool *sae, bool *eap, bool *owe)
{
    if (n < 8) return;
    int i = 6;
    int np = le16(p + i);
    i += 2;
    for (int k = 0; k < np && i + 4 <= n; k++, i += 4) {
        int t = p[i + 3];
        if (t == 4) a->ccmp = true;
        else if (t == 2) a->tkip = true;
        else if (t == 8 || t == 9) a->gcmp = true;
    }
    if (i + 2 > n) return;
    int na = le16(p + i);
    i += 2;
    for (int k = 0; k < na && i + 4 <= n; k++, i += 4) {
        int t = p[i + 3];
        if (t == 2 || t == 6 || t == 4) *psk = true;
        else if (t == 8 || t == 9 || t == 24 || t == 25) *sae = true;
        else if (t == 18) *owe = true;
        else if (t == 1 || t == 3 || t == 5 || t == 11 || t == 12) *eap = true;
    }
    if (i + 2 <= n) { a->pmf_req = p[i] & 0x40; a->pmf_cap = p[i] & 0x80; }
}

static void parse_beacon(const uint8_t *f, int len, int rssi, int heard_on, bool beacon)
{
    const uint8_t *bssid = f + 16, *ie = f + 36, *end = f + len;
    int cap = le16(f + 34), chan = 0, secoff = 0;
    for (const uint8_t *p = ie; p + 2 <= end && p + 2 + p[1] <= end; p += 2 + p[1]) {
        if (p[0] == 3 && p[1] >= 1) chan = p[2];
        if (p[0] == 61 && p[1] >= 2) { chan = p[2]; secoff = (p[3] & 3) == 1 ? 1 : (p[3] & 3) == 3 ? -1 : 0; }
    }
    if (!chan) chan = heard_on;
    if (chan < 1 || chan > 14) return;
    int64_t now = esp_timer_get_time();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2)) != pdTRUE) return;
    ap_t *a = slot_for(bssid, now);
    a->chan = chan;
    signal_in(a, rssi, now);
    if (beacon) a->beacons++;
    uint64_t tsf;
    memcpy(&tsf, f + 24, 8);
    a->uptime_us = tsf;
    a->beacon_int = le16(f + 32);

    bool rsn = false, wpa = false, psk = false, sae = false, eap = false, owe = false, ht = false, vht = false, he = false, eht = false;
    int width = 20, streams = 1;
    a->ccmp = a->tkip = a->gcmp = false;
    for (const uint8_t *p = ie; p + 2 <= end && p + 2 + p[1] <= end; p += 2 + p[1]) {
        int id = p[0], n = p[1];
        const uint8_t *d = p + 2;
        if (id == 0 && n && n <= 32 && d[0]) { memcpy(a->ssid, d, n); a->ssid[n] = 0; }
        else if (id == 7 && n >= 2) { a->country[0] = d[0]; a->country[1] = d[1]; a->country[2] = 0; }
        else if (id == 11 && n >= 3) { a->stations = le16(d); a->busy = d[2] * 100 / 255; }
        else if (id == 45 && n >= 7) {
            ht = true;
            streams = 0;
            for (int i = 3; i < 7; i++) if (d[i]) streams++;
            if (!streams) streams = 1;
        }
        else if (id == 61 && n >= 2 && secoff) width = 40;
        else if (id == 191) vht = true;
        else if (id == 255 && n >= 1) {
            if (d[0] == 35 || d[0] == 36) he = true;
            if (d[0] == 106 || d[0] == 108) eht = true;
        }
        else if (id == 48 && n >= 2) { rsn = true; rsn_parse(a, d, n, &psk, &sae, &eap, &owe); }
        else if (id == 221 && n >= 4 && d[0] == 0 && d[1] == 0x50 && d[2] == 0xF2) {
            if (d[3] == 1) { wpa = true; if (!rsn) { bool x = false; rsn_parse(a, d + 4, n - 4, &x, &x, &x, &x); } }
            else if (d[3] == 4) { a->wps = true; wps_attrs(a, d + 4, n - 4); }
        }
    }
    a->above = width == 40 ? secoff : 0;
    a->width = width;
    a->streams = streams;
    a->gen = eht ? 7 : he ? 6 : vht ? 5 : ht ? 4 : 0;
    a->max_rate = a->gen >= 7 ? streams * (width == 40 ? 344 : 172) : a->gen == 6 ? streams * (width == 40 ? 287 : 143)
                : a->gen >= 4 ? streams * (width == 40 ? 150 : 72) : 54;
    a->sec = rsn ? (owe ? SEC_OWE : sae && psk ? SEC_WPA23 : sae ? SEC_WPA3 : eap && !psk ? SEC_EAP : SEC_WPA2)
             : wpa ? SEC_WPA : (cap & 0x10) ? SEC_WEP : SEC_OPEN;
    a->beacon_seen = true;
    UNLOCK();
}

static void client_heard(const uint8_t *sta, const uint8_t *bssid)
{
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000);
    int old = 0;
    for (int i = 0; i < NSTA; i++) {
        if (!memcmp(s_sta[i].sta, sta, 6)) { memcpy(s_sta[i].bssid, bssid, 6); s_sta[i].at = now; return; }
        if (s_sta[i].at < s_sta[old].at) old = i;
    }
    memcpy(s_sta[old].sta, sta, 6);
    memcpy(s_sta[old].bssid, bssid, 6);
    s_sta[old].at = now;
}

static void sniff(void *buf, wifi_promiscuous_pkt_type_t type)
{
    const wifi_promiscuous_pkt_t *p = buf;
    const uint8_t *f = p->payload;
    int len = (int)p->rx_ctrl.sig_len - 4;
    if (p->rx_ctrl.rx_state || len < 24) return;
    s_frames++;
    int ft = (f[0] >> 2) & 3, st = f[0] >> 4;
    if (type == WIFI_PKT_MGMT && ft == 0 && (st == 8 || st == 5) && len >= 38) {
        parse_beacon(f, len, p->rx_ctrl.rssi, p->rx_ctrl.channel, st == 8);
    } else if (type == WIFI_PKT_DATA && ft == 2) {
        int ds = f[1] & 3;                              /* only the addresses are looked at, never the contents */
        const uint8_t *sta = ds == 1 ? f + 10 : ds == 2 ? f + 4 : NULL, *bssid = ds == 1 ? f + 4 : f + 10;
        if (sta && !(sta[0] & 1)) client_heard(sta, bssid);
    }
}

/* once per 2 s: history, client counts, forget what has gone */
static void housekeeping(void)
{
    static int64_t next;
    int64_t now = esp_timer_get_time();
    if (now < next) return;
    next = now + 2000000;
    uint32_t sec = now / 1000000;
    LOCK();
    for (int i = 0; i < MAXAP; i++) {
        ap_t *a = &s_ap[i];
        if (!a->used) continue;
        if (now - a->last_seen > 90000000LL && !s_air.paused) { a->used = false; continue; }
        a->hist[a->ihist] = now - a->last_seen < 30000000 ? (int8_t)a->level : -100;
        a->ihist = (a->ihist + 1) % AP_HIST;
        if (a->nhist < AP_HIST) a->nhist++;
        int n = 0;
        for (int k = 0; k < NSTA; k++)
            if (s_sta[k].at && sec - s_sta[k].at < 120 && !memcmp(s_sta[k].bssid, a->bssid, 6)) n++;
        a->heard = n;
    }
    UNLOCK();
}

void radio_snapshot(ap_t *out) { LOCK(); memcpy(out, s_ap, sizeof s_ap); UNLOCK(); }
void radio_air(air_t *out) { *out = s_air; }
void radio_link(link_t *out)
{
    LOCK();
    *out = s_link;
    UNLOCK();
    if (out->state == LINK_CONNECTED) {
        wifi_ap_record_t r;
        if (esp_wifi_sta_get_ap_info(&r) == ESP_OK) { out->rssi = r.rssi; out->chan = r.primary; memcpy(out->bssid, r.bssid, 6); }
    }
}
void radio_pause(bool on) { s_air.paused = on; }

esp_netif_t *radio_netif(void) { return s_have_wl_ip ? s_wl : NULL; }

/* ---- saved networks ---- */
static void creds_load(void)
{
    nvs_handle_t h;
    size_t n = sizeof s_creds;
    if (nvs_open("hwmon", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, "nets", &s_creds, &n) != ESP_OK || n != sizeof s_creds || s_creds.n > NSAVED) memset(&s_creds, 0, sizeof s_creds);
        nvs_close(h);
    }
    if (nvs_open("wifiscope", NVS_READONLY, &h) == ESP_OK) {
        size_t a = sizeof s_auto;
        if (nvs_get_str(h, "auto", s_auto, &a) != ESP_OK) s_auto[0] = 0;
        nvs_close(h);
    }
}

static void save_auto(const char *ssid)
{
    strlcpy(s_auto, ssid, sizeof s_auto);
    nvs_handle_t h;
    if (nvs_open("wifiscope", NVS_READWRITE, &h) != ESP_OK) return;
    if (ssid[0]) nvs_set_str(h, "auto", ssid); else nvs_erase_key(h, "auto");
    nvs_commit(h);
    nvs_close(h);
}

static void creds_remember(const cred_t *c)
{
    int i;
    LOCK();
    for (i = 0; i < s_creds.n; i++) if (!strcmp(s_creds.e[i].ssid, c->ssid)) break;
    if (i < s_creds.n && !strcmp(s_creds.e[i].pass, c->pass)) { UNLOCK(); return; }
    if (i == s_creds.n && s_creds.n < NSAVED) s_creds.n++;
    if (i >= NSAVED) i = NSAVED - 1;
    memmove(&s_creds.e[1], &s_creds.e[0], i * sizeof s_creds.e[0]);
    s_creds.e[0] = *c;
    UNLOCK();
    nvs_handle_t h;
    if (nvs_open("hwmon", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "nets", &s_creds, sizeof s_creds);
        nvs_commit(h);
        nvs_close(h);
    }
}

bool radio_saved_pass(const char *ssid, char pass[65])
{
    bool found = false;
    LOCK();
    for (int i = 0; i < s_creds.n && !found; i++)
        if (!strcmp(s_creds.e[i].ssid, ssid)) { if (pass) strlcpy(pass, s_creds.e[i].pass, 65); found = true; }
    UNLOCK();
    return found;
}

static void send_cmd(const cmd_t *c) { xQueueSend(s_cmds, c, 0); }

void radio_connect(const char *ssid, const char *pass)
{
    cmd_t c = { .kind = CMD_CONNECT };
    strlcpy(c.cred.ssid, ssid, sizeof c.cred.ssid);
    strlcpy(c.cred.pass, pass, sizeof c.cred.pass);
    LOCK(); s_link.state = LINK_CONNECTING; strlcpy(s_link.ssid, ssid, sizeof s_link.ssid); s_link.msg[0] = 0; UNLOCK();
    send_cmd(&c);
}
void radio_disconnect(void) { cmd_t c = { .kind = CMD_DISCONNECT }; send_cmd(&c); }

/* ---- events and received frames ---- */
static esp_err_t wifi_in(void *buf, uint16_t len, void *eb)
{
    lan_frame(buf, len);
    return esp_netif_receive(s_wl, buf, len, eb);
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        esp_wifi_internal_reg_rxcb(WIFI_IF_STA, wifi_in);
        s_have_wl_ip = true;
        xEventGroupSetBits(s_ev, BIT_IP);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "disconnected, reason %d", d->reason);
        s_have_wl_ip = false;
        LOCK();
        if (s_link.state == LINK_CONNECTED) s_link.state = LINK_IDLE;
        UNLOCK();
        xEventGroupSetBits(s_ev, BIT_DOWN);
    }
}

/* ---- the radio task ---- */
static void drop(void)
{
    xEventGroupClearBits(s_ev, BIT_DOWN);
    if (esp_wifi_disconnect() == ESP_OK) xEventGroupWaitBits(s_ev, BIT_DOWN, pdTRUE, pdFALSE, pdMS_TO_TICKS(400));
    s_have_wl_ip = false;
}

static void try_connect(const cred_t *c, bool user)
{
    drop();
    LOCK(); s_link.state = LINK_CONNECTING; strlcpy(s_link.ssid, c->ssid, sizeof s_link.ssid); UNLOCK();
    wifi_config_t wc = { 0 };
    memcpy(wc.sta.ssid, c->ssid, strnlen(c->ssid, sizeof wc.sta.ssid));
    memcpy(wc.sta.password, c->pass, strnlen(c->pass, sizeof wc.sta.password));
    wc.sta.pmf_cfg.capable = true;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    bool ok = false;
    int64_t end = esp_timer_get_time() + 18000000;
    for (int attempt = 0; attempt < 3 && !ok && esp_timer_get_time() < end; attempt++) {
        xEventGroupClearBits(s_ev, BIT_IP | BIT_DOWN);
        if (esp_wifi_connect() != ESP_OK) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        int64_t left = (end - esp_timer_get_time()) / 1000;
        EventBits_t b = xEventGroupWaitBits(s_ev, BIT_IP | BIT_DOWN, pdTRUE, pdFALSE, pdMS_TO_TICKS(left > 0 ? left : 1));
        ok = b & BIT_IP;
        if (!b) break;
    }
    if (ok) {
        creds_remember(c);
        if (user) save_auto(c->ssid);
    } else drop();
    LOCK();
    s_link.state = ok ? LINK_CONNECTED : user ? LINK_FAILED : LINK_IDLE;
    if (ok) s_link.msg[0] = 0;
    else if (user) snprintf(s_link.msg, sizeof s_link.msg, "Could not join %.32s - wrong password?", c->ssid);
    UNLOCK();
    ESP_LOGI(TAG, "connect '%s': %s", c->ssid, ok ? "ok" : "failed");
}

static void background_scan(void)
{
    static wifi_ap_record_t rec[40];
    wifi_scan_config_t sc = { .scan_type = WIFI_SCAN_TYPE_PASSIVE, .scan_time.passive = 120, .show_hidden = true, .home_chan_dwell_time = 80 };
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) return;
    uint16_t n = 40;
    if (esp_wifi_scan_get_ap_records(&n, rec) != ESP_OK) return;
    int64_t now = esp_timer_get_time();
    LOCK();
    for (int i = 0; i < n; i++) {
        wifi_ap_record_t *r = &rec[i];
        ap_t *a = slot_for(r->bssid, now);
        a->chan = r->primary;
        if (r->ssid[0]) strlcpy(a->ssid, (const char *)r->ssid, sizeof a->ssid);
        signal_in(a, r->rssi, now);
        if (!a->beacon_seen) {
            a->sec = r->authmode == WIFI_AUTH_OPEN ? SEC_OPEN : r->authmode == WIFI_AUTH_WEP ? SEC_WEP : r->authmode == WIFI_AUTH_WPA_PSK ? SEC_WPA
                   : r->authmode == WIFI_AUTH_WPA3_PSK ? SEC_WPA3 : r->authmode == WIFI_AUTH_WPA2_WPA3_PSK ? SEC_WPA23 : SEC_WPA2;
            a->gen = r->phy_11ax ? 6 : r->phy_11n ? 4 : 0;
            a->above = r->second == WIFI_SECOND_CHAN_ABOVE ? 1 : r->second == WIFI_SECOND_CHAN_BELOW ? -1 : 0;
            a->width = a->above ? 40 : 20;
        }
    }
    s_air.sweeps++;
    UNLOCK();
}

static void radio_task(void *arg)
{
    background_scan();
    int64_t next_scan = 0, next_auto = 3000000, t_ch = esp_timer_get_time();
    int ch = 0;
    for (;;) {
        cmd_t c;
        bool connected = s_link.state == LINK_CONNECTED;
        TickType_t wait = pdMS_TO_TICKS(connected || s_air.paused ? 250 : 170);
        if (xQueueReceive(s_cmds, &c, wait) == pdTRUE) {
            if (c.kind == CMD_CONNECT) try_connect(&c.cred, true);
            else {
                drop();
                save_auto("");
                LOCK(); s_link.state = LINK_IDLE; s_link.ssid[0] = s_link.msg[0] = 0; UNLOCK();
            }
            next_scan = esp_timer_get_time() + 1000000;
            next_auto = esp_timer_get_time() + 20000000;
            s_frames = 0;
            t_ch = esp_timer_get_time();
            continue;
        }
        housekeeping();
        int64_t now = esp_timer_get_time();
        float dt = (now - t_ch) / 1e6f;
        if (connected) {
            wifi_ap_record_t r;
            if (esp_wifi_sta_get_ap_info(&r) == ESP_OK) {
                s_air.hop = r.primary;
                if (dt > 0.9f && r.primary <= NCH) { s_air.fps[r.primary] += (s_frames / dt - s_air.fps[r.primary]) * 0.4f; s_air.frames += s_frames; s_frames = 0; t_ch = now; }
            }
            if (now >= next_scan && !s_air.paused) {
                background_scan();
                next_scan = esp_timer_get_time() + 12000000;
                s_frames = 0;
                t_ch = esp_timer_get_time();
            }
            continue;
        }
        if (ch && dt > 0.05f) {
            float f = s_frames / dt;
            s_air.fps[ch] = s_air.sweeps ? s_air.fps[ch] + (f - s_air.fps[ch]) * 0.5f : f;
            s_air.frames += s_frames;
        }
        if (s_auto[0] && now >= next_auto) {             /* rejoin the network the user chose before */
            char pass[65];
            next_auto = now + 60000000;
            bool seen = false;
            LOCK();
            for (int i = 0; i < MAXAP; i++) if (s_ap[i].used && !strcmp(s_ap[i].ssid, s_auto)) seen = true;
            UNLOCK();
            if (seen && radio_saved_pass(s_auto, pass)) {
                cred_t cr = { 0 };
                strlcpy(cr.ssid, s_auto, sizeof cr.ssid);
                strlcpy(cr.pass, pass, sizeof cr.pass);
                try_connect(&cr, false);
                continue;
            }
            if (!seen) next_auto = now + 5000000;
        }
        if (s_air.paused) { s_frames = 0; continue; }
        ch = ch % NCH + 1;
        if (ch == 1) s_air.sweeps++;
        s_air.hop = ch;
        esp_err_t e = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
        if (e != ESP_OK) ESP_LOGW(TAG, "channel %d: %s", ch, esp_err_to_name(e));
        s_frames = 0;
        t_ch = esp_timer_get_time();
    }
}

/* ---- start ---- */
void radio_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_cmds = xQueueCreate(4, sizeof(cmd_t));
    s_ev = xEventGroupCreate();
    memset(s_ap, 0, sizeof s_ap);
    memset(s_sta, 0, sizeof s_sta);
    creds_load();
    esp_netif_init();
    esp_event_loop_create_default();
    s_wl = esp_netif_create_default_wifi_sta();
    wifi_init_config_t c = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&c) != ESP_OK) { ESP_LOGE(TAG, "wifi init failed"); return; }
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_start();
    esp_wifi_set_country_code("DE", true);
    esp_wifi_set_ps(WIFI_PS_NONE);
    wifi_promiscuous_filter_t flt = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA };
    esp_wifi_set_promiscuous_filter(&flt);
    esp_wifi_set_promiscuous_rx_cb(sniff);
    esp_err_t e = esp_wifi_set_promiscuous(true);
    ESP_LOGI(TAG, "listening: %s, %d saved network(s)", esp_err_to_name(e), s_creds.n);
    xTaskCreatePinnedToCore(radio_task, "radio", 5120, NULL, 4, NULL, 0);
}

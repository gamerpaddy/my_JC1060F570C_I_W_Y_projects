/* Screen layout, touch, the list, the detail panel, the keyboard, and a debug console on USB serial. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "nvs.h"
#include "board.h"
#include "scene.h"
#include "oui.h"
#include "ui.h"

#define C_BAR    RGB565(12, 18, 34)
#define C_BTN    RGB565(34, 48, 82)
#define C_ON     RGB565(30, 104, 208)
#define C_OK     RGB565(26, 128, 72)
#define C_DANGER RGB565(146, 46, 56)
#define C_LINE   RGB565(34, 46, 76)
#define PANEL_W  300
#define ROW_H    44
#define ROWS     10

enum { V_SPECTRUM, V_ORBIT, V_LIST, V_DEVICES, V_COUNT };
enum { S_MAIN, S_KEYS };
enum { ID_TAB = 10, ID_CHAN = 20, ID_PAUSE = 40, ID_LIGHT, ID_CLOSE, ID_CONNECT, ID_DISCONNECT, ID_PORTS, ID_RESCAN, ID_UP, ID_DOWN,
       ID_BACK, ID_OK, ID_SHOW, ID_SHIFT, ID_SYM, ID_SPACE, ID_DEL,
       ID_ROW = 100, ID_KEY = 200 };

typedef struct { int16_t x, y, w, h; int id; } hot_t;
static hot_t s_hot[96];
static int s_nhot;
static int s_view, s_chan, s_screen, s_scroll, s_bright = 90;
static bool s_paused;
static uint32_t s_ver = 1, s_drawn[3];
static volatile bool s_shot;
static QueueHandle_t s_cmds;
typedef struct { int16_t a, b; uint8_t kind; } cmd_t;
enum { CMD_TAP, CMD_DRAG, CMD_VIEW, CMD_CHAN, CMD_ZOOM };

static ap_t *s_ap;
static host_t *s_dev;
static air_t s_air;
static link_t s_link;
static lan_info_t s_lan;
static uint8_t s_order[MAXAP];
static int s_norder;
static uint8_t s_sel_mac[6];
static uint32_t s_sel_ip;
static bool s_has_sel_ap;
static int s_best;

static char s_kb_ssid[33], s_kb[65];
static bool s_kb_show;
static int s_layer;

/* ---- small widgets (drawn straight into the frame buffer) ---- */
static void hot(int x, int y, int w, int h, int id) { if (s_nhot < 96) s_hot[s_nhot++] = (hot_t){ x, y, w, h, id }; }

static void button(int x, int y, int w, int h, const char *label, uint16_t bg, int id)
{
    gfx_round(x, y, w, h, 8, bg);
    const font_t *f = h >= 56 ? &F_L : &F_M;
    if (h < 40 || gfx_text_w(f, label) > w - 6) f = &F_S;
    gfx_text_c(x + w / 2, y + (h - f->line_h) / 2, f, label, C_TEXT);
    hot(x, y, w, h, id);
}

/* ---- data ---- */
static int sel_ap_slot(void)
{
    if (!s_has_sel_ap) return -1;
    for (int i = 0; i < MAXAP; i++) if (s_ap[i].used && !memcmp(s_ap[i].bssid, s_sel_mac, 6)) return i;
    return -1;
}
static int sel_dev_slot(void)
{
    for (int i = 0; s_sel_ip && i < MAXDEV; i++) if (s_dev[i].used && s_dev[i].ip == s_sel_ip) return i;
    return -1;
}
static bool panel_open(void) { return s_view == V_DEVICES ? sel_dev_slot() >= 0 : sel_ap_slot() >= 0; }

/* strongest first; neighbours only swap when clearly different, so nothing jumps about */
static void sort_order(void)
{
    static bool in[MAXAP];
    int n = 0;
    memset(in, 0, sizeof in);
    for (int i = 0; i < s_norder; i++) {
        int s = s_order[i];
        if (s_ap[s].used && (!s_chan || s_ap[s].chan == s_chan) && !in[s]) { s_order[n++] = s; in[s] = true; }
    }
    for (int s = 0; s < MAXAP; s++)
        if (s_ap[s].used && (!s_chan || s_ap[s].chan == s_chan) && !in[s]) {
            int k = 0;
            while (k < n && s_ap[s_order[k]].level >= s_ap[s].level) k++;
            memmove(&s_order[k + 1], &s_order[k], n - k);
            s_order[k] = s;
            n++;
        }
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && s_ap[s_order[j]].level > s_ap[s_order[j - 1]].level + 4; j--) {
            uint8_t t = s_order[j]; s_order[j] = s_order[j - 1]; s_order[j - 1] = t;
        }
    s_norder = n;
}

/* least occupied: sum of the other networks' signals, weighted by how much their spectrum overlaps */
static void best_channel(void)
{
    static const uint8_t C[] = { 1, 6, 11 };
    float low = 1e30f;
    int best = 0;
    bool any = false;
    for (int i = 0; i < MAXAP; i++) if (s_ap[i].used) any = true;
    for (int k = 0; k < 3; k++) {
        float load = 0, f = chan_mhz(C[k]);
        for (int i = 0; i < MAXAP; i++) {
            const ap_t *a = &s_ap[i];
            if (!a->used) continue;
            float w = a->width >= 40 ? a->width : 20, gap = fabsf(f - ap_center_mhz(a)), over = (w + 20) / 2 - gap;
            if (over > 0) load += powf(10, (a->level + 95) / 20.0f) * fminf(1, over / 20);
        }
        if (load < low) { low = load; best = C[k]; }
    }
    s_best = any ? best : 0;
}

static void refresh(void)
{
    radio_snapshot(s_ap);
    radio_air(&s_air);
    radio_link(&s_link);
    lan_snapshot(s_dev, &s_lan);
    sort_order();
    best_channel();
}

static const char *ago(char *b, int cap, int64_t t)
{
    int s = (int)((esp_timer_get_time() - t) / 1000000);
    if (s < 5) strlcpy(b, "just now", cap);
    else if (s < 90) snprintf(b, cap, "%d s ago", s);
    else if (s < 5400) snprintf(b, cap, "%d min ago", s / 60);
    else snprintf(b, cap, "%d h ago", s / 3600);
    return b;
}

/* ---- bars ---- */
static void draw_top(void)
{
    static const char *const TAB[V_COUNT] = { "Spectrum", "Orbit", "List", "Devices" };
    gfx_fill(0, 0, LCD_W, VIEW_TOP, C_BAR);
    gfx_fill(0, VIEW_TOP - 1, LCD_W, 1, C_LINE);
    gfx_text(14, 8, &F_L, "WifiScope", C_CYAN);
    for (int i = 0; i < V_COUNT; i++) {
        int x = 180 + i * 114;
        button(x, 6, 108, 36, TAB[i], s_view == i ? C_ON : C_BTN, ID_TAB + i);
    }
    char l[80];
    uint16_t dot;
    if (s_link.state == LINK_CONNECTED) { snprintf(l, sizeof l, "%.24s  %d dBm", s_link.ssid, s_link.rssi); dot = C_GREEN; }
    else if (s_link.state == LINK_CONNECTING) { snprintf(l, sizeof l, "Joining %.22s...", s_link.ssid); dot = C_AMBER; }
    else if (s_link.state == LINK_FAILED) { strlcpy(l, s_link.msg, sizeof l); dot = C_RED; }
    else if (s_paused) { strlcpy(l, "Paused", sizeof l); dot = C_AMBER; }
    else {
        float total = 0;
        for (int ch = 1; ch <= NCH; ch++) total += s_air.fps[ch];
        snprintf(l, sizeof l, "Listening on channel %d  -  %.0f frames/s on air", s_air.hop, total);
        dot = C_CYAN;
    }
    int w = gfx_text_w(&F_S, l);
    if (w > 340) w = 340;
    gfx_round(1010 - w - 22, 18, 12, 12, 6, dot);
    gfx_text_fit(1010 - w, 13, 342, &F_S, l, C_TEXT);
}

/* the 13 channels: how many networks sit on each and how busy the air is; tap one to see only its networks */
static void draw_bottom(void)
{
    gfx_fill(0, VIEW_BOT, LCD_W, LCD_H - VIEW_BOT, C_BAR);
    gfx_fill(0, VIEW_BOT, LCD_W, 1, C_LINE);
    int count[NCH + 2] = { 0 };
    for (int i = 0; i < MAXAP; i++) if (s_ap[i].used && s_ap[i].chan <= NCH) count[s_ap[i].chan]++;
    for (int ch = 1; ch <= NCH; ch++) {
        int x = 8 + (ch - 1) * 64, y = VIEW_BOT + 6;
        bool here = s_link.state == LINK_CONNECTED ? s_link.chan == ch : !s_paused && s_air.hop == ch;
        if (here) gfx_round(x - 1, y - 1, 62, 40, 8, C_DIM);
        gfx_round(x, y, 60, 38, 7, s_chan == ch ? C_ON : C_CARD);
        char t[8];
        snprintf(t, sizeof t, "%d", ch);
        gfx_text(x + 7, y + 5, &F_M, t, ch == s_best ? C_GREEN : C_TEXT);
        if (count[ch]) {
            snprintf(t, sizeof t, "%d", count[ch]);
            gfx_text_r(x + 53, y + 7, &F_S, t, C_CYAN);
        }
        float k = log10f(1 + s_air.fps[ch]) / 2.6f;
        gfx_bar(x + 6, y + 30, 48, 4, k, k > 0.7f ? C_AMBER : C_CYAN, C_LINE);
        hot(x, VIEW_BOT, 62, LCD_H - VIEW_BOT, ID_CHAN + ch);
    }
    button(846, VIEW_BOT + 7, 84, 36, s_paused ? "Resume" : "Pause", s_paused ? C_OK : C_BTN, ID_PAUSE);
    button(936, VIEW_BOT + 7, 80, 36, "Light", C_BTN, ID_LIGHT);
}

/* ---- list ---- */
static void draw_list(int width)
{
    bool wide = width > 900;
    gfx_fill(0, VIEW_TOP, width, VIEW_BOT - VIEW_TOP, BG_COL);
    const int xn = 16, xc = 268, xs = 340, xsec = 516, xg = 626, xcl = wide ? 746 : 626, xv = 826;
    int y = VIEW_TOP + 6;
    gfx_text(xn, y, &F_S, "NETWORK", C_DIM);
    gfx_text(xc, y, &F_S, "CH", C_DIM);
    gfx_text(xs, y, &F_S, "SIGNAL", C_DIM);
    gfx_text(xsec, y, &F_S, "SECURITY", C_DIM);
    if (wide) { gfx_text(xg, y, &F_S, "STANDARD", C_DIM); gfx_text(xv, y, &F_S, "MAKER", C_DIM); }
    gfx_text(xcl, y, &F_S, "CLIENTS", C_DIM);
    int max = s_norder > ROWS ? s_norder - ROWS : 0;
    if (s_scroll > max) s_scroll = max;
    if (s_scroll < 0) s_scroll = 0;
    for (int k = 0; k < ROWS && k + s_scroll < s_norder; k++) {
        int slot = s_order[k + s_scroll];
        const ap_t *a = &s_ap[slot];
        y = VIEW_TOP + 32 + k * ROW_H;
        bool sel = s_has_sel_ap && !memcmp(a->bssid, s_sel_mac, 6);
        gfx_round(6, y, width - 12, ROW_H - 4, 8, sel ? RGB565(34, 60, 112) : C_CARD);
        gfx_round(9, y + 8, 4, ROW_H - 20, 2, ap_color(a));
        char l[48];
        bool mine = s_link.state == LINK_CONNECTED && !memcmp(a->bssid, s_link.bssid, 6);
        gfx_text_fit(xn + 6, y + 9, 240, &F_M, ap_name(a), mine ? C_GREEN : a->ssid[0] ? C_TEXT : C_DIM);
        snprintf(l, sizeof l, "%d", a->chan);
        gfx_text(xc, y + 9, &F_M, l, C_CYAN);
        float q = (a->level + 95) / 60.0f;
        gfx_bar(xs, y + 16, 96, 9, q, a->level > -60 ? C_GREEN : a->level > -75 ? C_AMBER : C_RED, C_LINE);
        snprintf(l, sizeof l, "%d dBm", (int)lroundf(a->level));
        gfx_text(xs + 104, y + 10, &F_S, l, C_TEXT);
        gfx_text(xsec, y + 10, &F_S, SEC_NAME[a->sec], sec_color(a->sec));
        if (wide) {
            if (a->gen) snprintf(l, sizeof l, "Wi-Fi %d  %d", a->gen, a->width);
            else snprintf(l, sizeof l, "%d MHz", a->width);
            gfx_text(xg, y + 10, &F_S, l, C_TEXT);
            gfx_text_fit(xv, y + 10, 186, &F_S, oui_vendor(a->bssid), C_DIM);
        }
        if (a->stations >= 0) snprintf(l, sizeof l, "%d", a->stations);
        else if (a->heard) snprintf(l, sizeof l, "%d+", a->heard);
        else strlcpy(l, "-", sizeof l);
        gfx_text(xcl, y + 9, &F_M, l, C_TEXT);
        hot(6, y, width - 12, ROW_H - 4, ID_ROW + k);
    }
    y = VIEW_BOT - 30;
    char l[48];
    snprintf(l, sizeof l, "%d-%d of %d   (drag to scroll)", s_norder ? s_scroll + 1 : 0, s_scroll + ROWS < s_norder ? s_scroll + ROWS : s_norder, s_norder);
    gfx_text(16, y + 4, &F_S, l, C_DIM);
    button(width - 200, y - 2, 92, 30, "Up", C_BTN, ID_UP);
    button(width - 102, y - 2, 92, 30, "Down", C_BTN, ID_DOWN);
}

/* ---- detail panel ---- */
static void row(int *y, const char *label, const char *value, uint16_t c)
{
    int room = 1012 - 736 - 10 - gfx_text(736, *y, &F_S, label, C_DIM);
    int w = gfx_text_w(&F_S, value);
    if (w > room) gfx_text_fit(1012 - room, *y, room, &F_S, value, c);
    else gfx_text(1012 - w, *y, &F_S, value, c);
    *y += 22;
}

static void panel_base(const char *title, const char *sub, uint16_t accent)
{
    gfx_fill(LCD_W - PANEL_W, VIEW_TOP, PANEL_W, VIEW_BOT - VIEW_TOP, C_BAR);
    gfx_fill(LCD_W - PANEL_W, VIEW_TOP, 2, VIEW_BOT - VIEW_TOP, accent);
    gfx_text_fit(736, VIEW_TOP + 8, 232, &F_M, title, C_TEXT);
    gfx_text_fit(736, VIEW_TOP + 34, 232, &F_S, sub, C_DIM);
    button(974, VIEW_TOP + 8, 40, 40, "X", C_BTN, ID_CLOSE);
}

static void panel_ap(const ap_t *a)
{
    char l[64], t[32];
    panel_base(ap_name(a), oui_vendor(a->bssid)[0] ? oui_vendor(a->bssid) : a->model[0] ? a->model : "Unknown maker", ap_color(a));
    snprintf(l, sizeof l, "%d", a->rssi);
    int w = gfx_text(736, VIEW_TOP + 54, &F_XL, l, a->level > -60 ? C_GREEN : a->level > -75 ? C_AMBER : C_RED);
    gfx_text(742 + w, VIEW_TOP + 74, &F_S, "dBm", C_DIM);
    const char *q = a->level > -55 ? "excellent" : a->level > -65 ? "good" : a->level > -75 ? "fair" : "weak";
    gfx_text_r(1012, VIEW_TOP + 60, &F_M, q, C_TEXT);
    float dist = powf(10, (-42 - a->level) / 28.0f);                /* rough indoor estimate */
    snprintf(l, sizeof l, dist < 10 ? "about %.0f m away" : "roughly %.0f m away", dist < 1 ? 1 : dist);
    gfx_text_r(1012, VIEW_TOP + 86, &F_S, l, C_DIM);
    /* signal history, two seconds per step */
    int gx = 736, gy = VIEW_TOP + 110, gw = 276, gh = 46;
    gfx_round(gx, gy, gw, gh, 6, C_CARD);
    float v[AP_HIST];
    for (int i = 0; i < a->nhist; i++) {
        int s = a->hist[(a->ihist + AP_HIST - a->nhist + i) % AP_HIST];
        v[i] = s + 100 > 0 ? s + 100 : 0;
    }
    if (a->nhist > 1) gfx_graph(gx + 4, gy + 4, gw - 8, gh - 8, v, a->nhist, AP_HIST, 75, ap_color(a), -1);
    snprintf(l, sizeof l, "%d..%d", a->rssi_min, a->rssi_max);
    gfx_text(gx + 6, gy + 2, &F_S, l, C_DIM);

    int y = VIEW_TOP + 164;
    const uint8_t *m = a->bssid;
    snprintf(l, sizeof l, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    row(&y, "BSSID", l, C_TEXT);
    snprintf(l, sizeof l, "%d  (%d MHz)", a->chan, chan_mhz(a->chan));
    row(&y, "Channel", l, C_CYAN);
    snprintf(l, sizeof l, "%d MHz%s", a->width, a->width == 40 ? (a->above > 0 ? " (above)" : " (below)") : "");
    row(&y, "Width", l, C_TEXT);
    if (a->gen) snprintf(l, sizeof l, "Wi-Fi %d, up to %d Mbit/s", a->gen, a->max_rate);
    else strlcpy(l, a->beacon_seen ? "802.11 b/g" : "-", sizeof l);
    row(&y, "Standard", l, C_TEXT);
    row(&y, "Security", SEC_NAME[a->sec], sec_color(a->sec));
    if (a->beacon_seen) {
        snprintf(l, sizeof l, "%s%s%s%s", a->gcmp ? "GCMP " : "", a->ccmp ? "AES " : "", a->tkip ? "TKIP " : "", a->pmf_req ? "+PMF" : a->pmf_cap ? "(PMF)" : "");
        row(&y, "Cipher", l[0] ? l : "none", a->tkip ? C_AMBER : C_TEXT);
        row(&y, "WPS button/PIN", a->wps ? "offered" : "off", a->wps ? C_AMBER : C_TEXT);
        if (a->model[0]) row(&y, "Model", a->model, C_TEXT);
        if (a->stations >= 0) snprintf(l, sizeof l, "%d  (heard %d)", a->stations, a->heard);
        else snprintf(l, sizeof l, "%d heard", a->heard);
        row(&y, "Clients", l, C_TEXT);
        if (a->busy >= 0) { snprintf(l, sizeof l, "%d %%", a->busy); row(&y, "Channel busy", l, a->busy > 60 ? C_AMBER : C_TEXT); }
        if (a->country[0]) row(&y, "Country", a->country, C_TEXT);
        int up = (int)(a->uptime_us / 1000000);
        if (up > 86400) snprintf(l, sizeof l, "%d d %d h", up / 86400, up / 3600 % 24);
        else snprintf(l, sizeof l, "%d h %d min", up / 3600, up / 60 % 60);
        if (y < 470) row(&y, "Running for", l, C_TEXT);
    } else {
        row(&y, "Details", "no beacon read yet", C_DIM);
    }
    if (y < 478) row(&y, "Last seen", ago(t, sizeof t, a->last_seen), C_TEXT);

    bool mine = s_link.state == LINK_CONNECTED && !strcmp(s_link.ssid, a->ssid);
    if (mine) button(736, VIEW_BOT - 50, 276, 42, "Disconnect", C_DANGER, ID_DISCONNECT);
    else if (a->sec == SEC_EAP) gfx_text_c(874, VIEW_BOT - 40, &F_S, "Enterprise login is not supported", C_DIM);
    else if (a->ssid[0]) button(736, VIEW_BOT - 50, 276, 42, "Connect", C_OK, ID_CONNECT);
}

static void panel_dev(const host_t *d)
{
    char name[40], l[64], t[32];
    const char *vendor = oui_vendor(d->mac);
    panel_base(dev_name(d, name, sizeof name), KIND_NAME[d->kind], kind_color(d->kind));
    if (d->ip == s_lan.ip) strlcpy(l, "-", sizeof l);
    else if (d->rtt >= 0) snprintf(l, sizeof l, "%d", d->rtt);
    else strlcpy(l, "-", sizeof l);
    int w = gfx_text(736, VIEW_TOP + 56, &F_XL, l, d->rtt >= 0 ? C_GREEN : C_DIM);
    gfx_text(742 + w, VIEW_TOP + 76, &F_S, "ms ping", C_DIM);
    int gx = 736, gy = VIEW_TOP + 110, gw = 276, gh = 46;
    gfx_round(gx, gy, gw, gh, 6, C_CARD);
    float v[RTT_HIST], mx = 10;
    for (int i = 0; i < d->nhist; i++) {
        int s = d->hist[(d->ihist + RTT_HIST - d->nhist + i) % RTT_HIST];
        v[i] = s < 0 ? 0 : s;
        if (v[i] > mx) mx = v[i];
    }
    if (d->nhist > 1) gfx_graph(gx + 4, gy + 4, gw - 8, gh - 8, v, d->nhist, RTT_HIST, mx * 1.1f, kind_color(d->kind), -1);

    int y = VIEW_TOP + 164;
    const uint8_t *ip = (const uint8_t *)&d->ip, *m = d->mac;
    snprintf(l, sizeof l, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    row(&y, "IP address", l, C_TEXT);
    snprintf(l, sizeof l, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    row(&y, "MAC", l, C_TEXT);
    row(&y, "Maker", vendor[0] ? vendor : "unknown", C_TEXT);
    row(&y, "First seen", ago(t, sizeof t, d->first_seen), C_TEXT);
    row(&y, "Last seen", d->ip == s_lan.ip ? "-" : ago(t, sizeof t, d->last_seen), C_TEXT);
    y += 8;
    if (d->ip != s_lan.ip) {
        if (d->scan == 2) {
            gfx_text(736, y, &F_S, "Open services", C_DIM);
            y += 22;
            int n = 0;
            for (int i = 0; i < NPORTS && y < VIEW_BOT - 76; i++) {
                if (!(d->ports >> i & 1)) continue;
                snprintf(l, sizeof l, "%d  %s", PORTS[i].port, PORTS[i].name);
                gfx_text(748 + (n & 1) * 136, y, &F_S, l, C_TEXT);
                if (n++ & 1) y += 22;
            }
            if (!n) gfx_text(748, y, &F_S, "none of the common ones", C_TEXT);
        }
        button(736, VIEW_BOT - 50, 276, 42, d->scan == 1 ? "Checking..." : d->scan == 2 ? "Check again" : "Check services", C_ON, ID_PORTS);
    } else button(736, VIEW_BOT - 50, 276, 42, "Search again", C_ON, ID_RESCAN);
}

/* ---- keyboard ---- */
static const char *const KB[3][4][11] = {
    { { "1","2","3","4","5","6","7","8","9","0","ß" }, { "q","w","e","r","t","z","u","i","o","p","ü" },
      { "a","s","d","f","g","h","j","k","l","ö","ä" }, { "<","y","x","c","v","b","n","m",",",".","-" } },
    { { "!","\"","§","$","%","&","/","(",")","=","?" }, { "Q","W","E","R","T","Z","U","I","O","P","Ü" },
      { "A","S","D","F","G","H","J","K","L","Ö","Ä" }, { ">","Y","X","C","V","B","N","M",";",":","_" } },
    { { "@","€","{","[","]","}","\\","~","|","^","°" }, { "+","*","#","'","`","´","²","³","µ","<",">" },
      { "!","?",";",":","/","-","+","=",".",",","\"" }, { "$","%","&","(",")","[","]","_","@","#","*" } },
};

static void draw_keys(void)
{
    char t[80];
    snprintf(t, sizeof t, "Password for %.32s", s_kb_ssid);
    gfx_fill(0, 0, LCD_W, 66, C_BAR);
    gfx_text_fit(24, 17, 960, &F_L, t, C_TEXT);
    char shown[66];
    if (s_kb_show) strlcpy(shown, s_kb, sizeof shown);
    else {
        int n = 0;
        for (const char *p = s_kb; *p && n < 64; p++) if (((unsigned char)*p & 0xC0) != 0x80) shown[n++] = '*';
        shown[n] = 0;
    }
    gfx_round(12, 78, 690, 62, 8, 0);
    const char *vis = shown;
    while (gfx_text_w(&F_L, vis) > 660) { vis++; while (((unsigned char)*vis & 0xC0) == 0x80) vis++; }
    int w = gfx_text(24, 86, &F_L, vis, C_TEXT);
    gfx_fill(26 + w, 90, 3, 38, C_AMBER);
    button(712, 78, 90, 62, s_kb_show ? "Hide" : "Show", C_BTN, ID_SHOW);
    button(810, 78, 90, 62, "Back", C_BTN, ID_BACK);
    button(908, 78, 104, 62, "OK", C_OK, ID_OK);
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 11; c++)
            button(3 + c * 93, 152 + r * 72, 89, 66, KB[s_layer][r][c], C_CARD, ID_KEY + r * 11 + c);
    button(6, 440, 190, 66, s_layer == 1 ? "abc" : "Shift", s_layer == 1 ? C_ON : C_BTN, ID_SHIFT);
    button(202, 440, 190, 66, s_layer == 2 ? "abc" : "@ € # {", s_layer == 2 ? C_ON : C_BTN, ID_SYM);
    button(398, 440, 410, 66, "Leertaste", C_CARD, ID_SPACE);
    button(814, 440, 200, 66, "Löschen", C_BTN, ID_DEL);
}

/* ---- input ---- */
static void open_keys(const char *ssid)
{
    s_screen = S_KEYS;
    strlcpy(s_kb_ssid, ssid, sizeof s_kb_ssid);
    s_kb[0] = 0;
    s_kb_show = false;
    s_layer = 0;
}

static void type(const char *k) { if (strlen(s_kb) + strlen(k) <= 64) strcat(s_kb, k); }

static void set_view(int v)
{
    s_view = v;
    r3d_invalidate();
    nvs_handle_t h;
    if (nvs_open("wifiscope", NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "view", v); nvs_commit(h); nvs_close(h); }
}

static void join(const ap_t *a)
{
    char pass[65];
    if (a->sec == SEC_OPEN || a->sec == SEC_OWE) radio_connect(a->ssid, "");
    else if (s_link.state != LINK_FAILED && radio_saved_pass(a->ssid, pass)) radio_connect(a->ssid, pass);
    else open_keys(a->ssid);
}

static void press(int id)
{
    int slot;
    if (id >= ID_KEY) {
        int k = id - ID_KEY;
        type(KB[s_layer][k / 11][k % 11]);
        if (s_layer == 1) s_layer = 0;
    } else if (id >= ID_ROW) {
        int k = id - ID_ROW + s_scroll;
        if (k < s_norder) { memcpy(s_sel_mac, s_ap[s_order[k]].bssid, 6); s_has_sel_ap = true; r3d_invalidate(); }
    } else if (id > ID_CHAN && id <= ID_CHAN + NCH) {
        s_chan = s_chan == id - ID_CHAN ? 0 : id - ID_CHAN;
        s_scroll = 0;
        s_norder = 0;
        sort_order();
    } else if (id >= ID_TAB && id < ID_TAB + V_COUNT) set_view(id - ID_TAB);
    else switch (id) {
    case ID_PAUSE: s_paused = !s_paused; radio_pause(s_paused); break;
    case ID_LIGHT: s_bright = s_bright > 70 ? 45 : s_bright > 30 ? 15 : 90; board_backlight(s_bright); break;
    case ID_CLOSE: if (s_view == V_DEVICES) s_sel_ip = 0; else s_has_sel_ap = false; break;
    case ID_CONNECT: if ((slot = sel_ap_slot()) >= 0) join(&s_ap[slot]); break;
    case ID_DISCONNECT: radio_disconnect(); break;
    case ID_PORTS: if ((slot = sel_dev_slot()) >= 0) lan_check_ports(slot); break;
    case ID_RESCAN: lan_rescan(); break;
    case ID_UP: s_scroll -= ROWS - 1; break;
    case ID_DOWN: s_scroll += ROWS - 1; break;
    case ID_BACK: s_screen = S_MAIN; memset(s_kb, 0, sizeof s_kb); r3d_invalidate(); break;
    case ID_OK:
        radio_connect(s_kb_ssid, s_kb);
        s_screen = S_MAIN;
        r3d_invalidate();
        memset(s_kb, 0, sizeof s_kb);
        break;
    case ID_SHOW: s_kb_show = !s_kb_show; break;
    case ID_SHIFT: s_layer = s_layer == 1 ? 0 : 1; break;
    case ID_SYM: s_layer = s_layer == 2 ? 0 : 2; break;
    case ID_SPACE: type(" "); break;
    case ID_DEL: {
        size_t n = strlen(s_kb);
        while (n && ((unsigned char)s_kb[n - 1] & 0xC0) == 0x80) n--;
        if (n) s_kb[n - 1] = 0;
        break;
    }
    }
    s_ver++;
}

static void tap(int x, int y)
{
    for (int i = s_nhot - 1; i >= 0; i--) {
        hot_t *h = &s_hot[i];
        if (x >= h->x && x < h->x + h->w && y >= h->y && y < h->y + h->h) { press(h->id); return; }
    }
    int width = panel_open() ? LCD_W - PANEL_W : LCD_W;
    if (s_screen != S_MAIN || s_view == V_LIST || y < VIEW_TOP || y >= VIEW_BOT || x >= width) return;
    int slot = scene_pick(x, y);
    if (s_view == V_DEVICES) s_sel_ip = slot >= 0 ? s_dev[slot].ip : 0;
    else {
        s_has_sel_ap = slot >= 0;
        if (slot >= 0) memcpy(s_sel_mac, s_ap[slot].bssid, 6);
    }
    s_ver++;
}

static void drag(int dx, int dy)
{
    static int acc;
    if (s_view == V_LIST) {
        acc += dy;
        while (acc > ROW_H) { acc -= ROW_H; s_scroll--; s_ver++; }
        while (acc < -ROW_H) { acc += ROW_H; s_scroll++; s_ver++; }
    } else scene_drag(dx, dy);
}

static void touch_poll(void)
{
    static bool was, dragging, pinch;
    static int sx, sy, lx, ly, mx, my;
    static float spread;
    int x, y, x2, y2;
    int fingers = board_touch(&x, &y, &x2, &y2);
    if (fingers == 2 && s_screen == S_MAIN && s_view != V_LIST) {     /* pinch: zoom and move */
        float d = hypotf(x - x2, y - y2);
        int cx = (x + x2) / 2, cy = (y + y2) / 2;
        if (pinch && d > 30 && spread > 30) scene_zoom(d / spread, cx - mx, cy - my);
        pinch = true;
        spread = d; mx = cx; my = cy;
        return;
    }
    if (pinch) {
        if (!fingers) pinch = was = false;
        return;
    }
    bool down = fingers > 0;
    if (down && !was) { sx = lx = x; sy = ly = y; dragging = false; }
    else if (down) {
        if (abs(x - sx) > 14 || abs(y - sy) > 14) dragging = true;
        if (dragging && s_screen == S_MAIN && sy >= VIEW_TOP && sy < VIEW_BOT) drag(x - lx, y - ly);
        lx = x; ly = y;
    } else if (was && !dragging) tap(sx, sy);
    was = down;
}

/* ---- debug console on USB serial ---- */
static void serial_write(const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n) {
        int w = usb_serial_jtag_write_bytes(b, n > 1024 ? 1024 : n, pdMS_TO_TICKS(500));
        if (w <= 0) return;
        b += w; n -= w;
    }
}

static void dump_screen(void)
{
    const uint16_t *fb = board_front();
    static uint16_t out[1024];
    int no = 0;
    serial_write("\nSHOT\n", 6);
    for (int i = 0; i < LCD_W * LCD_H;) {
        uint16_t c = fb[i];
        int n = 1;
        while (i + n < LCD_W * LCD_H && n < 65535 && fb[i + n] == c) n++;
        out[no++] = n; out[no++] = c;
        if (no == 1024) { serial_write(out, sizeof out); no = 0; }
        i += n;
    }
    out[no++] = 0;
    serial_write(out, no * 2);
}

static volatile float s_fps, s_draw_ms;

static void console_line(char *l)
{
    cmd_t c = { 0 };
    int a, b;
    if (!strcmp(l, "shot")) s_shot = true;
    else if (sscanf(l, "tap %d %d", &a, &b) == 2) { c = (cmd_t){ a, b, CMD_TAP }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "drag %d %d", &a, &b) == 2) { c = (cmd_t){ a, b, CMD_DRAG }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "view %d", &a) == 1) { c = (cmd_t){ a, 0, CMD_VIEW }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "chan %d", &a) == 1) { c = (cmd_t){ a, 0, CMD_CHAN }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "zoom %d", &a) == 1) { c = (cmd_t){ a, 0, CMD_ZOOM }; xQueueSend(s_cmds, &c, 0); }
    else if (!strcmp(l, "aps")) {
        for (int k = 0; k < s_norder; k++) {
            const ap_t *p = &s_ap[s_order[k]];
            const uint8_t *m = p->bssid;
            printf("%2d %02x:%02x:%02x:%02x:%02x:%02x %-24s ch %3d w %3d %4d dBm %-7s gen %d sta %d heard %d busy %d %s\n", k, m[0], m[1], m[2],
                   m[3], m[4], m[5], ap_name(p), p->chan, p->width, p->rssi, SEC_NAME[p->sec], p->gen, p->stations, p->heard, p->busy,
                   oui_vendor(m));
        }
    } else if (!strcmp(l, "devs")) {
        for (int i = 0; i < MAXDEV; i++) {
            const host_t *d = &s_dev[i];
            if (!d->used) continue;
            const uint8_t *ip = (const uint8_t *)&d->ip;
            char name[40];
            printf("%2d %u.%u.%u.%u %-28s %-14s rtt %d %s ports %lx\n", i, ip[0], ip[1], ip[2], ip[3], dev_name(d, name, sizeof name),
                   KIND_NAME[d->kind], d->rtt, oui_vendor(d->mac), (unsigned long)d->ports);
        }
    } else if (!strcmp(l, "stats")) {
        printf("view %d | fps %.1f draw %.1f ms | link %d '%s' | lan up %d sweeps %lu | aps %d | ch",
               s_view, s_fps, s_draw_ms, s_link.state, s_link.ssid, s_lan.up, (unsigned long)s_lan.sweeps, s_norder);
        for (int i = 1; i <= NCH; i++) printf(" %.0f", s_air.fps[i]);
        printf(" | sweeps %lu | heap %u/%u | underruns %lu\n", (unsigned long)s_air.sweeps,
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
               (unsigned long)board_underruns());
    } else if (!strncmp(l, "join ", 5)) {                               /* only networks with a saved password */
        char pass[65];
        if (radio_saved_pass(l + 5, pass)) radio_connect(l + 5, pass);
        else printf("no saved password for that network\n");
    } else if (!strcmp(l, "leave")) radio_disconnect();
}

static void console_task(void *arg)
{
    static char line[128];
    int n = 0;
    for (;;) {
        char c;
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) continue;
        if (c == '\n' || c == '\r') {
            line[n] = 0;
            if (n) console_line(line);
            n = 0;
        } else if (n < (int)sizeof line - 1) line[n++] = c;
    }
}

/* ---- main loop ---- */
static void ui_task(void *arg)
{
    int64_t last = esp_timer_get_time(), t_data = 0, t_fps = last;
    int frames = 0, work = 0, width = LCD_W;
    bool was_link = false;
    for (;;) {
        int64_t now = esp_timer_get_time();
        float dt = (now - last) / 1e6f;
        last = now;
        if (dt > 0.1f) dt = 0.1f;

        touch_poll();
        board_poll_button();
        board_check_sync();
        cmd_t c;
        while (xQueueReceive(s_cmds, &c, 0) == pdTRUE) {
            if (c.kind == CMD_TAP) tap(c.a, c.b);
            else if (c.kind == CMD_DRAG) drag(c.a, c.b);
            else if (c.kind == CMD_ZOOM) scene_zoom(c.a / 100.0f, 0, 0);
            else if (c.kind == CMD_VIEW && c.a >= 0 && c.a < V_COUNT) { s_screen = S_MAIN; set_view(c.a); s_ver++; }
            else if (c.kind == CMD_CHAN && c.a >= 1 && c.a <= NCH) press(ID_CHAN + c.a);
        }
        if (now - t_data >= 400000) {
            t_data = now;
            refresh();
            if (s_link.state == LINK_CONNECTED && !was_link) { set_view(V_DEVICES); s_has_sel_ap = false; }  /* joined: show who is there */
            was_link = s_link.state == LINK_CONNECTED;
            s_ver++;
        }

        if (s_screen == S_MAIN && s_view != V_LIST) {
            int want = panel_open() ? LCD_W - PANEL_W : LCD_W;
            if (want != width) { width = want; r3d_invalidate(); s_ver++; }
        }
        uint16_t *fb = board_back();
        int fbi = board_back_index();
        int64_t w0 = esp_timer_get_time();
        if (s_screen == S_MAIN && s_view != V_LIST) {
            scene_in_t in = { .ap = s_ap, .air = &s_air, .link = &s_link, .dev = s_dev, .lan = &s_lan, .order = s_order, .norder = s_norder,
                              .chan = s_chan, .sel_ap = sel_ap_slot(), .sel_dev = sel_dev_slot(), .best = s_best };
            scene_frame(s_view == V_SPECTRUM ? SC_SPECTRUM : s_view == V_ORBIT ? SC_ORBIT : SC_DEVICES, fb, fbi, dt, width, &in);
        }
        if (s_drawn[fbi] != s_ver) {
            /* hot areas are rebuilt with whatever gets drawn; all three buffers then show the same version */
            s_drawn[fbi] = s_ver;
            s_nhot = 0;
            gfx_target(fb);
            if (s_screen == S_MAIN) {
                draw_top();
                draw_bottom();
                if (s_view == V_LIST) draw_list(panel_open() ? LCD_W - PANEL_W : LCD_W);
                if (panel_open()) {
                    if (s_view == V_DEVICES) panel_dev(&s_dev[sel_dev_slot()]);
                    else panel_ap(&s_ap[sel_ap_slot()]);
                }
            } else {
                gfx_fill(0, 0, LCD_W, LCD_H, BG_COL);
                draw_keys();
                r3d_invalidate();
            }
        }
        work += esp_timer_get_time() - w0;
        board_flip();
        if (s_shot) { s_shot = false; dump_screen(); }
        frames++;
        if (s_screen != S_MAIN || s_view == V_LIST) vTaskDelay(pdMS_TO_TICKS(10));
        now = esp_timer_get_time();
        if (now - t_fps >= 2000000) {
            s_fps = frames * 1e6f / (now - t_fps);
            s_draw_ms = frames ? work / 1000.0f / frames : 0;
            t_fps = now;
            frames = 0;
            work = 0;
        }
        vTaskDelay(1);
    }
}

void ui_start(void)
{
    s_ap = heap_caps_calloc(MAXAP, sizeof *s_ap, MALLOC_CAP_SPIRAM);
    s_dev = heap_caps_calloc(MAXDEV, sizeof *s_dev, MALLOC_CAP_SPIRAM);
    s_cmds = xQueueCreate(8, sizeof(cmd_t));
    scene_init();
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("wifiscope", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "view", &v); nvs_close(h); }
    s_view = v < V_COUNT ? v : 0;
    board_backlight(s_bright);

    usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    uc.tx_buffer_size = 4096;
    if (usb_serial_jtag_driver_install(&uc) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        xTaskCreate(console_task, "console", 4096, NULL, 2, NULL);
    }
    xTaskCreatePinnedToCore(ui_task, "ui", 10240, NULL, 6, NULL, 1);
    printf("internal RAM free %u (largest block %u)\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

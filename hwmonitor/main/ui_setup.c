/* Setup page: connection status, brightness, and the Wi-Fi manager with a German (QWERTZ) on-screen keyboard. */
#include <stdio.h>
#include <string.h>
#include "ui.h"

typedef enum { S_MAIN, S_SCAN, S_PASS, S_SSID } sub_t;
static sub_t s_sub;
static char s_sel[33], s_pw[64];
static bool s_show;
static int s_layer;                                     /* 0 lower, 1 upper, 2 symbols */

enum { ID_SCAN = ID_SETUP_BASE, ID_RESCAN, ID_HIDDEN, ID_BACK, ID_OK, ID_SHOW, ID_SHIFT, ID_SYM, ID_SPACE, ID_DEL,
       ID_CONNECT = ID_SETUP_BASE + 100, ID_FORGET = ID_SETUP_BASE + 120, ID_AP = ID_SETUP_BASE + 140,
       ID_KEY = ID_SETUP_BASE + 200 };

static const char *const KB[3][4][11] = {
    { { "1","2","3","4","5","6","7","8","9","0","ß" }, { "q","w","e","r","t","z","u","i","o","p","ü" },
      { "a","s","d","f","g","h","j","k","l","ö","ä" }, { "<","y","x","c","v","b","n","m",",",".","-" } },
    { { "!","\"","§","$","%","&","/","(",")","=","?" }, { "Q","W","E","R","T","Z","U","I","O","P","Ü" },
      { "A","S","D","F","G","H","J","K","L","Ö","Ä" }, { ">","Y","X","C","V","B","N","M",";",":","_" } },
    { { "@","€","{","[","]","}","\\","~","|","^","°" }, { "+","*","#","'","`","´","²","³","µ","<",">" },
      { "!","?",";",":","/","-","+","=",".",",","\"" }, { "$","%","&","(",")","[","]","_","@","#","*" } },
};
#define KX0 3
#define KY0 152
#define KPX 93
#define KPY 72
#define KW  89
#define KH  66

bool setup_fullscreen(void) { return s_sub != S_MAIN; }

void setup_leave(void)
{
    s_sub = S_MAIN;
    net_hold(false);
}

static void draw_main(const net_status_t *st, int brightness)
{
    char l[96];
    ui_card(8, 60, 420, 532, "Connections", C_CPU);
    int y = 104;
    gfx_text(24, y, &F_S, "Ethernet", C_DIM);
    gfx_text(24, y + 22, &F_M, !st->eth_link ? "No cable" : st->eth_ip[0] ? st->eth_ip : "Waiting for address...",
             st->eth_ip[0] ? C_GREEN : C_AMBER);
    y += 70;
    gfx_text(24, y, &F_S, "Wi-Fi", C_DIM);
    if (st->wl == WL_CONNECTED && st->wl_ip[0]) {
        gfx_text_fit(24, y + 22, 390, &F_M, st->ssid, C_GREEN);
        snprintf(l, sizeof l, "%s   ·   %d dBm", st->wl_ip, st->rssi);
        gfx_text(24, y + 52, &F_S, l, C_TEXT);
    } else if (st->wl == WL_CONNECTING) {
        gfx_text(24, y + 22, &F_M, "Connecting...", C_AMBER);
        gfx_text_fit(24, y + 52, 390, &F_S, st->ssid, C_TEXT);
    } else {
        gfx_text(24, y + 22, &F_M, "Not connected", C_AMBER);
    }
    y += 100;
    gfx_text(24, y, &F_S, "PC app", C_DIM);
    if (st->peer[0]) { snprintf(l, sizeof l, "Connected from %s", st->peer); gfx_text(24, y + 22, &F_M, l, C_GREEN); }
    else gfx_text(24, y + 22, &F_M, "Waiting...", C_AMBER);
    snprintf(l, sizeof l, "TCP %d, discovery UDP %d", TCP_PORT, DISC_PORT);
    gfx_text(24, y + 52, &F_S, l, C_DIM);

    y = 450;
    gfx_text(24, y, &F_S, "Screen brightness", C_DIM);
    ui_button(24, y + 30, 90, 70, "-", C_BTN, 900);
    snprintf(l, sizeof l, "%d %%", brightness);
    gfx_text_c(218, y + 50, &F_L, l, C_TEXT);
    ui_button(322, y + 30, 90, 70, "+", C_BTN, 901);

    ui_card(436, 60, 580, 532, "Saved Wi-Fi networks", C_GPU);
    static char ssids[NET_SAVED][33];
    int n = net_saved(ssids);
    for (int i = 0; i < n; i++) {
        int ry = 100 + i * 60;
        bool active = st->wl == WL_CONNECTED && !strcmp(st->ssid, ssids[i]);
        gfx_round(448, ry, 556, 54, 8, C_CARD2);
        gfx_text_fit(462, ry + (active ? 4 : 13), 260, &F_M, ssids[i], C_TEXT);
        if (active) gfx_text(462, ry + 30, &F_S, "connected", C_GREEN);
        ui_button(742, ry + 6, 128, 42, "Connect", active ? C_TRACK : C_BTN_ON, ID_CONNECT + i);
        ui_button(878, ry + 6, 118, 42, "Forget", C_DANGER, ID_FORGET + i);
    }
    if (!n) gfx_text(460, 110, &F_M, "None yet. Tap \"Scan for networks\".", C_DIM);
    if (st->msg[0]) gfx_text_fit(456, 484, 540, &F_S, st->msg, st->msg_bad ? C_RED : C_GREEN);
    ui_button(448, 514, 556, 66, "Scan for networks", C_BTN_ON, ID_SCAN);
}

static void title_bar(const char *t)
{
    gfx_fill(0, 0, LCD_W, 66, C_BAR);
    gfx_text_fit(24, 17, 800, &F_L, t, C_TEXT);
}

static void draw_scan(const net_status_t *st)
{
    title_bar("Choose a Wi-Fi network");
    net_ap_t ap[NET_SCAN];
    int n = net_scan_results(ap, NET_SCAN);
    for (int i = 0; i < n; i++) {
        int y = 76 + i * 56;
        gfx_round(12, y, 1000, 50, 8, C_CARD2);
        gfx_text_fit(28, y + 10, 620, &F_M, ap[i].ssid, C_TEXT);
        if (ap[i].saved) gfx_text(680, y + 13, &F_S, "saved", C_GREEN);
        char r[32];
        snprintf(r, sizeof r, "%d dBm   %s", ap[i].rssi, ap[i].open ? "open" : "secured");
        gfx_text_r(996, y + 13, &F_S, r, C_DIM);
        ui_hot(12, y, 1000, 50, ID_AP + i);
    }
    if (!n) gfx_text(40, 130, &F_M, st->scanning ? "Scanning..." : "No networks found. Tap Rescan.", C_AMBER);
    ui_button(12, 532, 320, 60, "Rescan", C_BTN, ID_RESCAN);
    ui_button(344, 532, 340, 60, "Hidden network", C_BTN, ID_HIDDEN);
    ui_button(696, 532, 316, 60, "Back", C_BTN, ID_BACK);
}

static void draw_kbd(void)
{
    char t[64];
    if (s_sub == S_SSID) snprintf(t, sizeof t, "Hidden network name");
    else snprintf(t, sizeof t, "Password for %.32s", s_sel);
    title_bar(t);

    const char *src = s_sub == S_SSID ? s_sel : s_pw;
    char shown[66];
    if (s_sub == S_SSID || s_show) strlcpy(shown, src, sizeof shown);
    else {
        int n = 0;
        for (const char *p = src; *p && n < 64; p++) if (((unsigned char)*p & 0xC0) != 0x80) shown[n++] = '*';
        shown[n] = 0;
    }
    gfx_round(12, 78, 690, 62, 8, 0);
    const char *vis = shown;
    while (gfx_text_w(&F_L, vis) > 660) { vis++; while (((unsigned char)*vis & 0xC0) == 0x80) vis++; }
    int w = gfx_text(24, 86, &F_L, vis, C_TEXT);
    gfx_fill(26 + w, 90, 3, 38, C_AMBER);
    if (s_sub == S_PASS) ui_button(712, 78, 90, 62, s_show ? "Hide" : "Show", C_BTN, ID_SHOW);
    ui_button(810, 78, 90, 62, "Back", C_BTN, ID_BACK);
    ui_button(908, 78, 104, 62, s_sub == S_SSID ? "Next" : "OK", C_OK, ID_OK);

    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 11; c++)
            ui_button(KX0 + c * KPX, KY0 + r * KPY, KW, KH, KB[s_layer][r][c], C_CARD2, ID_KEY + r * 11 + c);
    int y5 = KY0 + 4 * KPY;
    ui_button(6, y5, 190, KH, s_layer == 1 ? "abc" : "Shift", s_layer == 1 ? C_BTN_ON : C_BTN, ID_SHIFT);
    ui_button(202, y5, 190, KH, s_layer == 2 ? "abc" : "@ € # {", s_layer == 2 ? C_BTN_ON : C_BTN, ID_SYM);
    ui_button(398, y5, 410, KH, "Leertaste", C_CARD2, ID_SPACE);
    ui_button(814, y5, 200, KH, "← Löschen", C_BTN, ID_DEL);
}

void setup_draw(const net_status_t *st, int brightness)
{
    if (s_sub == S_SCAN) draw_scan(st);
    else if (s_sub == S_PASS || s_sub == S_SSID) draw_kbd();
    else draw_main(st, brightness);
}

static void start_scan(void)
{
    s_sub = S_SCAN;
    net_hold(true);
    net_scan();
}

static void open_password(void)
{
    s_sub = S_PASS;
    s_pw[0] = 0;
    s_show = false;
    s_layer = 0;
}

static void type(const char *k)
{
    char *t = s_sub == S_SSID ? s_sel : s_pw;
    size_t max = s_sub == S_SSID ? sizeof s_sel - 1 : sizeof s_pw - 1;
    if (strlen(t) + strlen(k) <= max) strcat(t, k);
}

void setup_tap(int id)
{
    if (id >= ID_KEY) {
        int k = id - ID_KEY;
        type(KB[s_layer][k / 11][k % 11]);
        if (s_layer == 1) s_layer = 0;                  /* one-shot shift */
    } else if (id >= ID_AP) {
        net_ap_t ap[NET_SCAN];
        int i = id - ID_AP;
        if (i >= net_scan_results(ap, NET_SCAN)) return;
        strlcpy(s_sel, ap[i].ssid, sizeof s_sel);
        if (ap[i].open) { net_connect(s_sel, ""); setup_leave(); }
        else open_password();
    } else if (id >= ID_FORGET) {
        net_forget(id - ID_FORGET);
    } else if (id >= ID_CONNECT) {
        net_connect_saved(id - ID_CONNECT);
    } else switch (id) {
    case ID_SCAN: case ID_RESCAN: start_scan(); break;
    case ID_HIDDEN: s_sel[0] = 0; s_layer = 0; s_sub = S_SSID; break;
    case ID_BACK:
        if (s_sub == S_PASS || s_sub == S_SSID) s_sub = S_SCAN;
        else setup_leave();
        break;
    case ID_OK:
        if (s_sub == S_SSID) { if (s_sel[0]) open_password(); }
        else { net_connect(s_sel, s_pw); setup_leave(); }   /* the Setup page shows progress and the result */
        break;
    case ID_SHOW: s_show = !s_show; break;
    case ID_SHIFT: s_layer = s_layer == 1 ? 0 : 1; break;
    case ID_SYM: s_layer = s_layer == 2 ? 0 : 2; break;
    case ID_SPACE: type(" "); break;
    case ID_DEL: {
        char *t = s_sub == S_SSID ? s_sel : s_pw;
        size_t n = strlen(t);
        while (n && ((unsigned char)t[n - 1] & 0xC0) == 0x80) n--;      /* whole UTF-8 character */
        if (n) t[n - 1] = 0;
        break;
    }
    }
}

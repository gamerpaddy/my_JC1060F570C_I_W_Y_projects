/* Setup page: connections, brightness, router password and the Wi-Fi manager with a German (QWERTZ) keyboard. */
#include <stdio.h>
#include <string.h>
#include "ui.h"
#include "fritz.h"
#include "prefs.h"

typedef enum { S_MAIN, S_SCAN, S_PASS, S_SSID, S_ROUTER, S_RENAME, S_HIDDEN } sub_t;
static sub_t s_sub;
static char s_sel[33], s_pw[64];
static bool s_show;
static int s_layer;                                     /* 0 lower, 1 upper, 2 symbols */
static uint8_t s_mac[6];                                /* device being renamed */
static char s_name[28], s_old[28];
static bool s_to_map;
static int s_page;

enum { ID_SCAN = ID_SETUP_BASE, ID_RESCAN, ID_HIDDEN, ID_BACK, ID_OK, ID_SHOW, ID_SHIFT, ID_SYM, ID_SPACE, ID_DEL, ID_RPASS, ID_RFORGET, ID_CAPON, ID_HIDLIST, ID_UNALL, ID_MORE,
       ID_CONNECT = ID_SETUP_BASE + 100, ID_FORGET = ID_SETUP_BASE + 120, ID_AP = ID_SETUP_BASE + 140,
       ID_KEY = ID_SETUP_BASE + 200,
       ID_UNHIDE = ID_SETUP_BASE + 300 };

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
    gfx_fill(0, 0, LCD_W, 52, C_BAR);
    gfx_text(16, 9, &F_L, "Setup", C_TEXT);
    ui_button(824, 5, 192, 42, "Back to map", C_BTN_ON, ID_CLOSE);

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
    if (st->msg[0]) gfx_text_fit(24, y + 86, 390, &F_S, st->msg, st->msg_bad ? C_RED : C_GREEN);

    const pref_t *hid[PREF_MAX];
    snprintf(l, sizeof l, "Hidden devices (%d)", prefs_hidden(hid, PREF_MAX));
    ui_button(24, 344, 388, 56, l, C_BTN, ID_HIDLIST);

    y = 450;
    gfx_text(24, y, &F_S, "Screen brightness", C_DIM);
    ui_button(24, y + 30, 90, 70, "-", C_BTN, ID_BL_DOWN);
    snprintf(l, sizeof l, "%d %%", brightness);
    gfx_text_c(218, y + 50, &F_L, l, C_TEXT);
    ui_button(322, y + 30, 90, 70, "+", C_BTN, ID_BL_UP);

    ui_card(436, 60, 580, 362, "Saved Wi-Fi networks", C_GPU);
    static char ssids[NET_SAVED][33];
    int n = net_saved(ssids);
    for (int i = 0; i < n && i < NET_SAVED; i++) {
        int ry = 98 + i * 44;
        bool active = st->wl == WL_CONNECTED && !strcmp(st->ssid, ssids[i]);
        gfx_round(448, ry, 556, 40, 8, C_CARD2);
        gfx_text_fit(462, ry + 7, 270, &F_M, ssids[i], active ? C_GREEN : C_TEXT);
        ui_button(742, ry + 3, 128, 34, "Connect", active ? C_TRACK : C_BTN_ON, ID_CONNECT + i);
        ui_button(878, ry + 3, 118, 34, "Forget", C_DANGER, ID_FORGET + i);
    }
    if (!n) gfx_text(460, 106, &F_M, "None saved (not needed with a cable).", C_DIM);
    ui_button(448, 366, 556, 48, "Scan for networks", C_BTN, ID_SCAN);

    ui_card(436, 430, 580, 162, "FRITZ!Box capture (all traffic)", C_DISK);
    fz_status_t fz;
    fritz_status(&fz);
    gfx_text_fit(456, 466, 372, &F_S, fz.msg, fz.state == FZ_LIVE ? C_GREEN : fz.state >= FZ_BADPASS ? C_RED : C_AMBER);
    gfx_text(456, 486, &F_S, "Capture makes your internet much slower.", C_AMBER);
    gfx_text(456, 506, &F_S, "Password is stored here, unencrypted.", C_DIM);
    if (fz.has_pass) ui_button(846, 464, 158, 54, fz.on ? "Turn off" : "Turn on", fz.on ? C_DANGER : C_OK, ID_CAPON);
    ui_button(448, 528, 390, 54, fz.has_pass ? "Change router password" : "Enter router password", C_OK, ID_RPASS);
    if (fz.has_pass) ui_button(846, 528, 158, 54, "Forget", C_DANGER, ID_RFORGET);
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

static void draw_hidden(void)
{
    title_bar("Hidden devices");
    const pref_t *hid[PREF_MAX];
    int n = prefs_hidden(hid, PREF_MAX);
    if (s_page * 12 >= n) s_page = 0;
    for (int i = s_page * 12; i < n && i < s_page * 12 + 12; i++) {
        int k = i - s_page * 12, x = 12 + (k % 2) * 506, y = 78 + (k / 2) * 74;
        char l[48];
        gfx_round(x, y, 494, 66, 8, C_CARD2);
        gfx_text_fit(x + 14, y + 8, 320, &F_M, hid[i]->name, C_TEXT);
        const uint8_t *m = hid[i]->mac;
        snprintf(l, sizeof l, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
        gfx_text(x + 14, y + 38, &F_S, l, C_DIM);
        ui_button(x + 350, y + 8, 134, 50, "Unhide", C_OK, ID_UNHIDE + i);
    }
    if (!n) gfx_text(40, 130, &F_M, "Nothing is hidden. Tap a device on the map, then Hide.", C_DIM);
    if (n) ui_button(12, 532, 320, 60, "Unhide all", C_OK, ID_UNALL);
    if (n > 12) ui_button(344, 532, 340, 60, "More", C_BTN, ID_MORE);
    ui_button(696, 532, 316, 60, "Back", C_BTN, ID_BACK);
}

static void draw_kbd(void)
{
    char t[64];
    if (s_sub == S_SSID) snprintf(t, sizeof t, "Hidden network name");
    else if (s_sub == S_ROUTER) snprintf(t, sizeof t, "FRITZ!Box password (web interface)");
    else if (s_sub == S_RENAME) snprintf(t, sizeof t, "Device name (empty = automatic)");
    else snprintf(t, sizeof t, "Password for %.32s", s_sel);
    title_bar(t);

    const char *src = s_sub == S_SSID ? s_sel : s_sub == S_RENAME ? s_name : s_pw;
    char shown[66];
    if (s_sub == S_SSID || s_sub == S_RENAME || s_show) strlcpy(shown, src, sizeof shown);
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
    if (s_sub != S_SSID && s_sub != S_RENAME) ui_button(712, 78, 90, 62, s_show ? "Hide" : "Show", C_BTN, ID_SHOW);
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
    else if (s_sub == S_HIDDEN) draw_hidden();
    else if (s_sub == S_PASS || s_sub == S_SSID || s_sub == S_ROUTER || s_sub == S_RENAME) draw_kbd();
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
    char *t = s_sub == S_SSID ? s_sel : s_sub == S_RENAME ? s_name : s_pw;
    size_t max = s_sub == S_SSID ? sizeof s_sel - 1 : s_sub == S_RENAME ? sizeof s_name - 1 : sizeof s_pw - 1;
    if (strlen(t) + strlen(k) <= max) strcat(t, k);
}

void setup_rename(const uint8_t mac[6], const char *name)
{
    memcpy(s_mac, mac, 6);
    strlcpy(s_name, name, sizeof s_name);
    strlcpy(s_old, s_name, sizeof s_old);
    s_sub = S_RENAME;
    s_layer = 0;
}

bool setup_wants_map(void)
{
    bool w = s_to_map;
    s_to_map = false;
    return w;
}

void setup_tap(int id)
{
    if (id >= ID_UNHIDE) {
        const pref_t *hid[PREF_MAX];
        int i = id - ID_UNHIDE;
        if (i < prefs_hidden(hid, PREF_MAX)) prefs_unhide(hid[i]->mac);
    } else if (id >= ID_KEY) {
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
    case ID_RPASS: open_password(); s_sub = S_ROUTER; break;
    case ID_RFORGET: fritz_set_password(""); break;
    case ID_CAPON: { fz_status_t fz; fritz_status(&fz); fritz_enable(!fz.on); break; }
    case ID_HIDLIST: s_sub = S_HIDDEN; s_page = 0; break;
    case ID_UNALL: prefs_unhide_all(); break;
    case ID_MORE: s_page++; break;
    case ID_HIDDEN: s_sel[0] = 0; s_layer = 0; s_sub = S_SSID; break;
    case ID_BACK:
        if (s_sub == S_RENAME) { s_to_map = true; setup_leave(); }
        else if (s_sub == S_PASS || s_sub == S_SSID) s_sub = S_SCAN;
        else setup_leave();
        break;
    case ID_OK:
        if (s_sub == S_RENAME) {
            if (strcmp(s_name, s_old)) prefs_rename(s_mac, s_name);
            s_to_map = true; setup_leave();
        } else if (s_sub == S_SSID) { if (s_sel[0]) open_password(); }
        else if (s_sub == S_ROUTER) { if (s_pw[0]) fritz_set_password(s_pw); memset(s_pw, 0, sizeof s_pw); setup_leave(); }
        else { net_connect(s_sel, s_pw); setup_leave(); }   /* the Setup page shows progress and the result */
        break;
    case ID_SHOW: s_show = !s_show; break;
    case ID_SHIFT: s_layer = s_layer == 1 ? 0 : 1; break;
    case ID_SYM: s_layer = s_layer == 2 ? 0 : 2; break;
    case ID_SPACE: type(" "); break;
    case ID_DEL: {
        char *t = s_sub == S_SSID ? s_sel : s_sub == S_RENAME ? s_name : s_pw;
        size_t n = strlen(t);
        while (n && ((unsigned char)t[n - 1] & 0xC0) == 0x80) n--;      /* whole UTF-8 character */
        if (n) t[n - 1] = 0;
        break;
    }
    }
}

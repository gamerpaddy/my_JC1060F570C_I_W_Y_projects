#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "gfx.h"
#include "net.h"
#include "wifiui.h"

typedef enum { W_OFF, W_STATUS, W_SCAN, W_PASS, W_SSID } wmode_t;
static wmode_t mode;
static net_ap_t ap[8];
static int nap;
static char sel[33], pw[65], msg[80];
static bool msg_bad, show;
static int layer;                     /* 0 lower, 1 upper, 2 symbols */
static int drawn_ver = -1;

#define C_KEY  RGB565(50, 60, 80)
#define C_KEY2 RGB565(80, 90, 120)
#define C_OKB  RGB565(20, 120, 40)

/* German QWERTZ, 11 keys per row (UTF-8) */
static const char *const KB[3][4][11] = {
    { { "1","2","3","4","5","6","7","8","9","0","ß" }, { "q","w","e","r","t","z","u","i","o","p","ü" },
      { "a","s","d","f","g","h","j","k","l","ö","ä" }, { "<","y","x","c","v","b","n","m",",",".","-" } },
    { { "!","\"","#","$","%","&","/","(",")","=","?" }, { "Q","W","E","R","T","Z","U","I","O","P","Ü" },
      { "A","S","D","F","G","H","J","K","L","Ö","Ä" }, { ">","Y","X","C","V","B","N","M",";",":","_" } },
    { { "@","#","$","%","&","*","(",")","_","+","=" }, { "~","|","\\","{","}","[","]","<",">","^","'" },
      { "!","?",";",":","/","-","+","=",".",",","\"" }, { "`","@","*","#","%","&","(",")","[","]","/" } },
};
#define KX0 6
#define KY0 150
#define KPX 93
#define KPY 72
#define KW 89
#define KH 66

static bool hit(int px, int py, int x, int y, int w, int h) { return px >= x && px < x + w && py >= y && py < y + h; }

static void btn(int x, int y, int w, int h, const char *t, uint16_t bg, uint16_t fg, int sc)
{
    gfx_fill(x, y, w, h, bg);
    gfx_text_c(x, y, w, h, t, fg, -1, sc);
}

static void begin(const char *title)
{
    gfx_fill(0, 0, LCD_W, LCD_H, C_BG);
    gfx_fill(0, 0, LCD_W, 70, C_BTN_ON);
    gfx_text(24, 26, title, C_WHITE, -1, 2);
}
static void end(void) { gfx_flush(0, LCD_H); drawn_ver = net_version(); }

static void draw_status(void)
{
    begin("Wi-Fi & web interface");
    char l[120]; int y = 100;
    const char *ip = net_ip();
    if (ip[0]) snprintf(l, sizeof l, "Connected to %.30s", net_saved_ssid());
    else if (net_saved_ssid()[0]) snprintf(l, sizeof l, "Connecting to %.30s ...", net_saved_ssid());
    else snprintf(l, sizeof l, "No network saved");
    gfx_text(40, y, l, ip[0] ? C_GREEN : C_ACCENT, -1, 2); y += 56;
    if (ip[0]) {
        gfx_text(40, y, "Open in a browser on the same network:", C_DIM, -1, 2); y += 46;
        snprintf(l, sizeof l, "http://%s/", ip);
        gfx_text(40, y, l, C_WHITE, -1, 3); y += 70;
        gfx_text(40, y, "Live false-colour view, SD card files, save button.", C_DIM, -1, 2); y += 40;
    }
    if (msg[0]) gfx_text(40, 440, msg, msg_bad ? C_RED : C_GREEN, -1, 2);
    btn(12, 520, 300, 66, "Scan networks", C_BTN, C_WHITE, 2);
    if (net_saved_ssid()[0]) btn(322, 520, 300, 66, "Forget saved", RGB565(120, 40, 40), C_WHITE, 2);
    btn(792, 520, 220, 66, "Close", C_BTN, C_WHITE, 2);
    end();
}

static void draw_scan(void)
{
    begin("Choose a Wi-Fi network");
    if (msg[0]) gfx_text(560, 26, msg, msg_bad ? C_RED : C_GREEN, -1, 1);
    for (int i = 0; i < nap; i++) {
        int y = 84 + i * 56;
        gfx_fill(12, y, 1000, 52, C_KEY);
        gfx_text(28, y + 17, ap[i].ssid, C_WHITE, -1, 2);
        char r[32]; snprintf(r, sizeof r, "%d dBm %s", ap[i].rssi, ap[i].open ? "open" : "secured");
        gfx_text(1000 - gfx_text_w(r, 2), y + 17, r, C_DIM, -1, 2);
    }
    if (!nap) gfx_text(40, 120, "No networks found. Tap Rescan.", C_ACCENT, -1, 2);
    btn(12, 540, 230, 50, "Rescan", C_BTN, C_WHITE, 2);
    btn(252, 540, 250, 50, "Hidden net", C_BTN, C_WHITE, 2);
    btn(792, 540, 220, 50, "Back", C_BTN, C_WHITE, 2);
    end();
}

static void do_scan(void)
{
    begin("Scanning for networks ..."); end();
    nap = net_scan(ap, 8);
    mode = W_SCAN;
    draw_scan();
}

static char *target(int *maxlen)
{
    if (mode == W_SSID) { *maxlen = 32; return sel; }
    *maxlen = 63; return pw;
}

static void draw_kbd(void)
{
    int maxlen; char *tgt = target(&maxlen);
    char t[80];
    if (mode == W_SSID) snprintf(t, sizeof t, "Hidden network name");
    else snprintf(t, sizeof t, "Password for %.30s", sel);
    begin(t);
    gfx_fill(12, 80, 680, 60, C_BLACK);
    char shown[66]; int len = 0;
    bool plain = mode == W_SSID || show;
    if (plain) strlcpy(shown, tgt, sizeof shown);
    else { for (const char *p = tgt; *p; p++) if (((unsigned char)*p & 0xC0) != 0x80) shown[len++] = '*'; shown[len] = 0; }
    const char *vis = shown;
    int cps = gfx_text_w(shown, 1) / 9;
    while (cps > 36) { vis++; while (((unsigned char)*vis & 0xC0) == 0x80) vis++; cps--; }
    gfx_text(22, 97, vis, C_WHITE, -1, 2);
    gfx_fill(22 + gfx_text_w(vis, 2), 92, 3, 38, C_ACCENT);
    if (mode == W_PASS) btn(702, 80, 90, 60, show ? "Hide" : "Show", C_KEY2, C_WHITE, 2);
    btn(802, 80, 90, 60, "Back", C_KEY2, C_WHITE, 2);
    btn(902, 80, 110, 60, mode == W_SSID ? "Next" : "OK", C_OKB, C_WHITE, 2);
    for (int r = 0; r < 4; r++) for (int c = 0; c < 11; c++)
        btn(KX0 + c * KPX, KY0 + r * KPY, KW, KH, KB[layer][r][c], C_KEY, C_WHITE, 2);
    int y5 = KY0 + 4 * KPY;
    btn(6, y5, 190, KH, layer == 1 ? "abc" : "Shift", layer == 1 ? C_BTN_ON : C_KEY2, C_WHITE, 2);
    btn(202, y5, 190, KH, layer == 2 ? "abc" : "#+=", layer == 2 ? C_BTN_ON : C_KEY2, C_WHITE, 2);
    btn(398, y5, 410, KH, "space", C_KEY, C_DIM, 2);
    btn(814, y5, 200, KH, "<- del", C_KEY2, C_WHITE, 2);
    if (msg[0]) gfx_text(22, 560, msg, msg_bad ? C_RED : C_GREEN, -1, 2);
    end();
}

static void do_connect(void)
{
    begin("Connecting ...");
    gfx_text(40, 120, sel, C_WHITE, -1, 3);
    gfx_text(40, 200, "This can take up to 15 seconds", C_DIM, -1, 2);
    end();
    if (net_connect(sel, pw)) {
        snprintf(msg, sizeof msg, "Saved. Connected as %s", net_ip());
        msg_bad = false; mode = W_STATUS; draw_status();
    } else {
        snprintf(msg, sizeof msg, "Could not connect - wrong password?");
        msg_bad = true; mode = W_PASS; draw_kbd();
    }
}

static void tap_kbd(int x, int y)
{
    int maxlen; char *tgt = target(&maxlen); int len = strlen(tgt);
    if (hit(x, y, 802, 80, 90, 60)) { msg[0] = 0; mode = W_SCAN; draw_scan(); return; }
    if (hit(x, y, 902, 80, 110, 60)) {
        msg[0] = 0;
        if (mode == W_SSID) { if (sel[0]) { mode = W_PASS; pw[0] = 0; show = false; layer = 0; draw_kbd(); } }
        else do_connect();
        return;
    }
    if (mode == W_PASS && hit(x, y, 702, 80, 90, 60)) { show = !show; draw_kbd(); return; }
    int y5 = KY0 + 4 * KPY;
    if (hit(x, y, 6, y5, 190, KH)) { layer = layer == 1 ? 0 : 1; draw_kbd(); return; }
    if (hit(x, y, 202, y5, 190, KH)) { layer = layer == 2 ? 0 : 2; draw_kbd(); return; }
    if (hit(x, y, 398, y5, 410, KH)) { if (len < maxlen) { tgt[len] = ' '; tgt[len + 1] = 0; } draw_kbd(); return; }
    if (hit(x, y, 814, y5, 200, KH)) {
        while (len > 0 && ((unsigned char)tgt[len - 1] & 0xC0) == 0x80) len--;      /* whole UTF-8 character */
        if (len) tgt[len - 1] = 0;
        draw_kbd(); return;
    }
    for (int r = 0; r < 4; r++) for (int c = 0; c < 11; c++)
        if (hit(x, y, KX0 + c * KPX, KY0 + r * KPY, KW, KH)) {
            const char *k = KB[layer][r][c];
            if (len + (int)strlen(k) <= maxlen) strcat(tgt, k);
            if (layer == 1) layer = 0;                       /* one-shot shift */
            msg[0] = 0;
            draw_kbd();
            return;
        }
}

void wifiui_open(void) { msg[0] = 0; mode = W_STATUS; draw_status(); }
bool wifiui_active(void) { return mode != W_OFF; }

void wifiui_poll(void)
{
    if (mode == W_STATUS && drawn_ver != net_version()) draw_status();
}

void wifiui_tap(int x, int y)
{
    switch (mode) {
    case W_STATUS:
        if (hit(x, y, 12, 520, 300, 66)) { msg[0] = 0; do_scan(); }
        else if (net_saved_ssid()[0] && hit(x, y, 322, 520, 300, 66)) {
            net_forget(); snprintf(msg, sizeof msg, "Saved Wi-Fi removed"); msg_bad = false; draw_status();
        } else if (hit(x, y, 792, 520, 220, 66)) {
            mode = W_OFF; msg[0] = 0;
            if (!net_ip()[0]) net_resume();
        }
        break;
    case W_SCAN:
        for (int i = 0; i < nap; i++) if (hit(x, y, 12, 84 + i * 56, 1000, 52)) {
            strlcpy(sel, ap[i].ssid, sizeof sel); pw[0] = 0; show = false; layer = 0; msg[0] = 0;
            if (ap[i].open) do_connect();
            else { mode = W_PASS; draw_kbd(); }
            return;
        }
        if (hit(x, y, 12, 540, 230, 50)) { msg[0] = 0; do_scan(); }
        else if (hit(x, y, 252, 540, 250, 50)) { sel[0] = 0; pw[0] = 0; layer = 0; msg[0] = 0; mode = W_SSID; draw_kbd(); }
        else if (hit(x, y, 792, 540, 220, 50)) { msg[0] = 0; mode = W_STATUS; if (!net_ip()[0]) net_resume(); draw_status(); }
        break;
    case W_PASS:
    case W_SSID:
        tap_kbd(x, y);
        break;
    default: break;
    }
}

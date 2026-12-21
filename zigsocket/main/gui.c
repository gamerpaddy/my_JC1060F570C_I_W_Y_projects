/*
 * Touch GUI (1024x600). Tabs: SOCKETS (Zigbee plugs), WIFI (scan/connect, German on-screen keyboard), CAMS (discovery + live view).
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "gui.h"
#include "board.h"
#include "zb.h"
#include "nw.h"
#include "det.h"
#include "font9x18.h"
#include "aa_font.h"

#define C_BG      RGB565(14, 17, 24)
#define C_CARD    RGB565(28, 34, 46)
#define C_CARD_ON RGB565(24, 52, 44)
#define C_TEXT    RGB565(235, 240, 245)
#define C_DIM     RGB565(130, 142, 160)
#define C_GREEN   RGB565(60, 200, 120)
#define C_RED     RGB565(220, 70, 70)
#define C_AMBER   RGB565(240, 170, 40)
#define C_BLUE    RGB565(70, 140, 235)
#define C_GREY    RGB565(70, 78, 94)
#define C_KEY     RGB565(46, 54, 72)
#define C_WATT    RGB565(255, 215, 90)
#define C_DARKTXT RGB565(20, 20, 20)

static uint16_t *fb;
static int g_stride = LCD_W, g_ww = LCD_W, g_hh = LCD_H;   /* geometry of 'fb' (changed while drawing an icon off-screen) */
static int dirty_y0 = LCD_H, dirty_y1 = 0;

static void mark(int y0, int y1) { if (y0 < dirty_y0) dirty_y0 = y0; if (y1 > dirty_y1) dirty_y1 = y1; }
static void flush(void)
{
    if (dirty_y1 > dirty_y0) board_lcd_flush(dirty_y0, dirty_y1);
    dirty_y0 = LCD_H; dirty_y1 = 0;
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > g_ww) w = g_ww - x;
    if (y + h > g_hh) h = g_hh - y;
    if (w <= 0 || h <= 0) return;
    for (int j = 0; j < h; j++) {
        uint16_t *p = fb + (size_t)(y + j) * g_stride + x;
        for (int i = 0; i < w; i++) p[i] = c;
    }
    mark(y, y + h);
}

/* ------------------------------------------------------------------ text (UTF-8, German characters) */
static int utf8_next(const char **pp)
{
    const unsigned char *p = (const unsigned char *)*pp;
    int c = *p++;
    if (c >= 0xC0 && c < 0xE0 && p[0]) { c = ((c & 0x1F) << 6) | (p[0] & 0x3F); p++; }
    else if (c >= 0xE0 && c < 0xF0 && p[0] && p[1]) { c = ((c & 0x0F) << 12) | ((p[0] & 0x3F) << 6) | (p[1] & 0x3F); p += 2; }
    else if (c >= 0x80) c = '?';
    *pp = (const char *)p;
    return c;
}

static const uint16_t G_SZ[FONT_H] = { 0,0,0, 0x078,0x0CC,0x0CC,0x0CC,0x0D8,0x0DC,0x0C6,0x0C6,0x0C6,0x0DC,0x0D8, 0,0,0,0 };
static const uint16_t G_DEG[FONT_H] = { 0x038,0x044,0x044,0x038,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };

/* returns glyph rows for a code point; extra = which accent dots to draw (0 none, 1 two dots on top) */
static const uint16_t *glyph(int c, int *dots)
{
    *dots = 0;
    switch (c) {
    case 0xE4: *dots = 1; c = 'a'; break;
    case 0xF6: *dots = 1; c = 'o'; break;
    case 0xFC: *dots = 1; c = 'u'; break;
    case 0xC4: *dots = 1; c = 'A'; break;
    case 0xD6: *dots = 1; c = 'O'; break;
    case 0xDC: *dots = 1; c = 'U'; break;
    case 0xDF: return G_SZ;
    case 0xB0: return G_DEG;
    case 0xA7: c = 'S'; break;           /* section sign, approximated */
    case 0x20AC: c = 'E'; break;         /* euro, approximated */
    case 0xB5: c = 'u'; break;           /* micro */
    case 0xB4: c = '\''; break;
    }
    if (c < 32 || c > 126) c = '?';
    return &font9x18[(c - 32) * FONT_H];
}

/* sc 1 = bitmap 9x18; sc 2/3/4 = anti-aliased 30 / 48 / 84 px (smooth, proportional-safe) */
static const aa_font_t *aa_for(int sc) { return sc <= 2 ? &AA_M : sc == 3 ? &AA_L : &AA_XL; }

static const aa_glyph_t *aa_find(const aa_font_t *f, int cp)
{
    if (f != &AA_XL && cp >= 32 && cp <= 126) return &f->g[cp - 32];
    for (int i = 0; i < f->n; i++) if (f->g[i].cp == cp) return &f->g[i];
    return NULL;
}

static int text_h(int sc) { return sc <= 1 ? FONT_H : aa_for(sc)->line_h; }

static int text_w(const char *t, int sc)
{
    int n = 0;
    if (sc <= 1) { while (*t) { utf8_next(&t); n++; } return n * FONT_W; }
    const aa_font_t *f = aa_for(sc);
    while (*t) { const aa_glyph_t *g = aa_find(f, utf8_next(&t)); n += g ? g->adv : f->line_h / 2; }
    return n;
}

static inline uint16_t blend565(uint16_t d, uint16_t f, int a)
{
    int dr = d >> 11, dg = (d >> 5) & 63, db = d & 31;
    int fr = f >> 11, fg = (f >> 5) & 63, fb_ = f & 31;
    dr += ((fr - dr) * a) / 255; dg += ((fg - dg) * a) / 255; db += ((fb_ - db) * a) / 255;
    return (uint16_t)((dr << 11) | (dg << 5) | db);
}

static void draw_text(int x, int y, const char *t, uint16_t fg, int bg, int sc)
{
    if (sc > 1) {
        const aa_font_t *f = aa_for(sc);
        if (bg >= 0) fill_rect(x, y, text_w(t, sc), f->line_h, (uint16_t)bg);
        while (*t) {
            const aa_glyph_t *g = aa_find(f, utf8_next(&t));
            if (!g) { x += f->line_h / 2; continue; }
            const uint8_t *src = f->d + g->off;
            for (int r = 0; r < g->h; r++) {
                int py = y + g->yoff + r;
                if (py < 0 || py >= LCD_H) { src += g->w; continue; }
                uint16_t *row = fb + (size_t)py * LCD_W;
                for (int i = 0; i < g->w; i++) {
                    int a = src[i];
                    if (!a) continue;
                    int px = x + g->xoff + i;
                    if (px < 0 || px >= LCD_W) continue;
                    row[px] = a > 250 ? fg : blend565(row[px], fg, a);
                }
                src += g->w;
            }
            x += g->adv;
        }
        mark(y, y + f->line_h);
        return;
    }
    while (*t) {
        int dots;
        const uint16_t *g = glyph(utf8_next(&t), &dots);
        for (int r = 0; r < FONT_H; r++) {
            uint16_t bits = g[r];
            if (dots && (r == 0 || r == 1)) bits |= 0x048;
            const int py = y + r;
            if (py < 0 || py >= LCD_H) continue;
            uint16_t *row = fb + (size_t)py * LCD_W;
            for (int b = 0; b < FONT_W; b++) {
                const int on = (bits >> (FONT_W - 1 - b)) & 1;
                if (!on && bg < 0) continue;
                const int px = x + b;
                if (px >= 0 && px < LCD_W) row[px] = on ? fg : (uint16_t)bg;
            }
        }
        x += FONT_W;
    }
    mark(y, y + FONT_H);
}

static void text_center(int x, int y, int w, int h, const char *t, uint16_t fg, int bg, int sc)
{
    draw_text(x + (w - text_w(t, sc)) / 2, y + (h - text_h(sc)) / 2, t, fg, bg, sc);
}

static void button(int x, int y, int w, int h, const char *label, uint16_t col, uint16_t fg, int sc)
{
    fill_rect(x, y, w, h, col);
    text_center(x, y, w, h, label, fg, -1, sc);
}

static bool inside(int px, int py, int x, int y, int w, int h) { return px >= x && px < x + w && py >= y && py < y + h; }

/* ------------------------------------------------------------------ pages / header */
typedef enum { PG_SOCKETS = 0, PG_WIFI, PG_CAMS, PG_DET, PG_VIEW } page_t;
static page_t s_page = PG_SOCKETS;
#define BODY_Y 84
#define TAB_X0 280
#define TAB_W 104
#define TAB_H 36

static void draw_header(const zb_status_t *zs, const nw_info_t *wi)
{
    fill_rect(0, 0, LCD_W, BODY_Y - 4, C_BG);
    draw_text(14, 10, "SMART HUB", C_TEXT, -1, 2);
    static const char *const TABS[4] = { "SOCKETS", "WIFI", "CAMS", "AI" };
    for (int i = 0; i < 4; i++)
        button(TAB_X0 + i * (TAB_W + 6), 8, TAB_W, TAB_H, TABS[i], (int)s_page == i ? C_BLUE : C_GREY, C_TEXT, 1);
    char b[100];
    uint16_t col = C_AMBER;
    switch (zs->net) {
    case ZB_NET_UP:
        snprintf(b, sizeof b, "ZIGBEE CH %d PAN %04X  %d/%d", zs->channel, zs->pan, zs->dev_count, ZB_MAX_DEV);
        col = C_GREEN; break;
    case ZB_NET_FORMING: snprintf(b, sizeof b, "ZIGBEE: FORMING..."); break;
    case ZB_NET_ERROR:   snprintf(b, sizeof b, "ZIGBEE: RADIO ERROR"); col = C_RED; break;
    default:             snprintf(b, sizeof b, "ZIGBEE: STARTING..."); break;
    }
    draw_text(14, 50, b, col, -1, 1);
    switch (wi->state) {
    case NW_CONNECTED:  snprintf(b, sizeof b, "WIFI %s  %s  %ddBm", wi->ssid, wi->ip, wi->rssi); col = C_GREEN; break;
    case NW_CONNECTING: snprintf(b, sizeof b, "WIFI: connecting to %s...", wi->ssid); col = C_AMBER; break;
    case NW_FAILED:     snprintf(b, sizeof b, "WIFI: connection failed"); col = C_RED; break;
    default:            snprintf(b, sizeof b, "WIFI: not connected"); col = C_DIM; break;
    }
    draw_text(330, 50, b, col, -1, 1);
}

/* ------------------------------------------------------------------ SOCKETS page */
#define CARD_GAP 14
#define CARD_X0 8
#define CARD_Y0 (BODY_Y + 8)
#define CARD_AREA_H (LCD_H - CARD_Y0 - 6)
#define PAIR_X 790
#define PAIR_Y 8
#define PAIR_W 226
#define PAIR_H 36
#define RST_X  676
#define RST_W  100

/* only paired sockets get a card; the cards grow when there are few of them */
static int vis_slot[ZB_MAX_DEV], vis_n;

static void card_rect(int vi, int *x, int *y, int *w, int *h)
{
    int n = vis_n < 1 ? 1 : vis_n;
    int cols = n == 1 ? 1 : n <= 4 ? 2 : n <= 6 ? 3 : 4;
    int rows = (n + cols - 1) / cols;
    int aw = LCD_W - 2 * CARD_X0;
    int cw = (aw - (cols - 1) * CARD_GAP) / cols;
    if (cols == 1 && cw > 560) cw = 560;
    int ch = (CARD_AREA_H - (rows - 1) * CARD_GAP) / rows;
    if (ch > 420) ch = 420;
    int total_w = cols * cw + (cols - 1) * CARD_GAP;
    int total_h = rows * ch + (rows - 1) * CARD_GAP;
    int x0 = CARD_X0 + (aw - total_w) / 2;
    int y0 = CARD_Y0 + (CARD_AREA_H - total_h) / 2;
    *w = cw; *h = ch;
    *x = x0 + (vi % cols) * (cw + CARD_GAP);
    *y = y0 + (vi / cols) * (ch + CARD_GAP);
}

static void draw_pair_buttons(const zb_status_t *st, int rst_arm)
{
    char b[48];
    if (st->pair_left_s > 0) {
        snprintf(b, sizeof b, "PAIRING %ds - STOP", st->pair_left_s);
        button(PAIR_X, PAIR_Y, PAIR_W, PAIR_H, b, C_AMBER, C_DARKTXT, 1);
        draw_text(330, 28, "Hold the socket's button until its LED blinks. Several can join.", C_AMBER, -1, 1);
    } else {
        button(PAIR_X, PAIR_Y, PAIR_W, PAIR_H, "+ PAIR SOCKETS", st->net == ZB_NET_UP ? C_BLUE : C_GREY, C_TEXT, 1);
    }
    button(RST_X, PAIR_Y, RST_W, PAIR_H, rst_arm ? "SURE?" : "RESET", rst_arm ? C_RED : C_GREY, C_TEXT, 1);
}

static int card_tier(int w, int h) { return (h >= 390 && w >= 400) ? 1 : 0; }
static int card_btn_h(int w, int h) { return card_tier(w, h) ? 64 : 40; }

static void draw_card(int vi, const zb_dev_t *d, int del_arm)
{
    int x, y, w, h;
    card_rect(vi, &x, &y, &w, &h);
    bool ready = d->state == ZB_DEV_READY;
    int t = card_tier(w, h);
    int s_name = t ? 2 : 1, s_sm = t ? 2 : 1, s_big = t ? 4 : 3, s_va = t ? 3 : 2, s_pf = t ? 2 : 1;
    int btn_h = card_btn_h(w, h);
    fill_rect(x, y, w, h, (ready && d->on && d->online) ? C_CARD_ON : C_CARD);
    char b[48];
    int yy = y + 10;
    draw_text(x + 14, yy, d->name, C_TEXT, -1, s_name);
    int bw = t ? 56 : 34, bh = t ? 44 : 28;
    button(x + w - bw - 8, y + 8, bw, bh, del_arm ? "DEL" : "X", del_arm ? C_RED : C_GREY, C_TEXT, t ? 2 : 1);
    yy += text_h(s_name) + 6;
    uint16_t sc = !ready ? C_AMBER : d->online ? C_GREEN : C_RED;
    int dot = text_h(s_sm) / 2;
    fill_rect(x + 16, yy + (text_h(s_sm) - dot) / 2, dot, dot, sc);
    draw_text(x + 16 + dot + 8, yy, !ready ? "SETTING UP" : d->online ? "ONLINE" : "OFFLINE", sc, -1, s_sm);
    if (!ready) { text_center(x, y, w, h, "interviewing...", C_DIM, -1, s_sm); return; }
    yy += text_h(s_sm) + 8;

    if (d->have_pwr && d->online) snprintf(b, sizeof b, "%.1f", d->watts); else snprintf(b, sizeof b, "--");
    draw_text(x + 14, yy, b, C_WATT, -1, s_big);
    int wl = t ? 3 : 2;
    draw_text(x + 14 + text_w(b, s_big) + 8, yy + text_h(s_big) - text_h(wl) - 4, "W", C_DIM, -1, wl);
    yy += text_h(s_big) + 2;
    if (d->have_pwr && d->online) snprintf(b, sizeof b, "%.1f VA", d->va); else snprintf(b, sizeof b, "-- VA");
    draw_text(x + 14, yy, b, C_TEXT, -1, s_va);
    yy += text_h(s_va) + 4;
    char v[16], pf[16];
    if (d->volts > 1.0f && d->online) snprintf(v, sizeof v, "%.0f V", d->volts); else snprintf(v, sizeof v, "-- V");
    if (d->va > 1.0f && d->online) snprintf(pf, sizeof pf, "PF %.2f", d->watts / d->va); else snprintf(pf, sizeof pf, "PF --");
    snprintf(b, sizeof b, "%s   %s", v, pf);
    draw_text(x + 14, yy, b, C_DIM, -1, s_pf);

    bool on = d->have_on ? d->on : false;
    button(x + 10, y + h - btn_h - 10, w - 20, btn_h, on ? "ON" : "OFF", !d->online ? C_GREY : on ? C_GREEN : RGB565(90, 98, 116),
           on ? RGB565(10, 30, 20) : C_TEXT, t ? 3 : 2);
}

static int s_rst_arm, s_del_arm = -1;
static int64_t s_rst_arm_t, s_del_arm_t;

static void sockets_touch(int px, int py, const zb_status_t *st)
{
    if (inside(px, py, PAIR_X, PAIR_Y, PAIR_W, PAIR_H)) { if (st->net == ZB_NET_UP) zb_pair(st->pair_left_s == 0); return; }
    if (inside(px, py, RST_X, PAIR_Y, RST_W, PAIR_H)) {
        if (s_rst_arm) { s_rst_arm = 0; zb_factory_reset(); }
        else { s_rst_arm = 1; s_rst_arm_t = esp_timer_get_time(); }
        return;
    }
    for (int vi = 0; vi < vis_n; vi++) {
        int i = vis_slot[vi];
        zb_dev_t d;
        if (!zb_get_dev(i, &d)) continue;
        int x, y, w, h;
        card_rect(vi, &x, &y, &w, &h);
        int tt = card_tier(w, h);
        int bw = (tt ? 56 : 34) + 16, bh = (tt ? 44 : 28) + 16;
        if (inside(px, py, x + w - bw, y, bw, bh)) {
            if (s_del_arm == i) { s_del_arm = -1; zb_remove(i); }
            else { s_del_arm = i; s_del_arm_t = esp_timer_get_time(); }
            return;
        }
        int btn_h = card_btn_h(w, h);
        if (d.state == ZB_DEV_READY && d.online && inside(px, py, x + 10, y + h - btn_h - 10, w - 20, btn_h)) {
            zb_set_on(i, d.have_on ? !d.on : 1);
            return;
        }
    }
}

/* ------------------------------------------------------------------ keyboard (German QWERTZ) */
typedef struct { const char *k[3]; } key_t;   /* normal, shift, altgr */
static const key_t R0[13] = {
    {{"^","\xC2\xB0",""}}, {{"1","!",""}}, {{"2","\"",""}}, {{"3","\xC2\xA7",""}}, {{"4","$",""}}, {{"5","%",""}}, {{"6","&",""}},
    {{"7","/","{"}}, {{"8","(","["}}, {{"9",")","]"}}, {{"0","=","}"}}, {{"\xC3\x9F","?","\\"}}, {{"\xC2\xB4","`",""}},
};
static const key_t R1[12] = {
    {{"q","Q","@"}}, {{"w","W",""}}, {{"e","E","\xE2\x82\xAC"}}, {{"r","R",""}}, {{"t","T",""}}, {{"z","Z",""}}, {{"u","U",""}},
    {{"i","I",""}}, {{"o","O",""}}, {{"p","P",""}}, {{"\xC3\xBC","\xC3\x9C",""}}, {{"+","*","~"}},
};
static const key_t R2[12] = {
    {{"a","A",""}}, {{"s","S",""}}, {{"d","D",""}}, {{"f","F",""}}, {{"g","G",""}}, {{"h","H",""}}, {{"j","J",""}},
    {{"k","K",""}}, {{"l","L",""}}, {{"\xC3\xB6","\xC3\x96",""}}, {{"\xC3\xA4","\xC3\x84",""}}, {{"#","'",""}},
};
static const key_t R3[10] = {
    {{"<",">","|"}}, {{"y","Y",""}}, {{"x","X",""}}, {{"c","C",""}}, {{"v","V",""}}, {{"b","B",""}}, {{"n","N",""}},
    {{"m","M","\xC2\xB5"}}, {{",",";",""}}, {{".",":",""}},
};

#define KP 66          /* key pitch */
#define KH 60
#define KY0 236
#define KROW 68

typedef enum { KB_NONE = 0, KB_WIFI_PASS, KB_CAM_USER, KB_CAM_PASS } kb_purpose_t;
static struct {
    kb_purpose_t purpose;
    char title[64];
    char buf[72];
    int len;
    bool secret, show, shift, altgr;
    char ctx_ssid[33];
    int ctx_slot;
    char tmp_user[24];
    int max;
} KB;

static void kb_open(kb_purpose_t p, const char *title, const char *init, bool secret, int max)
{
    KB.purpose = p; KB.secret = secret; KB.show = !secret; KB.shift = KB.altgr = false; KB.max = max;
    strlcpy(KB.title, title, sizeof KB.title);
    strlcpy(KB.buf, init ? init : "", sizeof KB.buf);
    KB.len = (int)strlen(KB.buf);
}

typedef struct { int x, y, w, h; const char *lab; int kind; const char *ins; } kbhit_t;  /* kind 0 insert,1 bksp,2 shift,3 altgr,4 show,5 cancel,6 ok,7 space */
static kbhit_t s_hits[80];
static int s_nhits;

static void kb_key(int x, int y, int w, const char *lab, int kind, const char *ins, bool active)
{
    uint16_t col = active ? C_BLUE : (kind == 6 ? C_GREEN : kind == 5 ? C_RED : C_KEY);
    button(x, y, w - 4, KH, lab, col, kind == 6 ? C_DARKTXT : C_TEXT, 2);
    if (s_nhits < 80) s_hits[s_nhits++] = (kbhit_t){ x, y, w - 4, KH, lab, kind, ins };
}

static void kb_draw(void)
{
    fill_rect(0, 0, LCD_W, LCD_H, C_BG);
    s_nhits = 0;
    draw_text(40, 40, KB.title, C_TEXT, -1, 2);
    fill_rect(40, 100, 944, 64, C_KEY);
    char disp[80];
    if (KB.secret && !KB.show) { int n = KB.len < 60 ? KB.len : 60; memset(disp, '*', n); disp[n] = 0; }
    else strlcpy(disp, KB.buf, sizeof disp);
    /* show the tail if it does not fit */
    const char *t = disp;
    while (text_w(t, 2) > 920) utf8_next(&t);
    draw_text(52, 112, t, C_TEXT, -1, 2);
    int ly = KB.altgr ? 2 : KB.shift ? 1 : 0;
    char hint[40];
    snprintf(hint, sizeof hint, "%d/%d", KB.len, KB.max);
    draw_text(40, 176, hint, C_DIM, -1, 1);

    int x0 = 20;
    for (int i = 0; i < 13; i++) { const char *s = R0[i].k[ly]; if (s[0]) kb_key(x0 + i * KP, KY0, KP, s, 0, s, false); }
    kb_key(x0 + 13 * KP, KY0, KP * 2 - 4 + 4, "DEL", 1, NULL, false);
    for (int i = 0; i < 12; i++) { const char *s = R1[i].k[ly]; if (s[0]) kb_key(x0 + 33 + i * KP, KY0 + KROW, KP, s, 0, s, false); }
    for (int i = 0; i < 12; i++) { const char *s = R2[i].k[ly]; if (s[0]) kb_key(x0 + 50 + i * KP, KY0 + 2 * KROW, KP, s, 0, s, false); }
    kb_key(x0, KY0 + 3 * KROW, KP * 2 - 4 + 4, "SHIFT", 2, NULL, KB.shift);
    for (int i = 0; i < 10; i++) { const char *s = R3[i].k[ly]; if (s[0]) kb_key(x0 + 2 * KP + i * KP, KY0 + 3 * KROW, KP, s, 0, s, false); }
    kb_key(x0, KY0 + 4 * KROW, KP * 2, "ALT GR", 3, NULL, KB.altgr);
    kb_key(x0 + 2 * KP, KY0 + 4 * KROW, KP * 5, "SPACE", 7, " ", false);
    kb_key(x0 + 7 * KP, KY0 + 4 * KROW, KP * 2, KB.secret ? (KB.show ? "HIDE" : "SHOW") : "", 4, NULL, false);
    kb_key(x0 + 9 * KP, KY0 + 4 * KROW, KP * 3, "CANCEL", 5, NULL, false);
    kb_key(x0 + 12 * KP, KY0 + 4 * KROW, KP * 3, "OK", 6, NULL, false);
}

static void kb_finish(bool ok);

static bool kb_touch(int px, int py)
{
    for (int i = 0; i < s_nhits; i++) {
        kbhit_t *h = &s_hits[i];
        if (!inside(px, py, h->x, h->y, h->w, h->h)) continue;
        switch (h->kind) {
        case 0: case 7: {
            int n = (int)strlen(h->ins);
            if (KB.len + n < KB.max && KB.len + n < (int)sizeof KB.buf - 1) { memcpy(KB.buf + KB.len, h->ins, n); KB.len += n; KB.buf[KB.len] = 0; }
            KB.shift = false; KB.altgr = false;
            break; }
        case 1:
            while (KB.len > 0) { KB.len--; unsigned char c = KB.buf[KB.len]; if ((c & 0xC0) != 0x80) break; }
            KB.buf[KB.len] = 0;
            break;
        case 2: KB.shift = !KB.shift; KB.altgr = false; break;
        case 3: KB.altgr = !KB.altgr; KB.shift = false; break;
        case 4: if (KB.secret) KB.show = !KB.show; break;
        case 5: kb_finish(false); return true;
        case 6: kb_finish(true); return true;
        }
        kb_draw();
        return true;
    }
    return false;
}

/* ------------------------------------------------------------------ WIFI page */
#define WL_Y0 140
#define WL_H 44
#define WL_ROWS 10
static nw_ap_t s_aps[24];
static int s_nap;

static void wifi_draw(const nw_info_t *wi)
{
    fill_rect(0, BODY_Y - 4, LCD_W, LCD_H - BODY_Y + 4, C_BG);
    draw_text(14, BODY_Y + 8, "AVAILABLE NETWORKS", C_TEXT, -1, 2);
    button(430, BODY_Y + 2, 210, 40, wi->scanning ? "SCANNING..." : "RESCAN", wi->scanning ? C_GREY : C_BLUE, C_TEXT, 1);
    for (int i = 0; i < WL_ROWS && i < s_nap; i++) {
        int y = WL_Y0 + i * WL_H;
        bool cur = wi->state == NW_CONNECTED && !strcmp(wi->ssid, s_aps[i].ssid);
        fill_rect(14, y, 626, WL_H - 4, cur ? C_CARD_ON : C_CARD);
        draw_text(24, y + 4, s_aps[i].secured ? "#" : " ", C_AMBER, -1, 2);
        char s[40];
        strlcpy(s, s_aps[i].ssid, 25);
        draw_text(60, y + 4, s, C_TEXT, -1, 2);
        snprintf(s, sizeof s, "%ddBm ch%d", s_aps[i].rssi, s_aps[i].chan);
        draw_text(520, y + 12, s, C_DIM, -1, 1);
    }
    if (!s_nap) draw_text(24, WL_Y0 + 20, wi->scanning ? "scanning..." : "no networks - tap RESCAN", C_DIM, -1, 1);
    /* status panel */
    fill_rect(664, BODY_Y + 2, 346, 300, C_CARD);
    draw_text(678, BODY_Y + 14, "STATUS", C_DIM, -1, 1);
    const char *st = wi->state == NW_CONNECTED ? "CONNECTED" : wi->state == NW_CONNECTING ? "CONNECTING..." : wi->state == NW_FAILED ? "FAILED" : "NOT CONNECTED";
    uint16_t sc = wi->state == NW_CONNECTED ? C_GREEN : wi->state == NW_FAILED ? C_RED : C_AMBER;
    draw_text(678, BODY_Y + 36, st, sc, -1, 2);
    char b[64];
    if (wi->ssid[0]) { draw_text(678, BODY_Y + 84, wi->ssid, C_TEXT, -1, 1); }
    if (wi->state == NW_CONNECTED) {
        snprintf(b, sizeof b, "IP   %s", wi->ip); draw_text(678, BODY_Y + 112, b, C_TEXT, -1, 1);
        snprintf(b, sizeof b, "RSSI %d dBm", wi->rssi); draw_text(678, BODY_Y + 136, b, C_TEXT, -1, 1);
    }
    if (wi->saved) {
        draw_text(678, BODY_Y + 172, "saved - auto-connect on", C_DIM, -1, 1);
        button(678, BODY_Y + 210, 318, 44, "FORGET NETWORK", C_RED, C_TEXT, 1);
    } else draw_text(678, BODY_Y + 172, "tap a network to connect", C_DIM, -1, 1);
    draw_text(678, BODY_Y + 280 - 12, "# = password protected", C_DIM, -1, 1);
}

static void wifi_touch(int px, int py, const nw_info_t *wi)
{
    if (inside(px, py, 430, BODY_Y + 2, 210, 40)) { nw_scan(); return; }
    if (wi->saved && inside(px, py, 678, BODY_Y + 210, 318, 44)) { nw_forget(); return; }
    for (int i = 0; i < WL_ROWS && i < s_nap; i++) {
        if (!inside(px, py, 14, WL_Y0 + i * WL_H, 626, WL_H - 4)) continue;
        if (s_aps[i].secured) {
            char t[64];
            snprintf(t, sizeof t, "Password for %s", s_aps[i].ssid);
            strlcpy(KB.ctx_ssid, s_aps[i].ssid, sizeof KB.ctx_ssid);
            kb_open(KB_WIFI_PASS, t, "", true, 63);
            kb_draw();
        } else nw_connect(s_aps[i].ssid, "", true);
        return;
    }
}

/* ------------------------------------------------------------------ CAMS page */
#define CL_Y0 140
#define CL_H 60
static cam_t s_cams[CAM_MAX];
static cam_found_t s_fnd[16];
static int s_nfnd;
static int s_view_slot = -1;

static void cams_draw(void)
{
    fill_rect(0, BODY_Y - 4, LCD_W, LCD_H - BODY_Y + 4, C_BG);
    draw_text(14, BODY_Y + 8, "SAVED CAMERAS", C_TEXT, -1, 2);
    int row = 0;
    for (int i = 0; i < CAM_MAX; i++) {
        if (!s_cams[i].used) continue;
        int y = CL_Y0 + row * CL_H;
        fill_rect(14, y, 486, CL_H - 6, C_CARD);
        draw_text(24, y + 6, s_cams[i].name, C_TEXT, -1, 1);
        draw_text(24, y + 28, s_cams[i].ip, C_DIM, -1, 1);
        button(280, y + 8, 100, 40, "LOGIN", C_GREY, C_TEXT, 1);
        button(388, y + 8, 100, 40, "DELETE", C_GREY, C_TEXT, 1);
        draw_text(150, y + 18, "VIEW >", C_GREEN, -1, 2 - 1);
        row++;
    }
    if (!row) draw_text(24, CL_Y0 + 20, "none yet - scan and tap a result", C_DIM, -1, 1);

    cam_found_t *f = s_fnd;
    draw_text(520, BODY_Y + 8, "FOUND", C_TEXT, -1, 2);
    button(780, BODY_Y + 2, 230, 40, cam_scanning() ? "SCANNING..." : "SCAN NETWORK", cam_scanning() ? C_GREY : C_BLUE, C_TEXT, 1);
    for (int i = 0; i < s_nfnd && i < 7; i++) {
        int y = CL_Y0 + i * CL_H;
        bool saved = false;
        for (int k = 0; k < CAM_MAX; k++) if (s_cams[k].used && !strcmp(s_cams[k].ip, f[i].ip)) saved = true;
        fill_rect(520, y, 490, CL_H - 6, C_CARD);
        draw_text(530, y + 6, f[i].ip, C_TEXT, -1, 1);
        draw_text(530, y + 28, f[i].info, C_DIM, -1, 1);
        draw_text(900, y + 18, saved ? "SAVED" : "+ ADD", saved ? C_DIM : C_GREEN, -1, 1);
    }
    if (!s_nfnd) draw_text(530, CL_Y0 + 20, cam_scanning() ? "searching (ONVIF + port 554)..." : "tap SCAN NETWORK (needs WiFi)", C_DIM, -1, 1);
    draw_text(14, LCD_H - 24, "Live view uses JPEG snapshots (no H.264 decoder on this chip). ONVIF probe + RTSP port 554 sweep.", C_DIM, -1, 1);
}

static void cams_touch(int px, int py)
{
    if (inside(px, py, 780, BODY_Y + 2, 230, 40)) { cam_scan(); return; }
    int row = 0;
    for (int i = 0; i < CAM_MAX; i++) {
        if (!s_cams[i].used) continue;
        int y = CL_Y0 + row++ * CL_H;
        if (py < y || py >= y + CL_H - 6 || px < 14 || px >= 500) continue;
        if (px >= 388) { cam_remove(i); }
        else if (px >= 280) {
            KB.ctx_slot = i;
            kb_open(KB_CAM_USER, "Camera username", s_cams[i].user, false, 23);
            kb_draw();
        } else {
            s_view_slot = i;
            s_page = PG_VIEW;
        }
        return;
    }
    for (int i = 0; i < s_nfnd && i < 7; i++) {
        int y = CL_Y0 + i * CL_H;
        if (inside(px, py, 520, y, 490, CL_H - 6)) {
            char nm[24];
            snprintf(nm, sizeof nm, "CAM %s", s_fnd[i].ip + (strrchr(s_fnd[i].ip, '.') - s_fnd[i].ip) + 1);
            cam_add(s_fnd[i].ip, nm);
            return;
        }
    }
}

static void kb_finish(bool ok)
{
    kb_purpose_t p = KB.purpose;
    KB.purpose = KB_NONE;
    if (ok) {
        if (p == KB_WIFI_PASS) nw_connect(KB.ctx_ssid, KB.buf, true);
        else if (p == KB_CAM_USER) {
            strlcpy(KB.tmp_user, KB.buf, sizeof KB.tmp_user);
            kb_open(KB_CAM_PASS, "Camera password", s_cams[KB.ctx_slot].pass, true, 39);
            kb_draw();
            return;
        } else if (p == KB_CAM_PASS) cam_set_cred(KB.ctx_slot, KB.tmp_user, KB.buf);
    }
}

/* ------------------------------------------------------------------ AI detections page */
static int first_cam(void)
{
    cam_t all[CAM_MAX];
    cam_saved(all);
    for (int i = 0; i < CAM_MAX; i++) if (all[i].used) return i;
    return -1;
}

static void up(char *d, const char *s, size_t n)
{
    size_t i = 0;
    for (; s[i] && i + 1 < n; i++) d[i] = (s[i] >= 'a' && s[i] <= 'z') ? s[i] - 32 : s[i];
    d[i] = 0;
}

/* ---- tiny drawing primitives for the symbols */
static inline void px_(int x, int y, uint16_t c) { if (x >= 0 && x < g_ww && y >= 0 && y < g_hh) fb[(size_t)y * g_stride + x] = c; }
static void disc(int cx, int cy, int r, uint16_t c)
{
    for (int y = -r; y <= r; y++) for (int x = -r; x <= r; x++) if (x * x + y * y <= r * r) px_(cx + x, cy + y, c);
}
static void ring(int cx, int cy, int r, int th, uint16_t c)
{
    int ri = (r - th) * (r - th);
    for (int y = -r; y <= r; y++) for (int x = -r; x <= r; x++) { int d = x * x + y * y; if (d <= r * r && d > ri) px_(cx + x, cy + y, c); }
}
static void line(int x0, int y0, int x1, int y1, uint16_t c, int th)
{
    int dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
    int dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        for (int j = 0; j < th; j++) for (int i = 0; i < th; i++) px_(x0 + i - th / 2, y0 + j - th / 2, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/* colour names the camera reports -> RGB565 (known = false for "unknown") */
static uint16_t color_of(const char *s, bool *known)
{
    static const struct { const char *n; uint16_t c; } T[] = {
        { "black", RGB565(25, 25, 25) }, { "white", RGB565(245, 245, 245) }, { "gray", RGB565(128, 128, 128) },
        { "grey", RGB565(128, 128, 128) }, { "silver", RGB565(192, 192, 198) }, { "deepGray", RGB565(70, 70, 74) },
        { "red", RGB565(225, 40, 40) }, { "orange", RGB565(250, 140, 20) }, { "yellow", RGB565(250, 220, 30) },
        { "green", RGB565(40, 180, 70) }, { "cyan", RGB565(30, 200, 210) }, { "blue", RGB565(50, 110, 240) },
        { "deepBlue", RGB565(20, 50, 160) }, { "purple", RGB565(150, 60, 200) }, { "pink", RGB565(250, 130, 180) },
        { "brown", RGB565(130, 85, 45) }, { "mixture", RGB565(200, 170, 220) },
    };
    for (unsigned i = 0; i < sizeof T / sizeof *T; i++) if (!strcmp(T[i].n, s)) { *known = true; return T[i].c; }
    *known = false;
    return C_GREY;
}

typedef void (*icon_fn)(int x, int y, uint16_t c, int arg);
static void outlined(icon_fn f, int x, int y, uint16_t c, int arg)
{
    f(x - 1, y, C_DIM, arg); f(x + 1, y, C_DIM, arg); f(x, y - 1, C_DIM, arg); f(x, y + 1, C_DIM, arg);
    f(x, y, c, arg);
}

typedef struct { int8_t x, y; } pt_t;
static void poly(const pt_t *p, int n, int ox, int oy, uint16_t c)
{
    int ymin = 99, ymax = -99;
    for (int i = 0; i < n; i++) { if (p[i].y < ymin) ymin = p[i].y; if (p[i].y > ymax) ymax = p[i].y; }
    for (int yy = ymin; yy <= ymax; yy++) {
        int xs[16], k = 0;
        for (int i = 0; i < n && k < 16; i++) {
            int j = (i + 1) % n, y0 = p[i].y, y1 = p[j].y;
            if ((y0 <= yy && y1 > yy) || (y1 <= yy && y0 > yy)) xs[k++] = p[i].x + (yy - y0) * (p[j].x - p[i].x) / (y1 - y0);
        }
        for (int a = 1; a < k; a++) for (int b = a; b > 0 && xs[b] < xs[b - 1]; b--) { int t = xs[b]; xs[b] = xs[b - 1]; xs[b - 1] = t; }
        for (int a = 0; a + 1 < k; a += 2) fill_rect(ox + xs[a], oy + yy, xs[a + 1] - xs[a] + 1, 1, c);
    }
}
static void ic_shirt(int x, int y, uint16_t c, int longsl)
{
    static const pt_t SHORT[] = { {11,3},{14,3},{16,6},{18,3},{21,3},{29,9},{25,15},{23,12},{23,29},{9,29},{9,12},{7,15},{3,9} };
    static const pt_t LONG[] = { {11,3},{14,3},{16,6},{18,3},{21,3},{29,9},{30,28},{25,28},{23,14},{23,29},{9,29},{9,14},{7,28},{2,28},{3,9} };
    if (longsl) poly(LONG, sizeof LONG / sizeof *LONG, x, y, c); else poly(SHORT, sizeof SHORT / sizeof *SHORT, x, y, c);
}
static void ic_trousers(int x, int y, uint16_t c, int kind)      /* 0 long, 1 short, 2 skirt */
{
    static const pt_t LONGT[] = { {9,3},{23,3},{24,29},{18,29},{16,12},{14,29},{8,29} };
    static const pt_t SHORTT[] = { {9,3},{23,3},{25,16},{18,16},{16,10},{14,16},{7,16} };
    static const pt_t SKIRT[] = { {10,3},{22,3},{29,24},{3,24} };
    if (kind == 2) poly(SKIRT, 4, x, y, c);
    else if (kind == 1) poly(SHORTT, sizeof SHORTT / sizeof *SHORTT, x, y, c);
    else poly(LONGT, sizeof LONGT / sizeof *LONGT, x, y, c);
}
static void ic_glasses(int x, int y, uint16_t c, int a) { ring(x + 9, y + 18, 7, 3, c); ring(x + 23, y + 18, 7, 3, c); fill_rect(x + 15, y + 16, 3, 3, c); line(x + 2, y + 17, x + 3, y + 11, c, 2); line(x + 30, y + 17, x + 29, y + 11, c, 2); }
static void ic_mask(int x, int y, uint16_t c, int a) { fill_rect(x + 6, y + 13, 20, 13, c); line(x + 6, y + 15, x + 1, y + 11, c, 1); line(x + 26, y + 15, x + 31, y + 11, c, 1); fill_rect(x + 9, y + 18, 14, 1, C_CARD); fill_rect(x + 9, y + 22, 14, 1, C_CARD); }
static void ic_hat(int x, int y, uint16_t c, int a) { disc(x + 16, y + 20, 11, c); fill_rect(x, y + 21, 32, 12, C_CARD); fill_rect(x + 2, y + 21, 28, 4, c); }
static void ic_beard(int x, int y, uint16_t c, int a)
{
    ring(x + 16, y + 14, 11, 2, C_TEXT);
    for (int dy = 3; dy <= 10; dy++) for (int dx = -10; dx <= 10; dx++) if (dx * dx + dy * dy <= 100 && dx * dx + dy * dy > 20) px_(x + 16 + dx, y + 14 + dy, c);
}
static void ic_bag(int x, int y, uint16_t c, int a) { fill_rect(x + 8, y + 6, 16, 22, c); fill_rect(x + 11, y + 18, 10, 7, C_CARD); line(x + 8, y + 8, x + 4, y + 26, c, 2); line(x + 24, y + 8, x + 28, y + 26, c, 2); }
static void ic_things(int x, int y, uint16_t c, int a)
{
    static const pt_t BAG[] = { {4,14},{28,14},{26,29},{6,29} };
    poly(BAG, 4, x, y, c);
    ring(x + 16, y + 14, 7, 2, c);
}
static void ic_gender(int x, int y, uint16_t c, int male)
{
    if (male) { ring(x + 13, y + 19, 8, 3, c); line(x + 19, y + 13, x + 27, y + 5, c, 3); line(x + 19, y + 5, x + 28, y + 5, c, 3); line(x + 28, y + 5, x + 28, y + 14, c, 3); }
    else { ring(x + 16, y + 11, 8, 3, c); line(x + 16, y + 19, x + 16, y + 30, c, 3); line(x + 11, y + 25, x + 21, y + 25, c, 3); }
}
static void ic_face(int x, int y, uint16_t c, int mood)         /* 0 neutral 1 happy 2 sad 3 surprised */
{
    ring(x + 16, y + 16, 13, 2, c);
    fill_rect(x + 10, y + 11, 3, 3, c); fill_rect(x + 19, y + 11, 3, 3, c);
    if (mood == 1) { line(x + 9, y + 19, x + 13, y + 24, c, 2); line(x + 13, y + 24, x + 19, y + 24, c, 2); line(x + 19, y + 24, x + 23, y + 19, c, 2); }
    else if (mood == 2) { line(x + 9, y + 25, x + 13, y + 20, c, 2); line(x + 13, y + 20, x + 19, y + 20, c, 2); line(x + 19, y + 20, x + 23, y + 25, c, 2); }
    else if (mood == 3) ring(x + 16, y + 22, 4, 2, c);
    else line(x + 10, y + 22, x + 22, y + 22, c, 2);
}
static void ic_arrow(int x, int y, uint16_t c, int dirbits)      /* bit0 left, bit1 right, bit2 up, bit3 down */
{
    int dx = (dirbits & 2) ? 1 : (dirbits & 1) ? -1 : 0, dy = (dirbits & 8) ? 1 : (dirbits & 4) ? -1 : 0;
    if (!dx && !dy) return;
    int cx = x + 16, cy = y + 16, tx = cx + dx * 12, ty = cy + dy * 12;
    line(cx - dx * 12, cy - dy * 12, tx, ty, c, 3);
    line(tx, ty, tx - dx * 8 - dy * 7, ty - dy * 8 + dx * 7, c, 3);
    line(tx, ty, tx - dx * 8 + dy * 7, ty - dy * 8 - dx * 7, c, 3);
}
static void ic_vehicle(int x, int y, uint16_t c, int kind)       /* 0 car 1 truck/van 2 bus 3 bike */
{
    if (kind == 3) { ring(x + 7, y + 23, 6, 2, c); ring(x + 25, y + 23, 6, 2, c); line(x + 7, y + 23, x + 14, y + 11, c, 2); line(x + 14, y + 11, x + 22, y + 11, c, 2); line(x + 22, y + 11, x + 25, y + 23, c, 2); line(x + 14, y + 11, x + 18, y + 23, c, 2); line(x + 18, y + 23, x + 7, y + 23, c, 2); line(x + 21, y + 7, x + 25, y + 7, c, 2); return; }
    if (kind == 1) { fill_rect(x + 1, y + 7, 19, 17, c); fill_rect(x + 21, y + 12, 10, 12, c); fill_rect(x + 24, y + 14, 5, 4, C_CARD); }
    else if (kind == 2) { fill_rect(x + 1, y + 6, 30, 18, c); for (int i = 0; i < 4; i++) fill_rect(x + 4 + i * 7, y + 9, 5, 6, C_CARD); }
    else { fill_rect(x + 2, y + 15, 28, 9, c); fill_rect(x + 8, y + 8, 16, 8, c); fill_rect(x + 10, y + 10, 5, 4, C_CARD); fill_rect(x + 17, y + 10, 5, 4, C_CARD); }
    disc(x + 8, y + 25, 5, C_DIM); disc(x + 8, y + 25, 3, C_BG);
    disc(x + 24, y + 25, 5, C_DIM); disc(x + 24, y + 25, 3, C_BG);
}

static bool yes(const char *s) { return !strcmp(s, "yes") || !strcmp(s, "sunglasses"); }
static const char *low(const char *s, char *b, size_t n) { size_t i = 0; for (; s[i] && i + 1 < n; i++) b[i] = (s[i] >= 'A' && s[i] <= 'Z') ? s[i] + 32 : s[i]; b[i] = 0; return b; }

static void blit_thumb(int x, int y, const uint16_t *p, int w, int h)
{
    for (int j = 0; j < h; j++) memcpy(fb + (size_t)(y + j) * LCD_W + x, p + (size_t)j * w, w * 2);
}

/* draw an icon at S x S pixels: rendered 34x34 off-screen (with outline), then area-averaged down */
#define KEYC 0x0001
static void icon_small(icon_fn f, int arg, uint16_t c, int x, int y, int S)
{
    static uint16_t sc[34 * 34];
    for (int i = 0; i < 34 * 34; i++) sc[i] = KEYC;
    uint16_t *rf = fb; int rs = g_stride, rw = g_ww, rh = g_hh;
    fb = sc; g_stride = 34; g_ww = 34; g_hh = 34;
    outlined(f, 1, 1, c, arg);
    fb = rf; g_stride = rs; g_ww = rw; g_hh = rh;
    for (int dy = 0; dy < S; dy++) {
        int sy0 = dy * 34 / S, sy1 = (dy + 1) * 34 / S; if (sy1 <= sy0) sy1 = sy0 + 1;
        for (int dx = 0; dx < S; dx++) {
            int sx0 = dx * 34 / S, sx1 = (dx + 1) * 34 / S; if (sx1 <= sx0) sx1 = sx0 + 1;
            int n = 0, tot = 0, r = 0, gg = 0, bb = 0;
            for (int j = sy0; j < sy1; j++) for (int i = sx0; i < sx1; i++) {
                uint16_t p = sc[j * 34 + i]; tot++;
                if (p == KEYC) continue;
                n++; r += p >> 11; gg += (p >> 5) & 63; bb += p & 31;
            }
            if (n * 2 >= tot && n) px_(x + dx, y + dy, (uint16_t)(((r / n) << 11) | ((gg / n) << 5) | (bb / n)));
        }
    }
}

static void det_card(int x, int y, const det_t *d)
{
    fill_rect(x, y, 241, 214, C_CARD);
    char b[48], t[24];
    bool kn;
    snprintf(b, sizeof b, "#%d  %s", d->id, d->clock);
    draw_text(x + 8, y + 3, b, C_DIM, -1, 1);
    if (d->f_agegrp[0] && strcmp(d->f_agegrp, "unknown")) { char u[16]; up(u, d->f_agegrp, sizeof u); draw_text(x + 233 - (int)strlen(u) * 9, y + 3, u, C_DIM, -1, 1); }

    /* the camera's face crop (or the vehicle crop) */
    int tw, th;
    int kindpic = d->has_face ? 0 : d->has_other ? 2 : -1;
    fill_rect(x + 10, y + 24, 221, 140, C_BG);
    const uint16_t *p = kindpic >= 0 ? det_thumb(d->id, kindpic, &tw, &th) : NULL;
    if (p) blit_thumb(x + 10 + (221 - tw) / 2, y + 24 + (140 - th) / 2, p, tw, th);
    else text_center(x + 10, y + 24, 221, 140, kindpic < 0 ? "NO FACE" : "...", C_DIM, -1, 1);

    const int S = 24, STEP = 27;
    int ix = x + 10, iy = y + 168, n = 0;
    if (d->has_other && !d->has_human && !d->has_face) {
        low(d->v_type, t, sizeof t);
        int kind = !strcmp(d->o_kind, "BIKE") ? 3 : (strstr(t, "bus") ? 2 : (strstr(t, "truck") || strstr(t, "van") || strstr(t, "buggy") || strstr(t, "pickup")) ? 1 : 0);
        uint16_t col = color_of(d->v_color, &kn);
        icon_small(ic_vehicle, kind, col, x + 10, iy, S);
        if (d->v_plate[0]) {
            int pw = (int)strlen(d->v_plate) * 9 + 12;
            if (pw > 190) pw = 190;
            fill_rect(x + 10 + 30, iy + 1, pw, 22, RGB565(240, 240, 240));
            draw_text(x + 10 + 36, iy + 3, d->v_plate, C_DARKTXT, -1, 1);
        }
        char line2[48] = "", u[24];
        if (d->v_brand[0]) { up(u, d->v_brand, sizeof u); snprintf(line2, sizeof line2, "%s  ", u); }
        if (d->v_type[0]) { up(u, d->v_type, sizeof u); strlcat(line2, u, sizeof line2); }
        draw_text(x + 10, y + 194, line2, C_AMBER, -1, 1);
        return;
    }

    /* small symbols, left to right, wrapping once: gender, age, mood, clothing, direction, then yes-only attributes */
#define PUT(fn, a, col) do { if (n < 16) { icon_small(fn, a, col, ix + (n % 8) * STEP, iy + (n / 8) * 24 + (n / 8 ? 2 : 0), S); n++; } } while (0)
    const char *gnd = d->f_gender[0] ? d->f_gender : d->h_gender;
    if (!strcmp(gnd, "male")) PUT(ic_gender, 1, RGB565(90, 160, 255));
    else if (!strcmp(gnd, "female")) PUT(ic_gender, 0, RGB565(255, 130, 190));
    if (d->f_age[0] && strcmp(d->f_age, "255")) {
        draw_text(ix + (n % 8) * STEP, iy + 3 + (n / 8) * 26, d->f_age, C_TEXT, -1, 1);
        n += 1;
        if (strlen(d->f_age) > 2) n++;
    }
    if (d->f_expr[0]) {
        low(d->f_expr, t, sizeof t);
        int mood = strstr(t, "happy") ? 1 : strstr(t, "sad") ? 2 : strstr(t, "surpris") || strstr(t, "panic") ? 3 : strstr(t, "poker") || strstr(t, "calm") || strstr(t, "neutral") ? 0 : -1;
        if (mood >= 0) PUT(ic_face, mood, RGB565(250, 200, 60));
    }
    if (d->has_human) {
        uint16_t jc = color_of(d->h_jacket, &kn);
        low(d->h_jtype, t, sizeof t);
        PUT(ic_shirt, strstr(t, "long") ? 1 : 0, jc);
        uint16_t tc = color_of(d->h_trousers, &kn);
        low(d->h_ttype, t, sizeof t);
        PUT(ic_trousers, strstr(t, "skirt") ? 2 : strstr(t, "short") ? 1 : 0, tc);
        low(d->h_dir, t, sizeof t);
        int bits = (strstr(t, "left") ? 1 : 0) | (strstr(t, "right") ? 2 : 0) | (strstr(t, "up") ? 4 : 0) | (strstr(t, "down") || strstr(t, "low") ? 8 : 0);
        if (bits) PUT(ic_arrow, bits, C_GREEN);
    }
    if (yes(d->f_glass) || yes(d->h_glass)) PUT(ic_glasses, 0, C_TEXT);
    if (yes(d->f_mask) || yes(d->h_mask)) PUT(ic_mask, 0, RGB565(120, 190, 255));
    if (yes(d->f_hat) || yes(d->h_hat)) PUT(ic_hat, 0, C_AMBER);
    if (yes(d->f_beard)) PUT(ic_beard, 0, RGB565(170, 110, 60));
    if (yes(d->h_bag)) PUT(ic_bag, 0, RGB565(90, 200, 140));
    if (yes(d->h_things)) PUT(ic_things, 0, RGB565(200, 160, 255));
#undef PUT
}

/* legend: what the symbols mean */
static void det_legend(void)
{
    static const struct { icon_fn f; int arg; uint16_t c; const char *lbl; } L[] = {
        { ic_gender, 1, RGB565(90, 160, 255), "GENDER" }, { ic_face, 1, RGB565(250, 200, 60), "MOOD" },
        { ic_glasses, 0, C_TEXT, "GLASSES" }, { ic_mask, 0, RGB565(120, 190, 255), "MASK" }, { ic_hat, 0, C_AMBER, "HAT" },
        { ic_beard, 0, RGB565(170, 110, 60), "BEARD" }, { ic_bag, 0, RGB565(90, 200, 140), "BAG" },
        { ic_things, 0, RGB565(200, 160, 255), "CARRY" }, { ic_shirt, 1, RGB565(190, 190, 200), "TOP" },
        { ic_trousers, 0, RGB565(190, 190, 200), "PANTS" }, { ic_arrow, 2, C_GREEN, "MOVING" },
    };
    fill_rect(0, 558, LCD_W, 42, C_BG);
    int x = 12;
    for (unsigned i = 0; i < sizeof L / sizeof *L; i++) {
        L[i].f(x, 563, L[i].c, L[i].arg);
        x += 36;
        draw_text(x, 570, L[i].lbl, C_DIM, -1, 1);
        x += (int)strlen(L[i].lbl) * 9 + 10;
    }
}

static void det_draw(const det_t *dd, int nd, const char *st)
{
    fill_rect(0, BODY_Y - 4, LCD_W, LCD_H - BODY_Y + 4, C_BG);
    draw_text(14, BODY_Y + 2, "AI DETECTION", C_TEXT, -1, 2);
    uint16_t sc = strncmp(st, "LIVE", 4) ? C_AMBER : C_GREEN;
    draw_text(300, BODY_Y + 12, st, sc, -1, 1);
    if (!nd) text_center(0, 220, LCD_W, 120, "Waiting for people or cars in view...", C_DIM, -1, 2);
    for (int i = 0; i < nd && i < 8; i++) det_card(12 + (i % 4) * 253, 124 + (i / 4) * 218, &dd[i]);
    det_legend();
}

/* ------------------------------------------------------------------ live view page */
static void view_bar(bool full)
{
    char st[48]; float fps;
    cam_view_status(st, sizeof st, &fps);
    fill_rect(0, 0, LCD_W, 36, C_BG);
    button(4, 2, 120, 32, "< BACK", C_GREY, C_TEXT, 1);
    char b[96];
    snprintf(b, sizeof b, "%s  %s", s_view_slot >= 0 ? s_cams[s_view_slot].name : "", st);
    draw_text(140, 9, b, strncmp(st, "LIVE", 4) ? C_AMBER : C_GREEN, -1, 1);
    if (fps > 0) { snprintf(b, sizeof b, "%.1f fps", fps); draw_text(900, 9, b, C_DIM, -1, 1); }
}

/* ------------------------------------------------------------------ main loop */
static uint32_t fnv(const void *p, size_t n, uint32_t h)
{
    const uint8_t *b = p;
    while (n--) { h ^= *b++; h *= 16777619u; }
    return h;
}

static void gui_task(void *arg)
{
    static zb_dev_t shown[ZB_MAX_DEV];
    static int shown_del[ZB_MAX_DEV];
    static zb_status_t shown_zs;
    static nw_info_t shown_wi;
    static int shown_rst = -1;
    page_t shown_page = (page_t)-1;
    bool was_down = false, kb_shown = false;
    int64_t last_draw = 0;
    uint32_t last_sig = 0;

    fb = board_fb();
    fill_rect(0, 0, LCD_W, LCD_H, C_BG);
    flush();
    while (1) {
        int px, py;
        bool down = board_touch(&px, &py);
        zb_status_t zs; nw_info_t wi;
        zb_get_status(&zs);
        nw_info(&wi);
        int64_t now = esp_timer_get_time();
        bool edge = down && !was_down;
        was_down = down;

        if (KB.purpose != KB_NONE) {
            if (!kb_shown) { kb_draw(); kb_shown = true; }
            if (edge) kb_touch(px, py);
            if (KB.purpose == KB_NONE) { kb_shown = false; shown_page = (page_t)-1; }
            flush();
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }
        kb_shown = false;

        if (edge) {
            if (s_page == PG_VIEW) {
                if (inside(px, py, 0, 0, 140, 40)) { cam_view_stop(); s_page = PG_CAMS; }
            } else if (py < 44 && px >= TAB_X0 && px < TAB_X0 + 4 * (TAB_W + 6)) {
                int t = (px - TAB_X0) / (TAB_W + 6);
                if (t >= 0 && t < 4 && (page_t)t != s_page) {
                    s_page = (page_t)t;
                    if (s_page == PG_WIFI) nw_scan();
                }
            } else if (s_page == PG_SOCKETS) sockets_touch(px, py, &zs);
            else if (s_page == PG_WIFI) wifi_touch(px, py, &wi);
            else if (s_page == PG_CAMS) cams_touch(px, py);
        }
        if (s_rst_arm && now - s_rst_arm_t > 3000000) s_rst_arm = 0;
        if (s_del_arm >= 0 && now - s_del_arm_t > 3000000) s_del_arm = -1;
        if (KB.purpose != KB_NONE) continue;

        bool force = shown_page != s_page;
        if (force) {
            if (s_page == PG_DET) { det_start(first_cam()); nw_cam_busy(true); }
            else if (s_page == PG_VIEW) det_start(s_view_slot);
            else { det_stop(); if (shown_page == PG_DET) nw_cam_busy(cam_view_active()); }
            if (s_page == PG_VIEW) {
                fill_rect(0, 0, LCD_W, LCD_H, RGB565(0, 0, 0));
                cam_view_start(s_view_slot, 0, 40, LCD_W, LCD_H - 40);
            } else {
                if (shown_page == PG_VIEW) cam_view_stop();
                fill_rect(0, 0, LCD_W, LCD_H, C_BG);
            }
            for (int i = 0; i < ZB_MAX_DEV; i++) memset(&shown[i], 0xA5, sizeof shown[i]);
            shown_rst = -1; last_sig = 0;
            memset(&shown_zs, 0xA5, sizeof shown_zs);
            memset(&shown_wi, 0xA5, sizeof shown_wi);
            shown_page = s_page;
        }

        if (force || now - last_draw > 150000) {
            last_draw = now;
            if (s_page == PG_VIEW) {
                static int64_t last_bar;
                if (force || now - last_bar > 500000) { view_bar(force); last_bar = now; }
            } else {
                bool hdr = force || memcmp(&shown_zs, &zs, sizeof zs) || memcmp(&shown_wi, &wi, sizeof wi) ||
                           (s_page == PG_SOCKETS && shown_rst != s_rst_arm);
                if (hdr) {
                    draw_header(&zs, &wi);
                    if (s_page == PG_SOCKETS) draw_pair_buttons(&zs, s_rst_arm);
                    shown_rst = s_rst_arm;
                }
                if (s_page == PG_SOCKETS) {
                    int nslot[ZB_MAX_DEV], nn = 0;
                    zb_dev_t cur[ZB_MAX_DEV];
                    for (int i = 0; i < ZB_MAX_DEV; i++)
                        if (zb_get_dev(i, &cur[i])) nslot[nn++] = i;
                    bool relayout = force || nn != vis_n || memcmp(nslot, vis_slot, nn * sizeof nslot[0]);
                    if (relayout) {
                        memcpy(vis_slot, nslot, sizeof nslot);
                        vis_n = nn;
                        fill_rect(0, BODY_Y - 4, LCD_W, LCD_H - BODY_Y + 4, C_BG);
                        if (!nn) text_center(0, 200, LCD_W, 120, "No sockets paired yet - tap + PAIR SOCKETS", C_DIM, -1, 2);
                    }
                    for (int vi = 0; vi < vis_n; vi++) {
                        int i = vis_slot[vi];
                        int da = (s_del_arm == i);
                        if (relayout || memcmp(&cur[i], &shown[i], sizeof cur[i]) || da != shown_del[i]) {
                            draw_card(vi, &cur[i], da);
                            shown[i] = cur[i]; shown_del[i] = da;
                        }
                    }
                } else if (s_page == PG_WIFI) {
                    s_nap = nw_aps(s_aps, 24);
                    uint32_t sg = fnv(s_aps, s_nap * sizeof s_aps[0], fnv(&wi, sizeof wi, 2166136261u));
                    if (force || sg != last_sig) { wifi_draw(&wi); last_sig = sg; }
                } else if (s_page == PG_DET) {
                    det_t dd[8]; char dst[40];
                    int nd = det_get(dd, 8, dst, sizeof dst);
                    uint32_t sg = fnv(dd, nd * sizeof dd[0], fnv(dst, strlen(dst), 2166136261u));
                    for (int i = 0; i < nd; i++)
                        for (int k = 0; k < 3; k++) { int tw, th; const uint16_t *p = det_thumb(dd[i].id, k, &tw, &th); sg = fnv(&p, sizeof p, sg); }
                    if (force || sg != last_sig) { det_draw(dd, nd, dst); last_sig = sg; }
                } else if (s_page == PG_CAMS) {
                    cam_saved(s_cams);
                    s_nfnd = cam_found(s_fnd, 16);
                    uint32_t sg = fnv(s_cams, sizeof s_cams, fnv(s_fnd, s_nfnd * sizeof s_fnd[0], cam_scanning()));
                    if (force || sg != last_sig) { cams_draw(); last_sig = sg; }
                }
                shown_zs = zs; shown_wi = wi;
            }
            flush();
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

void gui_start(void)
{
    xTaskCreate(gui_task, "gui", 10240, NULL, 3, NULL);
}

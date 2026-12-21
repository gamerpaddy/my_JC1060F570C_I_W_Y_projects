/*
 * Touch GUI. The video fills x 0..799 (render.c); this file owns the control panel x 800..1023:
 *   tabs [VIEW] [CAM], page buttons, status text / camera log, and a full-screen "all camera commands" overlay.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "gui.h"
#include "gfx.h"
#include "render.h"
#include "uvc_host.h"
#include "save.h"
#include "net.h"
#include "wifiui.h"
#include "cmds.h"
#include "palettes.h"

static const char *TAG = "gui";
volatile int g_dbg[8];   /* 0 beat, 1 stage, 2 touch reads ok, 3 touch down count, 4/5 last x,y */

#define PX   800
#define PW   224

/* ------------------------------------------------------------------------------------------ */
/* persistent settings                                                                        */
/* ------------------------------------------------------------------------------------------ */
typedef struct {
    uint32_t magic;
    uint8_t pal, agc, invert, enhance, smooth, overlay, show_hist, hist_mode, bright, pad[3];
    int32_t off, span;
} cfg_t;
#define CFG_MAGIC 0x54485631u
static cfg_t cfg;
static int64_t cfg_dirty_us;
static int want_w;                         /* preferred camera frame width (restored after every connect) */

static void cfg_from_view(void)
{
    cfg.magic = CFG_MAGIC;
    cfg.pal = g_view.pal; cfg.agc = g_view.agc; cfg.invert = g_view.invert; cfg.enhance = g_view.enhance;
    cfg.smooth = g_view.smooth; cfg.overlay = g_view.overlay; cfg.show_hist = g_view.show_hist; cfg.hist_mode = g_view.hist_mode;
    cfg.off = g_view.off; cfg.span = g_view.span; cfg.pad[0] = g_view.debug; cfg.pad[1] = want_w / 4;
}

static void cfg_load(void)
{
    cfg.bright = 80;
    nvs_handle_t h;
    if (nvs_open("thermal", NVS_READONLY, &h) == ESP_OK) {
        cfg_t c; size_t n = sizeof c;
        if (nvs_get_blob(h, "cfg", &c, &n) == ESP_OK && n == sizeof c && c.magic == CFG_MAGIC && c.pal < N_PAL) {
            g_view.pal = c.pal; g_view.agc = c.agc; g_view.invert = c.invert; g_view.enhance = c.enhance % 3;
            g_view.smooth = c.smooth % 4; g_view.overlay = c.overlay; g_view.show_hist = c.show_hist; g_view.hist_mode = c.hist_mode % 3;
            g_view.off = c.off; g_view.span = c.span < 2 ? 1000 : c.span;
            cfg.bright = c.bright < 10 ? 80 : c.bright;
            g_view.debug = c.pad[0];
            want_w = c.pad[1] * 4;
        }
        nvs_close(h);
    }
}

static void cfg_touch(void) { cfg_dirty_us = esp_timer_get_time(); }

static void cfg_save(void)
{
    cfg_from_view();
    nvs_handle_t h;
    if (nvs_open("thermal", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "cfg", &cfg, sizeof cfg);
    nvs_commit(h);
    nvs_close(h);
}

/* ------------------------------------------------------------------------------------------ */
/* camera reply log                                                                           */
/* ------------------------------------------------------------------------------------------ */
#define LOGN 40
typedef struct { char t[56]; uint16_t col; } logl_t;
static logl_t logbuf[LOGN];
static int log_head, log_count;
static bool log_dirty;

static void log_add(const char *t, uint16_t col)
{
    logl_t *l = &logbuf[log_head];
    strlcpy(l->t, t, sizeof l->t);
    l->col = col;
    log_head = (log_head + 1) % LOGN;
    if (log_count < LOGN) log_count++;
    log_dirty = true;
}

static const logl_t *log_get(int i_from_newest) /* 0 = newest */
{
    if (i_from_newest >= log_count) return NULL;
    return &logbuf[(log_head - 1 - i_from_newest + LOGN * 2) % LOGN];
}

static bool is_printable_c(unsigned char c) { return c >= 32 && c < 127; }

/* A serial line can hold several STX..ETX framed replies; show "CMD,VAL..." of each without framing bytes. */
static void handle_reply_line(const char *line)
{
    const char *p = strstr(line, "cam_uart:");
    if (p) p += 9; else p = line;
    while (*p == ' ') p++;
    /* find "XXX," starts */
    int starts[8], ns = 0, len = (int)strlen(p);
    for (int i = 0; i + 3 < len && ns < 8; i++)
        if (isupper((unsigned char)p[i]) && isupper((unsigned char)p[i + 1]) && isupper((unsigned char)p[i + 2]) && p[i + 3] == ',')
            { starts[ns++] = i; i += 3; }
    if (!ns) {                                    /* plain text (e.g. "RES: ...", "BIT,14 (...)") */
        char t[56]; int o = 0;
        for (int i = 0; i < len && o < 55; i++) if (is_printable_c(p[i])) t[o++] = p[i];
        t[o] = 0;
        if (o) log_add(t, C_TEXT);
        return;
    }
    for (int k = 0; k < ns; k++) {
        int b = starts[k], e = (k + 1 < ns) ? starts[k + 1] : len;
        char seg[64]; int o = 0;
        for (int i = b; i < e && o < 63; i++) seg[o++] = p[i];
        seg[o] = 0;
        /* drop trailing control / replacement bytes, then the "<checksum>" tail after the last comma */
        while (o > 0 && !is_printable_c((unsigned char)seg[o - 1])) seg[--o] = 0;
        char *last = strrchr(seg, ',');
        if (last && last - seg >= 3) {
            int tl = (int)strlen(last + 1);
            bool junk = false;
            for (char *q = last + 1; *q; q++) if (!is_printable_c((unsigned char)*q) || *q == '.') junk = true;
            if (tl <= 3 && junk) *last = 0;
        }
        /* keep printable only */
        char t[56]; int w = 0;
        for (int i = 0; seg[i] && w < 55; i++) if (is_printable_c((unsigned char)seg[i])) t[w++] = seg[i];
        t[w] = 0;
        while (w > 0 && (t[w - 1] == ',' || t[w - 1] == '.')) t[--w] = 0;
        if (!w) continue;
        int rw, rh;
        if (sscanf(t, "RES,%d,%d", &rw, &rh) == 2) {
            for (int i = 0; i < uvc_nres(); i++) {
                int w2, h2; uvc_res_wh(i, &w2, &h2);
                if (w2 == rw && h2 == rh && i != uvc_cur_res()) { uvc_request_res(i, false); render_reset_filter(); }
            }
            char m[56]; snprintf(m, sizeof m, "RES: %dx%d", rw, rh);
            log_add(m, C_GREEN);
            continue;
        }
        char out[56]; uint16_t col = C_TEXT;
        char st = t[4];
        if (strlen(t) >= 5 && t[3] == ',' && (st == '0' || st == '1' || st == '2') && (t[5] == ',' || t[5] == 0) && strncmp(t, "BPM", 3) && strncmp(t, "AVS", 3)) {
            if (st == '2') { snprintf(out, sizeof out, "%.3s: unknown command", t); col = C_RED; }
            else if (st == '0') { snprintf(out, sizeof out, "%.3s: wrong param/range", t); col = C_ACCENT; }
            else if (t[5] == ',' && t[6]) { snprintf(out, sizeof out, "%.3s: %s", t, t + 6); col = C_GREEN; }
            else { snprintf(out, sizeof out, "%.3s: OK", t); col = C_GREEN; }
        } else {
            strlcpy(out, t, sizeof out);
        }
        log_add(out, col);
    }
}

/* ------------------------------------------------------------------------------------------ */
/* widgets                                                                                    */
/* ------------------------------------------------------------------------------------------ */
typedef struct {
    int16_t x, y, w, h;
    char label[28];
    uint8_t id;
    uint8_t page;           /* 0 = always, 1 = VIEW, 2 = CAM */
    bool on, repeat, dim;
} btn_t;

enum {
    B_TAB_VIEW, B_TAB_CAM,
    B_RES, B_PAL_PREV, B_PAL_NAME, B_PAL_NEXT, B_ENH, B_SMOOTH, B_AGC, B_INVERT, B_OVERLAY, B_HIST,
    B_AUTO, B_FREEZE, B_LVL_DN, B_LVL_UP, B_SPAN_DN, B_SPAN_UP, B_SAVE, B_LIGHT,
    B_K_UP, B_K_F, B_K_C, B_K_M, B_K_DN, B_K_S, B_BIT8, B_BIT14, B_CMDS, B_RESTART, B_GCS, B_DEBUG, B_WIFI,
    B_COUNT
};
static btn_t btns[B_COUNT];
static int page = 1;
enum { OV_NONE, OV_CMDS, OV_WIFI } ov = OV_NONE;

static void bset(int id, int pg, int x, int y, int w, int h, const char *l)
{
    btn_t *b = &btns[id];
    b->id = id; b->page = pg; b->x = x; b->y = y; b->w = w; b->h = h;
    strlcpy(b->label, l, sizeof b->label);
}

static void layout(void)
{
    const int x0 = PX + 6, cw = 103, x1 = PX + 115, fw = 212;
    bset(B_TAB_VIEW, 0, PX + 6, 2, 104, 36, "VIEW");
    bset(B_TAB_CAM, 0, PX + 114, 2, 104, 36, "CAMERA");
    bset(B_RES, 1, x0, 44, fw, 40, "Res");
    bset(B_PAL_PREV, 1, x0, 90, 34, 40, "<");
    bset(B_PAL_NAME, 1, x0 + 38, 90, 136, 40, "pal");
    bset(B_PAL_NEXT, 1, x0 + 178, 90, 34, 40, ">");
    bset(B_ENH, 1, x0, 136, cw, 40, "Enh");
    bset(B_SMOOTH, 1, x1, 136, cw, 40, "Smooth");
    bset(B_AGC, 1, x0, 182, cw, 40, "AGC");
    bset(B_INVERT, 1, x1, 182, cw, 40, "Invert");
    bset(B_OVERLAY, 1, x0, 228, cw, 40, "Overlay");
    bset(B_HIST, 1, x1, 228, cw, 40, "Hist");
    bset(B_AUTO, 1, x0, 274, cw, 40, "Auto-scale");
    bset(B_FREEZE, 1, x1, 274, cw, 40, "Freeze");
    bset(B_LVL_DN, 1, x0, 320, cw, 40, "Level -");
    bset(B_LVL_UP, 1, x1, 320, cw, 40, "Level +");
    bset(B_SPAN_DN, 1, x0, 366, cw, 40, "Span -");
    bset(B_SPAN_UP, 1, x1, 366, cw, 40, "Span +");
    bset(B_SAVE, 1, x0, 412, cw, 40, "Save SD");
    bset(B_LIGHT, 1, x1, 412, cw, 40, "Light");
    btns[B_LVL_DN].repeat = btns[B_LVL_UP].repeat = btns[B_SPAN_DN].repeat = btns[B_SPAN_UP].repeat = true;

    bset(B_K_UP, 2, PX + 80, 44, 64, 40, "+");
    bset(B_K_F, 2, PX + 8, 90, 64, 40, "F");
    bset(B_K_C, 2, PX + 80, 90, 64, 40, "FFC");
    bset(B_K_M, 2, PX + 152, 90, 64, 40, "M");
    bset(B_K_DN, 2, PX + 80, 136, 64, 40, "-");
    bset(B_K_S, 2, x0, 182, fw, 40, "S  system menu");
    bset(B_BIT8, 2, x0, 228, cw, 40, "8-bit");
    bset(B_BIT14, 2, x1, 228, cw, 40, "14-bit");
    bset(B_CMDS, 2, x0, 274, fw, 40, "All commands...");
    bset(B_RESTART, 2, x0, 320, cw, 36, "Restart");
    bset(B_GCS, 2, x1, 320, cw, 36, "GCS state");
    bset(B_DEBUG, 2, x0, 362, cw, 36, "Debug");
    bset(B_WIFI, 2, x1, 362, cw, 36, "Wi-Fi");
}

static void refresh_labels(void)
{
    char t[28];
    int n = uvc_nres(), w = 0, h = 0;
    if (n) uvc_res_wh(uvc_cur_res(), &w, &h);
    if (w) snprintf(t, sizeof t, "Res %dx%d", w, h); else snprintf(t, sizeof t, "Res (no camera)");
    strlcpy(btns[B_RES].label, t, sizeof t);
    strlcpy(btns[B_PAL_NAME].label, pal_name[g_view.pal], sizeof btns[0].label);
    static const char *enh[] = { "Enh: off", "Enh: equal", "Enh: plateau" };
    strlcpy(btns[B_ENH].label, enh[g_view.enhance], sizeof btns[0].label);
    snprintf(t, sizeof t, g_view.smooth ? "Smooth %d" : "Smooth off", g_view.smooth);
    strlcpy(btns[B_SMOOTH].label, t, sizeof t);
    btns[B_AGC].on = g_view.agc; btns[B_INVERT].on = g_view.invert; btns[B_OVERLAY].on = g_view.overlay;
    btns[B_FREEZE].on = g_view.freeze;
    btns[B_DEBUG].on = g_view.debug;
    if (net_ip()[0]) strlcpy(btns[B_WIFI].label, net_ip(), sizeof btns[0].label); else strlcpy(btns[B_WIFI].label, "Wi-Fi", sizeof btns[0].label);
    btns[B_WIFI].on = net_ip()[0] != 0;
    static const char *hm[] = { "full", "min/max", "window" };
    if (g_view.show_hist) snprintf(t, sizeof t, "Hist:%s", hm[g_view.hist_mode]); else snprintf(t, sizeof t, "Hist off");
    strlcpy(btns[B_HIST].label, t, sizeof t);
    btns[B_HIST].on = g_view.show_hist;
    btns[B_SMOOTH].on = g_view.smooth != 0;
    btns[B_ENH].on = g_view.enhance != 0;
    btns[B_LVL_DN].dim = btns[B_LVL_UP].dim = btns[B_SPAN_DN].dim = btns[B_SPAN_UP].dim = false;
    btns[B_FREEZE].label[0] = 0; strlcpy(btns[B_FREEZE].label, g_view.freeze ? "Frozen" : "Freeze", sizeof btns[0].label);
    btns[B_TAB_VIEW].on = page == 1; btns[B_TAB_CAM].on = page == 2;
}

static void draw_button(const btn_t *b, bool pressed)
{
    uint16_t bg = pressed ? C_BTN_DN : (b->on ? C_BTN_ON : C_BTN);
    gfx_fill(b->x, b->y, b->w, b->h, bg);
    gfx_frame(b->x, b->y, b->w, b->h, pressed ? C_TEXT : (b->on ? RGB565(80, 180, 255) : C_EDGE));
    gfx_text_c(b->x, b->y, b->w, b->h, b->label, b->dim ? C_DIM : C_TEXT, bg, 1);
}

static bool visible(const btn_t *b) { return b->page == 0 || b->page == page; }

static void draw_status(void);

static void draw_panel(void)
{
    refresh_labels();
    gfx_fill(PX, 0, PW, LCD_H, C_PANEL);
    for (int i = 0; i < B_COUNT; i++) if (visible(&btns[i])) draw_button(&btns[i], false);
    draw_status();
    gfx_flush(0, LCD_H);
}

static void draw_status(void)
{
    char t[40];
    rinfo_t ri; render_get_info(&ri);
    uvc_stats_t st; uvc_get_stats(&st);
    if (page == 1) {
        const int y0 = 460;
        gfx_fill(PX + 2, y0, PW - 4, LCD_H - y0, C_PANEL);
        snprintf(t, sizeof t, "win %d-%d", ri.lo, ri.hi);                 gfx_text(PX + 8, y0 + 2, t, C_TEXT, -1, 1);
        snprintf(t, sizeof t, "rng %d-%d", ri.vmin, ri.vmax);             gfx_text(PX + 8, y0 + 22, t, C_TEXT, -1, 1);
        snprintf(t, sizeof t, "ctr %d  %s", ri.centre, ri.thermal ? "14b" : "8b"); gfx_text(PX + 8, y0 + 42, t, C_TEXT, -1, 1);
        snprintf(t, sizeof t, "%.1ffps %.1fMB/s", st.fps, st.mbps);       gfx_text(PX + 8, y0 + 62, t, C_GREEN, -1, 1);
        snprintf(t, sizeof t, "drop%u bad%u err%u", (unsigned)st.dropped, (unsigned)st.bad, (unsigned)st.usb_err);
        gfx_text(PX + 8, y0 + 82, t, C_DIM, -1, 1);
        snprintf(t, sizeof t, "rnd %.1fms", ri.render_ms);                gfx_text(PX + 8, y0 + 102, t, C_DIM, -1, 1);
        if (g_view.debug) { char d[48]; uvc_debug(d, sizeof d); gfx_text(PX + 8, y0 + 138, d, C_DIM, -1, 1); }
        const char *ss = save_status();
        if (ss[0]) gfx_text(PX + 8, y0 + 120, ss, C_ACCENT, -1, 1);
        gfx_flush(y0, LCD_H);
    } else if (page == 2) {
        const int y0 = 404;
        gfx_fill(PX + 2, y0, PW - 4, LCD_H - y0, C_PANEL);
        gfx_text(PX + 8, y0 + 2, "camera returns", C_DIM, -1, 1);
        for (int i = 0; i < 9; i++) {
            const logl_t *l = log_get(i);
            if (!l) break;
            char t2[26]; strlcpy(t2, l->t, sizeof t2);
            gfx_text(PX + 6, LCD_H - 22 - i * 18, t2, l->col, -1, 1);
        }
        gfx_flush(y0, LCD_H);
    }
}

/* ------------------------------------------------------------------------------------------ */
/* full screen command overlay                                                                */
/* ------------------------------------------------------------------------------------------ */
#define LST_X 0
#define LST_W 620
#define LST_Y 44
#define ROW_H 28
#define LST_ROWS ((LCD_H - LST_Y) / ROW_H)

static int ov_sel = -1;
static int ov_scroll;                         /* first visible row */
static char ov_val[24];
static btn_t kb[20];
static int nkb;

static void ov_layout(void)
{
    const char *keys[16] = { "7", "8", "9", "DEL", "4", "5", "6", "CLR", "1", "2", "3", ",", "0", "-", ".", "SEND" };
    nkb = 0;
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++) {
            btn_t *b = &kb[nkb];
            memset(b, 0, sizeof *b);
            b->id = nkb; b->x = 632 + c * 98; b->y = 100 + r * 60; b->w = 92; b->h = 54;
            strlcpy(b->label, keys[r * 4 + c], sizeof b->label);
            nkb++;
        }
    btn_t *b = &kb[nkb];
    memset(b, 0, sizeof *b);
    b->id = nkb; b->x = 632; b->y = 346; b->w = 384; b->h = 44; strlcpy(b->label, "CLOSE", sizeof b->label); nkb++;
}

static void ov_draw_list(void)
{
    gfx_fill(LST_X, LST_Y, LST_W, LCD_H - LST_Y, C_BG);
    for (int i = 0; i < LST_ROWS; i++) {
        int k = ov_scroll + i;
        if (k >= N_CAM_CMDS) break;
        const cam_cmd_t *c = &CAM_CMDS[k];
        int y = LST_Y + i * ROW_H;
        bool sel = k == ov_sel;
        gfx_fill(LST_X, y, LST_W - 14, ROW_H - 2, sel ? C_BTN_ON : (k & 1 ? C_PANEL : C_BG));
        char t[96];
        snprintf(t, sizeof t, "%-4s%-9.9s %s", c->cmd, c->hint, c->desc);
        gfx_text(LST_X + 6, y + 5, t, sel ? C_WHITE : C_TEXT, -1, 1);
    }
    /* scrollbar */
    int sbh = LCD_H - LST_Y;
    gfx_fill(LST_W - 12, LST_Y, 12, sbh, C_PANEL);
    int th = sbh * LST_ROWS / N_CAM_CMDS, ty = LST_Y + (sbh - th) * ov_scroll / (N_CAM_CMDS - LST_ROWS);
    gfx_fill(LST_W - 11, ty, 10, th, C_EDGE);
}

static void ov_draw_right(void)
{
    gfx_fill(624, 0, LCD_W - 624, LCD_H, C_BG);
    char t[64];
    if (ov_sel >= 0) snprintf(t, sizeof t, "%s  [%s]", CAM_CMDS[ov_sel].cmd, CAM_CMDS[ov_sel].hint);
    else snprintf(t, sizeof t, "tap a command");
    gfx_text(632, 12, t, C_ACCENT, -1, 1);
    gfx_fill(632, 44, 384, 44, C_PANEL);
    gfx_frame(632, 44, 384, 44, C_EDGE);
    snprintf(t, sizeof t, "value: %s_", ov_val);
    gfx_text(640, 57, t, C_WHITE, -1, 1);
    for (int i = 0; i < nkb; i++) draw_button(&kb[i], false);
    gfx_text(632, 398, "camera returns", C_DIM, -1, 1);
    for (int i = 0; i < 10; i++) {
        const logl_t *l = log_get(i);
        if (!l) break;
        gfx_text(632, LCD_H - 22 - i * 20, l->t, l->col, -1, 1);
    }
}

static void ov_draw_all(void)
{
    gfx_fill(0, 0, LCD_W, LCD_H, C_BG);
    gfx_fill(0, 0, 620, LST_Y, C_PANEL);
    gfx_text(8, 13, "Camera commands - drag list to scroll, tap to select", C_TEXT, -1, 1);
    ov_draw_list();
    ov_draw_right();
    gfx_flush(0, LCD_H);
}

static void send_selected(void)
{
    if (ov_sel < 0) return;
    char b[64];
    if (ov_val[0]) snprintf(b, sizeof b, "%s,%s", CAM_CMDS[ov_sel].cmd, ov_val);
    else snprintf(b, sizeof b, "%s", CAM_CMDS[ov_sel].cmd);
    if (cdc_send(b)) { char m[56]; snprintf(m, sizeof m, ">> %s", b); log_add(m, C_DIM); }
    else log_add("not connected", C_RED);
}

static void ov_key(int i)
{
    const char *l = kb[i].label;
    size_t n = strlen(ov_val);
    if (!strcmp(l, "DEL")) { if (n) ov_val[n - 1] = 0; }
    else if (!strcmp(l, "CLR")) ov_val[0] = 0;
    else if (!strcmp(l, "SEND")) send_selected();
    else if (!strcmp(l, "CLOSE")) { ov = OV_NONE; return; }
    else if (n < sizeof ov_val - 1) { ov_val[n] = l[0]; ov_val[n + 1] = 0; }
}

/* ------------------------------------------------------------------------------------------ */
/* actions                                                                                    */
/* ------------------------------------------------------------------------------------------ */
static void send_cam(const char *s)
{
    if (cdc_send(s)) { char m[56]; snprintf(m, sizeof m, ">> %s", s); log_add(m, C_DIM); }
    else log_add("not connected", C_RED);
}

static void send_key(char k)
{
    rinfo_t ri; render_get_info(&ri);
    if ((k == 'S' || k == 'M') && ri.thermal) send_cam("BIT,8");     /* the OSD only exists in the 8-bit video phase */
    char b[16]; snprintf(b, sizeof b, "KBD,%c", k);
    send_cam(b);
}

static void win_to_manual(void)
{
    if (!g_view.agc) return;
    rinfo_t ri; render_get_info(&ri);
    g_view.off = ri.lo; g_view.span = ri.hi - ri.lo;
    g_view.agc = false;
}

static void win_shift(int dir)
{
    win_to_manual();
    int step = g_view.span / 20; if (step < 1) step = 1;
    int off = g_view.off + dir * step;
    if (off < 0) off = 0;
    if (off > 16383 - g_view.span) off = 16383 - g_view.span;
    g_view.off = off;
}

static void win_span(int dir)
{
    win_to_manual();
    int c = g_view.off + g_view.span / 2;
    int s = dir > 0 ? g_view.span * 5 / 4 + 1 : g_view.span * 4 / 5;
    if (s < 4) s = 4;
    if (s > 16383) s = 16383;
    int off = c - s / 2;
    if (off < 0) off = 0;
    if (off + s > 16383) off = 16383 - s;
    g_view.span = s; g_view.off = off;
}

static void btn_action(int id)
{
    switch (id) {
    case B_TAB_VIEW: page = 1; break;
    case B_TAB_CAM: page = 2; break;
    case B_RES: {
        int n = uvc_nres();
        if (n > 1) {
            int ni = (uvc_cur_res() + 1) % n, nw = 0, nh = 0;
            uvc_res_wh(ni, &nw, &nh); want_w = nw;
            uvc_request_res(ni, true); render_reset_filter();
        }
        break;
    }
    case B_PAL_PREV: g_view.pal = (g_view.pal + N_PAL - 1) % N_PAL; break;
    case B_PAL_NAME:
    case B_PAL_NEXT: g_view.pal = (g_view.pal + 1) % N_PAL; break;
    case B_ENH: g_view.enhance = (g_view.enhance + 1) % 3; break;
    case B_SMOOTH: g_view.smooth = (g_view.smooth + 1) % 4; render_reset_filter(); break;
    case B_AGC: g_view.agc = !g_view.agc; if (!g_view.agc) { rinfo_t ri; render_get_info(&ri); g_view.off = ri.lo; g_view.span = ri.hi - ri.lo; } break;
    case B_INVERT: g_view.invert = !g_view.invert; break;
    case B_OVERLAY: g_view.overlay = !g_view.overlay; break;
    case B_HIST:
        if (!g_view.show_hist) { g_view.show_hist = true; g_view.hist_mode = 0; }
        else if (g_view.hist_mode < 2) g_view.hist_mode++;
        else g_view.show_hist = false;
        break;
    case B_AUTO: { rinfo_t ri; render_get_info(&ri); g_view.agc = false; g_view.off = ri.vmin; g_view.span = ri.vmax - ri.vmin; break; }
    case B_FREEZE: g_view.freeze = !g_view.freeze; break;
    case B_LVL_DN: win_shift(-1); break;
    case B_LVL_UP: win_shift(1); break;
    case B_SPAN_DN: win_span(-1); break;
    case B_SPAN_UP: win_span(1); break;
    case B_SAVE: save_request(); break;
    case B_LIGHT: {
        static const int lv[] = { 20, 45, 70, 100 };
        int k = 0;
        for (int i = 0; i < 4; i++) if (cfg.bright >= lv[i]) k = i;
        cfg.bright = lv[(k + 1) % 4];
        board_backlight(cfg.bright);
        break;
    }
    case B_K_UP: send_key('+'); break;
    case B_K_DN: send_key('-'); break;
    case B_K_F: send_key('F'); break;
    case B_K_C: send_key('C'); break;
    case B_K_M: send_key('M'); break;
    case B_K_S: send_key('S'); break;
    case B_BIT8: send_cam("BIT,8"); break;
    case B_BIT14: send_cam("BIT,14"); break;
    case B_CMDS: ov = OV_CMDS; break;
    case B_RESTART: uvc_request_restart(); log_add("restarting stream", C_DIM); break;
    case B_GCS: send_cam("GCS"); break;
    case B_DEBUG: g_view.debug = !g_view.debug; break;
    case B_WIFI: ov = OV_WIFI; break;
    }
    cfg_touch();
}

/* ------------------------------------------------------------------------------------------ */
/* touch handling                                                                             */
/* ------------------------------------------------------------------------------------------ */
typedef enum { CAP_NONE, CAP_BTN, CAP_KEY, CAP_LIST, CAP_VIDEO } cap_t;
static cap_t cap;
static int cap_id, cap_x0, cap_y0, cap_scroll0;
static bool cap_moved;
static int64_t cap_t0, cap_rep;
static bool need_panel = true, need_ov = true;

static inline bool inside(int x, int y, const btn_t *b) { return x >= b->x && x < b->x + b->w && y >= b->y && y < b->y + b->h; }

static void on_press(int x, int y)
{
    ESP_LOGI(TAG, "touch %d,%d", x, y);
    cap = CAP_NONE; cap_moved = false; cap_x0 = x; cap_y0 = y; cap_t0 = esp_timer_get_time(); cap_rep = 0;
    if (ov == OV_WIFI) return;
    if (ov == OV_CMDS) {
        for (int i = 0; i < nkb; i++) if (inside(x, y, &kb[i])) { cap = CAP_KEY; cap_id = i; draw_button(&kb[i], true); gfx_flush(kb[i].y, kb[i].y + kb[i].h); return; }
        if (x < LST_W && y >= LST_Y) { cap = CAP_LIST; cap_scroll0 = ov_scroll; }
        return;
    }
    if (x < PX) { cap = CAP_VIDEO; return; }
    for (int i = 0; i < B_COUNT; i++) {
        if (visible(&btns[i]) && inside(x, y, &btns[i])) { cap = CAP_BTN; cap_id = i; draw_button(&btns[i], true); gfx_flush(btns[i].y, btns[i].y + btns[i].h); return; }
    }
}

static void on_move(int x, int y)
{
    if (abs(x - cap_x0) > 10 || abs(y - cap_y0) > 10) cap_moved = true;
    if (cap == CAP_LIST) {
        int rows = (cap_y0 - y) / ROW_H;
        int s = cap_scroll0 + rows;
        if (s < 0) s = 0;
        if (s > N_CAM_CMDS - LST_ROWS) s = N_CAM_CMDS - LST_ROWS;
        if (s != ov_scroll) { ov_scroll = s; ov_draw_list(); gfx_flush(LST_Y, LCD_H); }
    } else if (cap == CAP_BTN && btns[cap_id].repeat && inside(x, y, &btns[cap_id])) {
        int64_t now = esp_timer_get_time();
        if (now - cap_t0 > 350000 && now - cap_rep > 90000) { cap_rep = now; btn_action(cap_id); cap_moved = true; need_panel = true; }
    }
}

static void on_release(int x, int y)
{
    if (ov == OV_WIFI) { wifiui_tap(x, y); if (!wifiui_active()) { ov = OV_NONE; need_panel = true; } return; }
    if (cap == CAP_BTN) {
        if (inside(x, y, &btns[cap_id]) && !(btns[cap_id].repeat && cap_moved && cap_rep)) btn_action(cap_id);
        need_panel = true;
    } else if (cap == CAP_KEY) {
        if (inside(x, y, &kb[cap_id])) { ov_key(cap_id); }
        need_ov = true;
        if (ov == OV_NONE) need_panel = true;
    } else if (cap == CAP_LIST) {
        if (!cap_moved && y >= LST_Y) {
            int k = ov_scroll + (y - LST_Y) / ROW_H;
            if (k < N_CAM_CMDS) { ov_sel = k; ov_val[0] = 0; need_ov = true; }
        }
    } else if (cap == CAP_VIDEO) {
        if (!cap_moved && esp_timer_get_time() - cap_t0 < 600000) { g_view.overlay = !g_view.overlay; cfg_touch(); need_panel = true; }
    }
    cap = CAP_NONE;
}

static void gui_task(void *arg)
{
    bool prev = false;
    int lx = 0, ly = 0;
    int64_t last_status = 0;
    static int shown_page = -1;
    int shown_res = -2, shown_nres = -1;
    for (;;) {
        int x, y;
        g_dbg[0]++; g_dbg[1] = 1;
        bool down = board_touch(&x, &y);
        g_dbg[1] = 2; if (down) { g_dbg[3]++; g_dbg[4] = x; g_dbg[5] = y; }
        if (down && !prev) on_press(x, y);
        else if (down && prev) on_move(x, y);
        else if (!down && prev) on_release(lx, ly);
        prev = down; lx = x; ly = y;

        g_dbg[1] = 3;
        char line[128];
        while (cdc_get_line(line, sizeof line)) handle_reply_line(line);

        g_dbg[1] = 4;
        int64_t now = esp_timer_get_time();
        { static int ramp; if (now > 5000000 && ramp < 4) { static int64_t lt; if (now - lt > 500000) { lt = now; ramp++; board_backlight(8 + (cfg.bright - 8) * ramp / 4); } } }
        { static int64_t hb; if (now - hb > 2000000) { hb = now; ESP_LOGI(TAG, "gui alive"); } }
        { /* after every (re)connect switch back to the resolution the user chose last */
            static int prev_n; static bool restored;
            int nres = uvc_nres();
            if (nres != prev_n) { prev_n = nres; restored = false; }
            if (nres > 1 && !restored && want_w && uvc_state() == UVC_STREAMING) {
                restored = true;
                for (int i = 0; i < nres; i++) {
                    int rw = 0, rh = 0; uvc_res_wh(i, &rw, &rh);
                    if (rw == want_w && i != uvc_cur_res()) { uvc_request_res(i, true); render_reset_filter(); break; }
                }
            }
        }
        if (uvc_cur_res() != shown_res || uvc_nres() != shown_nres) {
            shown_res = uvc_cur_res(); shown_nres = uvc_nres();
            need_panel = true;
        }
        { static bool was_ov; g_render_pause = (ov != OV_NONE);
          if (ov == OV_CMDS && !was_ov) { vTaskDelay(pdMS_TO_TICKS(120)); need_ov = true; }
          if (ov == OV_WIFI && !was_ov) { vTaskDelay(pdMS_TO_TICKS(120)); wifiui_open(); }   /* let an in-flight frame finish */
          was_ov = (ov != OV_NONE); }
        if (ov == OV_WIFI) {
            wifiui_poll();
        } else if (ov == OV_CMDS) {
            if (need_ov || log_dirty) { ov_draw_all(); need_ov = false; log_dirty = false; }
        } else {
            if (shown_page != page || need_panel) { draw_panel(); shown_page = page; need_panel = false; need_ov = true; log_dirty = false; last_status = now; }
            else if (log_dirty || now - last_status > 300000) { refresh_labels(); draw_status(); last_status = now; log_dirty = false; }
        }
        g_dbg[1] = 9;
        if (cfg_dirty_us && now - cfg_dirty_us > 1500000) { cfg_dirty_us = 0; cfg_save(); }
        vTaskDelay(pdMS_TO_TICKS(12));
    }
}

void gui_start(void)
{
    cfg_load();
    board_backlight(8);                      /* start dim: lower power peak while the USB camera powers up; ramped in gui_task */
    layout();
    ov_layout();
    xTaskCreatePinnedToCore(gui_task, "gui", 8192, NULL, 7, NULL, 0);
}

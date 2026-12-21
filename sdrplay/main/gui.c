/*
 * Touch GUI for the RSP1 receiver on the 1024x600 panel.
 *
 *   y   0.. 58  header: frequency (tap = keypad), mode, squelch state, S-meter, USB/stream status
 *   y  60..198  spectrum (full ADC span)         tap/drag in spectrum or waterfall = tune
 *   y 198..214  frequency axis
 *   y 214..374  waterfall
 *   y 382..592  controls (mode, start/stop, tuning, sliders, toggles)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "gui.h"
#include "board.h"
#include "rsp1.h"
#include "spectrum.h"
#include "demod.h"
#include "font9x18.h"

static const char *TAG = "gui";

/* ------------------------------------------------------------------------------------------ */
/* configuration / persistence                                                                */
/* ------------------------------------------------------------------------------------------ */

typedef struct {
    uint32_t magic;
    uint32_t center;       /* tuner centre, Hz */
    int32_t  offset;       /* listening channel relative to the centre, Hz */
    uint8_t  mode, span_idx, step_idx, lna, mixer, ifgain, volume, squelch, deemph50, mute, bright, autostart;
} cfg_t;

#define CFG_MAGIC 0x53445231u
static cfg_t cfg = {
    .magic = CFG_MAGIC, .center = 99750000, .offset = 250000, .mode = MODE_WFM, .span_idx = 0, .step_idx = 6,
    .lna = 1, .mixer = 1, .ifgain = 35, .volume = 60, .squelch = 0, .deemph50 = 1, .mute = 0, .bright = 80, .autostart = 1,
};
static volatile int64_t s_cfg_changed_us;

static const uint32_t SPAN_HZ[3] = { 1536000, 3072000, 6144000 };
static const char *SPAN_NAME[3] = { "1.5M", "3M", "6M" };
static const uint32_t STEP_HZ[] = { 1000, 5000, 9000, 10000, 12500, 25000, 100000, 200000, 1000000 };
#define N_STEPS ((int)(sizeof STEP_HZ / sizeof STEP_HZ[0]))
static const int MODE_DEF_STEP[MODE_COUNT] = { 6, 4, 5, 0, 0, 0 };
/* displayed channel passband (Hz relative to the tuned frequency) */
static const int MODE_BW_LO[MODE_COUNT] = { -75000, -6250, -4500, 0, -3000, -250 };
static const int MODE_BW_HI[MODE_COUNT] = { 75000, 6250, 4500, 3000, 0, 250 };

static void cfg_load(void)
{
    nvs_handle_t h;
    if (nvs_open("sdr", NVS_READONLY, &h) != ESP_OK) return;
    cfg_t c; size_t n = sizeof c;
    if (nvs_get_blob(h, "cfg", &c, &n) == ESP_OK && n == sizeof c && c.magic == CFG_MAGIC &&
        c.mode < MODE_COUNT && c.span_idx < 3 && c.step_idx < N_STEPS) {
        cfg = c;
    }
    nvs_close(h);
}

static void cfg_save(void)
{
    nvs_handle_t h;
    if (nvs_open("sdr", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "cfg", &cfg, sizeof cfg);
    nvs_commit(h);
    nvs_close(h);
}

static void cfg_touch(void) { s_cfg_changed_us = esp_timer_get_time(); }

/* ------------------------------------------------------------------------------------------ */
/* radio controller (USB operations run in their own task so the GUI never blocks)           */
/* ------------------------------------------------------------------------------------------ */

typedef enum { C_START, C_STOP, C_TUNE, C_OFFSET, C_GAIN, C_RATE } ctl_cmd_t;
static QueueHandle_t s_ctlq;
static volatile bool s_want_run;
static volatile bool s_busy;

static void ctl(ctl_cmd_t c) { xQueueSend(s_ctlq, &c, 0); }

static void radio_apply_all(void)
{
    rsp1_set_rate(SPAN_HZ[cfg.span_idx]);
    rsp1_set_freq(cfg.center);
    rsp1_set_gain(cfg.lna, cfg.mixer, cfg.ifgain);
    rsp1_set_channel(cfg.offset);
}

static void ctl_task(void *arg)
{
    int64_t last_try = 0;
    while (1) {
        ctl_cmd_t c;
        if (xQueueReceive(s_ctlq, &c, pdMS_TO_TICKS(250)) == pdTRUE) {
            s_busy = true;
            switch (c) {
            case C_START:
                s_want_run = true;
                radio_apply_all();
                rsp1_start();
                break;
            case C_STOP:
                s_want_run = false;
                rsp1_stop();
                break;
            case C_TUNE:
                rsp1_set_freq(cfg.center);
                rsp1_set_channel(cfg.offset);
                break;
            case C_OFFSET:
                rsp1_set_channel(cfg.offset);
                break;
            case C_GAIN:
                rsp1_set_gain(cfg.lna, cfg.mixer, cfg.ifgain);
                break;
            case C_RATE:
                rsp1_set_rate(SPAN_HZ[cfg.span_idx]);
                rsp1_set_channel(cfg.offset);
                break;
            }
            s_busy = false;
            continue;
        }
        /* idle: keep the stream alive / auto-start when the RSP1 shows up */
        rsp1_status_t st;
        rsp1_get_status(&st);
        if (st.present && st.streaming && rsp1_stalled()) {
            ESP_LOGW(TAG, "stream stalled, restarting");
            s_busy = true; rsp1_restart(); s_busy = false;
        } else if (st.present && !st.streaming && s_want_run && esp_timer_get_time() - last_try > 2000000) {
            last_try = esp_timer_get_time();
            s_busy = true;
            radio_apply_all();
            rsp1_start();
            s_busy = false;
        }
    }
}

/* tuning --------------------------------------------------------------------------------------- */

static inline int64_t cur_freq(void) { return (int64_t)cfg.center + cfg.offset; }

static void set_freq(int64_t f)
{
    if (f < 100000) f = 100000;
    if (f > 1999000000LL) f = 1999000000LL;
    const int64_t maxoff = (int64_t)SPAN_HZ[cfg.span_idx] * 4 / 10;
    const int64_t off = f - (int64_t)cfg.center;
    if (llabs(off) <= maxoff && cfg.center >= 100000) {
        if (cfg.offset != (int32_t)off) { cfg.offset = (int32_t)off; ctl(C_OFFSET); }
    } else {
        int64_t c = f - 250000;                        /* keep the signal off the tuner's DC spike */
        if (c < 100000) c = 100000;
        cfg.center = (uint32_t)c;
        cfg.offset = (int32_t)(f - c);
        ctl(C_TUNE);
    }
    cfg_touch();
}

static void set_mode(int m, bool default_step)
{
    cfg.mode = (uint8_t)m;
    demod_set_mode((demod_mode_t)m);
    if (default_step) cfg.step_idx = (uint8_t)MODE_DEF_STEP[m];
    cfg_touch();
}

static void set_span(int idx)
{
    const int64_t f = cur_freq();
    cfg.span_idx = (uint8_t)idx;
    /* keep the listening frequency; re-centre if the channel would fall too close to the span edge */
    const int64_t maxoff = (int64_t)SPAN_HZ[idx] * 4 / 10;
    if (llabs((int64_t)cfg.offset) > maxoff) {
        cfg.center = (uint32_t)(f - 250000);
        cfg.offset = 250000;
        ctl(C_TUNE);
    }
    ctl(C_RATE);
    cfg_touch();
}

/* ------------------------------------------------------------------------------------------ */
/* drawing primitives                                                                         */
/* ------------------------------------------------------------------------------------------ */

#define C_BG      RGB565(10, 14, 22)
#define C_PANEL   RGB565(22, 28, 42)
#define C_BTN     RGB565(44, 56, 82)
#define C_BTN_ON  RGB565(0, 110, 190)
#define C_BTN_DN  RGB565(110, 130, 175)
#define C_TEXT    RGB565(235, 240, 250)
#define C_DIM     RGB565(130, 142, 165)
#define C_ACCENT  RGB565(255, 205, 0)
#define C_GREEN   RGB565(60, 220, 100)
#define C_RED     RGB565(240, 70, 70)
#define C_GRID    RGB565(36, 48, 66)
#define C_LINE    RGB565(0, 230, 255)
#define C_FILL    RGB565(0, 60, 96)

static uint16_t *fb;
static int dirty_y0 = LCD_H, dirty_y1 = 0;

static inline void mark(int y0, int y1)
{
    if (y0 < dirty_y0) dirty_y0 = y0;
    if (y1 > dirty_y1) dirty_y1 = y1;
}
static void flush_dirty(void)
{
    if (dirty_y1 > dirty_y0) board_lcd_flush(dirty_y0, dirty_y1);
    dirty_y0 = LCD_H; dirty_y1 = 0;
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    if (w <= 0 || h <= 0) return;
    for (int j = 0; j < h; j++) {
        uint16_t *p = fb + (size_t)(y + j) * LCD_W + x;
        for (int i = 0; i < w; i++) p[i] = c;
    }
    mark(y, y + h);
}

static void frame_rect(int x, int y, int w, int h, uint16_t c)
{
    fill_rect(x, y, w, 1, c); fill_rect(x, y + h - 1, w, 1, c);
    fill_rect(x, y, 1, h, c); fill_rect(x + w - 1, y, 1, h, c);
}

static int text_w(const char *t, int sc) { return (int)strlen(t) * FONT_W * sc; }

/* bg < 0 -> transparent */
static void draw_text(int x, int y, const char *t, uint16_t fg, int bg, int sc)
{
    for (; *t; t++, x += FONT_W * sc) {
        int c = (unsigned char)*t;
        if (c < 32 || c > 126) c = '?';
        const uint16_t *g = &font9x18[(c - 32) * FONT_H];
        for (int r = 0; r < FONT_H; r++) {
            const uint16_t bits = g[r];
            for (int sy = 0; sy < sc; sy++) {
                const int py = y + r * sc + sy;
                if (py < 0 || py >= LCD_H) continue;
                uint16_t *row = fb + (size_t)py * LCD_W;
                for (int b = 0; b < FONT_W; b++) {
                    const int on = (bits >> (FONT_W - 1 - b)) & 1;
                    if (!on && bg < 0) continue;
                    const uint16_t col = on ? fg : (uint16_t)bg;
                    for (int sx = 0; sx < sc; sx++) {
                        const int px = x + b * sc + sx;
                        if (px >= 0 && px < LCD_W) row[px] = col;
                    }
                }
            }
        }
    }
    mark(y, y + FONT_H * sc);
}

static void text_center(int x, int y, int w, int h, const char *t, uint16_t fg, int bg, int sc)
{
    draw_text(x + (w - text_w(t, sc)) / 2, y + (h - FONT_H * sc) / 2, t, fg, bg, sc);
}

/* ------------------------------------------------------------------------------------------ */
/* widgets                                                                                    */
/* ------------------------------------------------------------------------------------------ */

typedef struct {
    int16_t x, y, w, h;
    char label[24];
    char sub[24];           /* optional second line */
    uint8_t id;
    bool on;                /* toggled / selected look */
} btn_t;

typedef struct {
    int16_t x, y, w, h;
    const char *name;
    int vmin, vmax;
    uint8_t *val;
    uint8_t id;
} slider_t;

enum {
    B_MODE0 = 0, B_RUN = 6, B_DN10, B_DN1, B_STEP, B_UP1, B_UP10, B_FREQ, B_PRESET, B_SPAN, B_DEEMP, B_LNA, B_MIX, B_MUTE, B_COUNT
};
enum { S_VOL, S_SQL, S_IFG, S_BRI, S_COUNT };

#define ROW_A 382
#define ROW_B 436
#define ROW_C 490
#define ROW_D 544

static btn_t btns[B_COUNT];
static slider_t sliders[S_COUNT];

static void btn_init(int id, int x, int y, int w, int h, const char *label)
{
    btn_t *b = &btns[id];
    b->x = x; b->y = y; b->w = w; b->h = h; b->id = id;
    snprintf(b->label, sizeof b->label, "%s", label);
    b->sub[0] = 0;
}

static void ui_layout(void)
{
    for (int i = 0; i < MODE_COUNT; i++) btn_init(B_MODE0 + i, 8 + i * 124, ROW_A, 118, 48, demod_mode_name((demod_mode_t)i));
    btn_init(B_RUN, 756, ROW_A, 260, 48, "START");
    btn_init(B_DN10, 8, ROW_B, 70, 48, "<<");
    btn_init(B_DN1, 84, ROW_B, 70, 48, "<");
    btn_init(B_STEP, 160, ROW_B, 170, 48, "STEP");
    btn_init(B_UP1, 336, ROW_B, 70, 48, ">");
    btn_init(B_UP10, 412, ROW_B, 70, 48, ">>");
    btn_init(B_FREQ, 488, ROW_B, 140, 48, "ENTER f");
    btn_init(B_PRESET, 634, ROW_B, 150, 48, "PRESETS");
    btn_init(B_SPAN, 790, ROW_B, 120, 48, "SPAN");
    btn_init(B_DEEMP, 916, ROW_B, 100, 48, "DEEMP");
    btn_init(B_LNA, 8, ROW_D, 150, 48, "LNA");
    btn_init(B_MIX, 164, ROW_D, 150, 48, "MIXER");
    btn_init(B_MUTE, 320, ROW_D, 150, 48, "MUTE");

    sliders[S_VOL] = (slider_t){ 8, ROW_C, 326, 48, "VOL", 0, 100, &cfg.volume, S_VOL };
    sliders[S_SQL] = (slider_t){ 344, ROW_C, 326, 48, "SQL", 0, 100, &cfg.squelch, S_SQL };
    sliders[S_IFG] = (slider_t){ 680, ROW_C, 336, 48, "IF GAIN", 0, 59, &cfg.ifgain, S_IFG };
    sliders[S_BRI] = (slider_t){ 476, ROW_D, 270, 48, "LIGHT", 10, 100, &cfg.bright, S_BRI };
}

static void draw_button(const btn_t *b, bool pressed)
{
    const uint16_t bg = pressed ? C_BTN_DN : (b->on ? C_BTN_ON : C_BTN);
    fill_rect(b->x, b->y, b->w, b->h, bg);
    frame_rect(b->x, b->y, b->w, b->h, pressed ? C_TEXT : (b->on ? RGB565(80, 180, 255) : RGB565(70, 84, 115)));
    if (b->sub[0]) {
        text_center(b->x, b->y + 2, b->w, 22, b->label, C_TEXT, bg, 1);
        text_center(b->x, b->y + 24, b->w, 22, b->sub, C_ACCENT, bg, 1);
    } else {
        text_center(b->x, b->y, b->w, b->h, b->label, C_TEXT, bg, 1);
    }
}

static void draw_slider(const slider_t *s)
{
    fill_rect(s->x, s->y, s->w, s->h, C_BTN);
    const int fillw = (int)((int64_t)(*s->val - s->vmin) * (s->w - 4) / (s->vmax - s->vmin));
    fill_rect(s->x + 2, s->y + 2, fillw, s->h - 4, RGB565(0, 95, 165));
    frame_rect(s->x, s->y, s->w, s->h, RGB565(70, 84, 115));
    char t[40];
    if (s->id == S_SQL && *s->val == 0) snprintf(t, sizeof t, "%s  off", s->name);
    else snprintf(t, sizeof t, "%s  %d", s->name, *s->val);
    draw_text(s->x + 10, s->y + (s->h - FONT_H) / 2, t, C_TEXT, -1, 1);
}

/* ------------------------------------------------------------------------------------------ */
/* spectrum + waterfall                                                                       */
/* ------------------------------------------------------------------------------------------ */

#define HDR_H   58
#define SP_Y    60
#define SP_H    138
#define AX_Y    (SP_Y + SP_H)
#define AX_H    16
#define WF_Y    (AX_Y + AX_H)
#define WF_H    160
#define CTL_Y   376

static uint8_t *wf_hist;               /* WF_H rows of SPEC_BINS, ring (PSRAM) */
static int wf_head;
static float sm[SPEC_BINS];            /* smoothed trace */
static float floor_u = 40.0f;          /* noise floor estimate, in spectrum units (0.47 dB each) */
static uint16_t cmap[256];
static uint16_t lut[256];
static int16_t ytop[SPEC_BINS];
static int idle_key = -2;       /* what the spectrum area currently shows when not live */

static void cmap_init(void)
{
    static const struct { float t; int r, g, b; } st[] = {
        { 0.0f, 0, 0, 0 }, { 0.2f, 0, 0, 140 }, { 0.4f, 0, 150, 220 }, { 0.6f, 250, 230, 0 }, { 0.8f, 255, 60, 0 }, { 1.0f, 255, 255, 255 },
    };
    for (int i = 0; i < 256; i++) {
        const float t = i / 255.0f;
        int k = 0;
        while (k < 4 && t > st[k + 1].t) k++;
        const float f = (t - st[k].t) / (st[k + 1].t - st[k].t);
        cmap[i] = RGB565((int)(st[k].r + f * (st[k + 1].r - st[k].r)), (int)(st[k].g + f * (st[k + 1].g - st[k].g)),
                         (int)(st[k].b + f * (st[k + 1].b - st[k].b)));
    }
}

#define RANGE_U 150.0f                 /* displayed dynamic range in spectrum units (~70 dB) */

static void update_floor(const uint8_t *row)
{
    uint16_t hist[256] = { 0 };
    for (int i = 0; i < SPEC_BINS; i++) hist[row[i]]++;
    int acc = 0, med = 0;
    for (; med < 255; med++) { acc += hist[med]; if (acc >= SPEC_BINS / 2) break; }
    floor_u += ((float)med - floor_u) * 0.08f;
}

static void freq_label(char *out, size_t n, int64_t f)
{
    if (f >= 1000000) snprintf(out, n, "%.2f", f / 1e6);
    else snprintf(out, n, "%.0fk", f / 1e3);
}

static void draw_axis(bool force_bg)
{
    fill_rect(0, AX_Y, LCD_W, AX_H, C_PANEL);
    const uint32_t span = SPAN_HZ[cfg.span_idx];
    static const uint32_t cand[] = { 20000, 50000, 100000, 200000, 500000, 1000000 };
    uint32_t sp = cand[5];
    for (int i = 0; i < 6; i++) if ((float)cand[i] * LCD_W / span >= 120.0f) { sp = cand[i]; break; }
    const int64_t fl = (int64_t)cfg.center - span / 2;
    int64_t f = ((fl + sp - 1) / sp) * sp;
    for (; f < fl + (int64_t)span; f += sp) {
        const int x = (int)((f - fl) * LCD_W / span);
        fill_rect(x, AX_Y, 1, 5, C_DIM);
        char t[16]; freq_label(t, sizeof t, f);
        const int tw = text_w(t, 1);
        int tx = x - tw / 2;
        if (tx < 1) tx = 1;
        if (tx + tw > LCD_W - 1) tx = LCD_W - 1 - tw;
        draw_text(tx, AX_Y - 1, t, C_DIM, -1, 1);
    }
}

static void draw_spectrum(void)
{
    /* trace */
    const float lo = floor_u - 15.0f;
    for (int x = 0; x < SPEC_BINS; x++) {
        float t = (sm[x] - lo) / RANGE_U;
        if (t < 0) t = 0; else if (t > 1) t = 1;
        ytop[x] = (int16_t)(SP_Y + SP_H - 2 - (int)(t * (SP_H - 4)));
    }
    const uint32_t span = SPAN_HZ[cfg.span_idx];
    static const uint32_t cand[] = { 20000, 50000, 100000, 200000, 500000, 1000000 };
    uint32_t sp = cand[5];
    for (int i = 0; i < 6; i++) if ((float)cand[i] * LCD_W / span >= 120.0f) { sp = cand[i]; break; }
    const int64_t fl = (int64_t)cfg.center - span / 2;
    static uint8_t vgrid[LCD_W];
    memset(vgrid, 0, sizeof vgrid);
    for (int64_t f = ((fl + sp - 1) / sp) * sp; f < fl + (int64_t)span; f += sp) {
        const int x = (int)((f - fl) * LCD_W / span);
        if (x >= 0 && x < LCD_W) vgrid[x] = 1;
    }
    /* horizontal grid every 10 dB (21.25 units) counted from the plot bottom */
    for (int y = SP_Y; y < SP_Y + SP_H; y++) {
        uint16_t *row = fb + (size_t)y * LCD_W;
        const float up = ((SP_Y + SP_H - 2) - y) * RANGE_U / (SP_H - 4);
        const bool hgrid = fmodf(up + 0.5f, 21.25f) < 1.2f;
        for (int x = 0; x < LCD_W; x++) {
            const int a = ytop[x], b = x ? ytop[x - 1] : a;
            const int top = a < b ? a : b, bot = a < b ? b : a;
            uint16_t c;
            if (y < top) c = (hgrid || vgrid[x]) ? C_GRID : C_BG;
            else if (y <= bot) c = C_LINE;
            else c = C_FILL;
            row[x] = c;
        }
    }
    mark(SP_Y, SP_Y + SP_H);
}

static void draw_waterfall(void)
{
    const float lo = floor_u - 15.0f;
    for (int i = 0; i < 256; i++) {
        float t = ((float)i - lo) / RANGE_U;
        if (t < 0) t = 0; else if (t > 1) t = 1;
        lut[i] = cmap[(int)(t * 255.0f)];
    }
    for (int r = 0; r < WF_H; r++) {
        const uint8_t *src = wf_hist + (size_t)((wf_head - r + WF_H) % WF_H) * SPEC_BINS;
        uint16_t *dst = fb + (size_t)(WF_Y + r) * LCD_W;
        for (int x = 0; x < SPEC_BINS; x++) dst[x] = lut[src[x]];
    }
    mark(WF_Y, WF_Y + WF_H);
}

static void draw_markers(void)
{
    const uint32_t span = SPAN_HZ[cfg.span_idx];
    const int xc = LCD_W / 2 + (int)((int64_t)cfg.offset * LCD_W / (int64_t)span);
    int x0 = LCD_W / 2 + (int)((int64_t)(cfg.offset + MODE_BW_LO[cfg.mode]) * LCD_W / (int64_t)span);
    int x1 = LCD_W / 2 + (int)((int64_t)(cfg.offset + MODE_BW_HI[cfg.mode]) * LCD_W / (int64_t)span);
    if (x1 - x0 < 4) { x0 = xc - 2; x1 = xc + 2; }
    const uint16_t band = RGB565(255, 190, 0);
    for (int y = SP_Y; y < SP_Y + SP_H; y++) {
        if (y & 1) continue;
        if (x0 >= 0 && x0 < LCD_W) fb[(size_t)y * LCD_W + x0] = band;
        if (x1 >= 0 && x1 < LCD_W) fb[(size_t)y * LCD_W + x1] = band;
    }
    for (int y = WF_Y; y < WF_Y + WF_H; y++) {
        if (x0 >= 0 && x0 < LCD_W) fb[(size_t)y * LCD_W + x0] = band;
        if (x1 >= 0 && x1 < LCD_W) fb[(size_t)y * LCD_W + x1] = band;
    }
    for (int y = SP_Y; y < WF_Y + WF_H; y++) {
        if (y >= AX_Y && y < WF_Y) continue;
        if (xc >= 0 && xc < LCD_W) fb[(size_t)y * LCD_W + xc] = RGB565(255, 60, 60);
    }
    /* small triangle pointer on the axis strip */
    for (int k = 0; k < 6; k++) {
        for (int d = -k; d <= k; d++) {
            const int px = xc + d, py = AX_Y + AX_H - 1 - (5 - k);
            if (px >= 0 && px < LCD_W) fb[(size_t)py * LCD_W + px] = RGB565(255, 60, 60);
        }
    }
    mark(SP_Y, WF_Y + WF_H);
}

static void draw_idle_message(const char *l1, const char *l2)
{
    fill_rect(0, SP_Y, LCD_W, SP_H, C_BG);
    fill_rect(0, WF_Y, LCD_W, WF_H, RGB565(4, 6, 12));
    text_center(0, SP_Y + 28, LCD_W, 30, l1, C_ACCENT, -1, 2);
    text_center(0, SP_Y + 80, LCD_W, 22, l2, C_DIM, -1, 1);
}

/* ------------------------------------------------------------------------------------------ */
/* header                                                                                     */
/* ------------------------------------------------------------------------------------------ */

static void draw_header(const rsp1_status_t *st)
{
    char t[80];
    const int64_t f = cur_freq();
    snprintf(t, sizeof t, "%lld.%03lld.%03lld ", (long long)(f / 1000000), (long long)((f / 1000) % 1000), (long long)(f % 1000));
    char t2[24];
    snprintf(t2, sizeof t2, "%-12s", t);
    draw_text(10, 2, t2, C_TEXT, C_PANEL, 3);
    draw_text(10 + text_w(t2, 3) + 2, 36, "Hz", C_DIM, C_PANEL, 1);
    snprintf(t2, sizeof t2, "%-4s", demod_mode_name((demod_mode_t)cfg.mode));
    draw_text(372, 6, t2, C_ACCENT, C_PANEL, 2);
    if (cfg.squelch) draw_text(372, 42, demod_squelch_open() ? "SQL OPEN  " : "SQL CLOSED", demod_squelch_open() ? C_GREEN : C_DIM, C_PANEL, 1);
    else draw_text(372, 42, "          ", C_DIM, C_PANEL, 1);

    /* status */
    const char *state = !st->present ? "RSP1 not found - use the USB-HS port" :
                        (st->streaming ? "RSP1 receiving" : "RSP1 ready (stopped)");
    snprintf(t, sizeof t, "%-48s", state);
    draw_text(560, 3, t, st->streaming ? C_GREEN : (st->present ? C_ACCENT : C_RED), C_PANEL, 1);
    if (st->streaming) {
        snprintf(t, sizeof t, "%.3f MS/s lost %lu drop %lu err %lu", st->adc_rate / 1e6, (unsigned long)st->samples_lost,
                 (unsigned long)st->ring_drops, (unsigned long)(st->usb_errs + st->pkts_err));
        char t3[80]; snprintf(t3, sizeof t3, "%-48s", t);
        draw_text(560, 21, t3, C_DIM, C_PANEL, 1);
    } else {
        draw_text(560, 21, "                                                ", C_DIM, C_PANEL, 1);
    }

    /* S-meter */
    const float db = demod_level_db();
    float v = (db + 100.0f) / 80.0f;
    if (v < 0) v = 0; else if (v > 1) v = 1;
    snprintf(t, sizeof t, "%4.0f dB", db);
    draw_text(560, 40, t, C_TEXT, C_PANEL, 1);
    const int bx = 640, bw = 376, bh = 14, by = 42;
    const int fw = (int)(v * (bw - 2));
    const int g_end = (int)(0.6f * (bw - 2)), y_end = (int)(0.85f * (bw - 2));
    int x = 0, seg;
    seg = fw < g_end ? fw : g_end; fill_rect(bx + 1, by + 1, seg, bh - 2, C_GREEN); x = seg;
    seg = (fw < y_end ? fw : y_end) - x; if (seg > 0) { fill_rect(bx + 1 + x, by + 1, seg, bh - 2, C_ACCENT); x += seg; }
    seg = fw - x; if (seg > 0) { fill_rect(bx + 1 + x, by + 1, seg, bh - 2, C_RED); x += seg; }
    fill_rect(bx + 1 + x, by + 1, bw - 2 - x, bh - 2, RGB565(8, 10, 16));
    frame_rect(bx, by, bw, bh, RGB565(70, 84, 115));
}

/* ------------------------------------------------------------------------------------------ */
/* controls                                                                                   */
/* ------------------------------------------------------------------------------------------ */

static int pressed_btn = -1;

static void sync_button_state(void)
{
    rsp1_status_t st;
    rsp1_get_status(&st);
    for (int i = 0; i < MODE_COUNT; i++) btns[B_MODE0 + i].on = (cfg.mode == i);
    const bool run = st.streaming || s_want_run;
    btns[B_RUN].on = run;
    snprintf(btns[B_RUN].label, sizeof btns[B_RUN].label, "%s", run ? "STOP" : "START");
    uint32_t sh = STEP_HZ[cfg.step_idx];
    if (sh >= 1000000) snprintf(btns[B_STEP].label, sizeof btns[B_STEP].label, "STEP %.0f MHz", sh / 1e6);
    else if (sh % 1000) snprintf(btns[B_STEP].label, sizeof btns[B_STEP].label, "STEP %.1f kHz", sh / 1e3);
    else snprintf(btns[B_STEP].label, sizeof btns[B_STEP].label, "STEP %lu kHz", (unsigned long)(sh / 1000));
    snprintf(btns[B_SPAN].label, sizeof btns[B_SPAN].label, "SPAN %s", SPAN_NAME[cfg.span_idx]);
    snprintf(btns[B_DEEMP].label, sizeof btns[B_DEEMP].label, "%dus", cfg.deemph50 ? 50 : 75);
    btns[B_LNA].on = cfg.lna;
    snprintf(btns[B_LNA].label, sizeof btns[B_LNA].label, "LNA %s", cfg.lna ? "ON" : "OFF");
    btns[B_MIX].on = cfg.mixer;
    snprintf(btns[B_MIX].label, sizeof btns[B_MIX].label, "MIXER %s", cfg.mixer ? "ON" : "OFF");
    btns[B_MUTE].on = cfg.mute;
    snprintf(btns[B_MUTE].label, sizeof btns[B_MUTE].label, "%s", cfg.mute ? "MUTED" : "MUTE");
    btns[B_DEEMP].on = false;
}

static void draw_controls(void)
{
    sync_button_state();
    for (int i = 0; i < B_COUNT; i++) draw_button(&btns[i], pressed_btn == i);
    for (int i = 0; i < S_COUNT; i++) draw_slider(&sliders[i]);
}

/* ------------------------------------------------------------------------------------------ */
/* overlays: keypad + presets                                                                 */
/* ------------------------------------------------------------------------------------------ */

typedef enum { OV_NONE, OV_KEYPAD, OV_PRESETS } ov_t;
static ov_t ov = OV_NONE;
static btn_t ovb[24];
static int ovn;
static char kp[16];

typedef struct { const char *name; uint32_t hz; uint8_t mode; } preset_t;
static const preset_t presets[12] = {
    { "FM broadcast", 98000000, MODE_WFM }, { "FM broadcast", 104000000, MODE_WFM }, { "Air guard", 121500000, MODE_AM },
    { "Air 118", 118000000, MODE_AM }, { "Marine CH16", 156800000, MODE_NFM }, { "2 m amateur", 145500000, MODE_NFM },
    { "PMR446", 446006250, MODE_NFM }, { "70 cm amateur", 433500000, MODE_NFM }, { "NOAA weather", 162550000, MODE_NFM },
    { "MW 1000k", 1000000, MODE_AM }, { "WWV 10 MHz", 10000000, MODE_AM }, { "CB 27.185", 27185000, MODE_AM },
};

#define OVX 212
#define OVY 44
#define OVW 600
#define OVH 380

static void ov_add(int id, int x, int y, int w, int h, const char *l, const char *sub)
{
    btn_t *b = &ovb[ovn++];
    b->x = x; b->y = y; b->w = w; b->h = h; b->id = id; b->on = false;
    snprintf(b->label, sizeof b->label, "%s", l);
    snprintf(b->sub, sizeof b->sub, "%s", sub ? sub : "");
}

static void ov_open(ov_t which)
{
    ov = which;
    ovn = 0;
    if (which == OV_KEYPAD) {
        kp[0] = 0;
        static const char *keys = "789456123.0<";
        for (int i = 0; i < 12; i++) {
            char l[2] = { keys[i], 0 };
            ov_add(i, OVX + 20 + (i % 3) * 120, OVY + 86 + (i / 3) * 70, 110, 60, keys[i] == '<' ? "DEL" : l, NULL);
        }
        ov_add(20, OVX + 390, OVY + 86, 190, 60, "MHz", NULL);
        ov_add(21, OVX + 390, OVY + 156, 190, 60, "kHz", NULL);
        ov_add(22, OVX + 390, OVY + 226, 190, 60, "CLEAR", NULL);
        ov_add(23, OVX + 390, OVY + 296, 190, 60, "CANCEL", NULL);
    } else {
        for (int i = 0; i < 12; i++) {
            char sub[24];
            snprintf(sub, sizeof sub, "%.3f MHz %s", presets[i].hz / 1e6, demod_mode_name((demod_mode_t)presets[i].mode));
            ov_add(i, OVX + 12 + (i % 3) * 194, OVY + 12 + (i / 3) * 76, 186, 68, presets[i].name, sub);
        }
        ov_add(20, OVX + 12, OVY + 322, OVW - 24, 46, "CANCEL", NULL);
    }
}

static void ov_draw(void)
{
    fill_rect(OVX, OVY, OVW, OVH, C_PANEL);
    frame_rect(OVX, OVY, OVW, OVH, C_ACCENT);
    if (ov == OV_KEYPAD) {
        fill_rect(OVX + 20, OVY + 14, OVW - 40, 60, C_BG);
        char t[24];
        snprintf(t, sizeof t, "%s_", kp);
        draw_text(OVX + 30, OVY + 16, t, C_ACCENT, C_BG, 3);
    }
    for (int i = 0; i < ovn; i++) draw_button(&ovb[i], false);
}

static void ov_close(void) { ov = OV_NONE; }

static void ov_action(int id)
{
    if (ov == OV_KEYPAD) {
        const size_t n = strlen(kp);
        if (id <= 11) {
            static const char *keys = "789456123.0<";
            const char k = keys[id];
            if (k == '<') { if (n) kp[n - 1] = 0; }
            else if (k == '.') { if (!strchr(kp, '.') && n < 11) { kp[n] = '.'; kp[n + 1] = 0; } }
            else if (n < 11) { kp[n] = k; kp[n + 1] = 0; }
        } else if (id == 20 || id == 21) {
            const double v = atof(kp);
            const double hz = id == 20 ? v * 1e6 : v * 1e3;
            if (hz >= 100e3 && hz <= 1999e6) { set_freq((int64_t)(hz + 0.5)); ov_close(); }
            else { kp[0] = 0; }
        } else if (id == 22) kp[0] = 0;
        else if (id == 23) ov_close();
    } else if (ov == OV_PRESETS) {
        if (id < 12) {
            set_mode(presets[id].mode, true);
            set_freq(presets[id].hz);
            ov_close();
        } else ov_close();
    }
}

/* ------------------------------------------------------------------------------------------ */
/* touch handling                                                                             */
/* ------------------------------------------------------------------------------------------ */

typedef enum { CAP_NONE, CAP_BTN, CAP_SLIDER, CAP_TUNE, CAP_OVBTN } cap_t;
static cap_t cap = CAP_NONE;
static int cap_id;
static bool ui_dirty = true, full_redraw = true, hdr_dirty = true;

static inline bool inside(int x, int y, int bx, int by, int bw, int bh) { return x >= bx && x < bx + bw && y >= by && y < by + bh; }

static void slider_set(slider_t *s, int x)
{
    int v = s->vmin + (int)(((int64_t)(x - s->x) * (s->vmax - s->vmin) + s->w / 2) / s->w);
    if (v < s->vmin) v = s->vmin;
    if (v > s->vmax) v = s->vmax;
    if (*s->val == v) return;
    *s->val = (uint8_t)v;
    switch (s->id) {
    case S_VOL: demod_set_volume(v); break;
    case S_SQL: demod_set_squelch(v); break;
    case S_IFG: ctl(C_GAIN); break;
    case S_BRI: board_backlight(v); break;
    }
    cfg_touch();
    ui_dirty = true;
}

static void tune_from_x(int x)
{
    const int64_t span = SPAN_HZ[cfg.span_idx];
    int64_t f = (int64_t)cfg.center + (int64_t)(x - LCD_W / 2) * span / LCD_W;
    const int64_t st = STEP_HZ[cfg.step_idx];
    f = ((f + st / 2) / st) * st;
    if (f != cur_freq()) { set_freq(f); ui_dirty = hdr_dirty = true; }
}

static void tune_step(int n)
{
    set_freq(cur_freq() + (int64_t)n * STEP_HZ[cfg.step_idx]);
    ui_dirty = hdr_dirty = true;
}

static void btn_action(int id)
{
    rsp1_status_t st;
    switch (id) {
    case B_MODE0 ... B_MODE0 + MODE_COUNT - 1:
        set_mode(id - B_MODE0, true);
        break;
    case B_RUN:
        rsp1_get_status(&st);
        {
            const bool running = st.streaming || s_want_run;
            if (running) ctl(C_STOP); else ctl(C_START);
            s_want_run = !running;
        }
        break;
    case B_DN10: tune_step(-10); break;
    case B_DN1:  tune_step(-1); break;
    case B_UP1:  tune_step(1); break;
    case B_UP10: tune_step(10); break;
    case B_STEP: cfg.step_idx = (uint8_t)((cfg.step_idx + 1) % N_STEPS); cfg_touch(); break;
    case B_FREQ: ov_open(OV_KEYPAD); break;
    case B_PRESET: ov_open(OV_PRESETS); break;
    case B_SPAN: set_span((cfg.span_idx + 1) % 3); break;
    case B_DEEMP: cfg.deemph50 = !cfg.deemph50; demod_set_deemph_us(cfg.deemph50 ? 50 : 75); cfg_touch(); break;
    case B_LNA: cfg.lna = !cfg.lna; ctl(C_GAIN); cfg_touch(); break;
    case B_MIX: cfg.mixer = !cfg.mixer; ctl(C_GAIN); cfg_touch(); break;
    case B_MUTE: cfg.mute = !cfg.mute; demod_set_mute(cfg.mute); cfg_touch(); break;
    }
    ui_dirty = hdr_dirty = true;
    if (ov != OV_NONE) full_redraw = true;
}

static void on_press(int x, int y)
{
    cap = CAP_NONE;
    if (ov != OV_NONE) {
        for (int i = 0; i < ovn; i++) if (inside(x, y, ovb[i].x, ovb[i].y, ovb[i].w, ovb[i].h)) { cap = CAP_OVBTN; cap_id = i; draw_button(&ovb[i], true); return; }
        return;
    }
    for (int i = 0; i < S_COUNT; i++) {
        if (inside(x, y, sliders[i].x, sliders[i].y, sliders[i].w, sliders[i].h)) { cap = CAP_SLIDER; cap_id = i; slider_set(&sliders[i], x); return; }
    }
    for (int i = 0; i < B_COUNT; i++) {
        if (inside(x, y, btns[i].x, btns[i].y, btns[i].w, btns[i].h)) { cap = CAP_BTN; cap_id = i; pressed_btn = i; ui_dirty = true; return; }
    }
    if (y >= SP_Y && y < WF_Y + WF_H) { cap = CAP_TUNE; tune_from_x(x); return; }
    if (y < HDR_H && x < 360) { ov_open(OV_KEYPAD); full_redraw = true; }
}

static void on_move(int x, int y)
{
    switch (cap) {
    case CAP_SLIDER: slider_set(&sliders[cap_id], x); break;
    case CAP_TUNE: tune_from_x(x); break;
    case CAP_BTN: {
        const int p = inside(x, y, btns[cap_id].x, btns[cap_id].y, btns[cap_id].w, btns[cap_id].h) ? cap_id : -1;
        if (p != pressed_btn) { pressed_btn = p; ui_dirty = true; }
        break;
    }
    default: break;
    }
}

static void on_release(int x, int y)
{
    if (cap == CAP_BTN) {
        const bool hit = inside(x, y, btns[cap_id].x, btns[cap_id].y, btns[cap_id].w, btns[cap_id].h);
        pressed_btn = -1;
        ui_dirty = true;
        if (hit) btn_action(cap_id);
    } else if (cap == CAP_OVBTN) {
        const btn_t *b = &ovb[cap_id];
        const bool hit = inside(x, y, b->x, b->y, b->w, b->h);
        if (hit) { ov_action(b->id); if (ov == OV_NONE) full_redraw = true; else ui_dirty = true; }
        else ui_dirty = true;
    }
    cap = CAP_NONE;
}

/* ------------------------------------------------------------------------------------------ */
/* GUI task                                                                                   */
/* ------------------------------------------------------------------------------------------ */

static void redraw_static(void)
{
    fill_rect(0, 0, LCD_W, LCD_H, C_BG);
    fill_rect(0, 0, LCD_W, HDR_H, C_PANEL);
    draw_axis(true);
    draw_controls();
    idle_key = -2;             /* force the spectrum area to be repainted */
}

static void gui_task(void *arg)
{
    uint8_t row[SPEC_BINS];
    int64_t last_hdr = 0, last_row = 0, last_frame = 0;
    bool prev_down = false;
    int lx = 0, ly = 0;
    bool plot_dirty = false;
    uint32_t last_center = 0, last_span = 0;
    rsp1_status_t st;

    redraw_static();
    flush_dirty();

    while (1) {
        const int64_t now = esp_timer_get_time();

        /* touch */
        int x, y;
        const bool down = board_touch(&x, &y);
        if (down && !prev_down) on_press(x, y);
        else if (down && prev_down) on_move(x, y);
        else if (!down && prev_down) on_release(lx, ly);
        prev_down = down; lx = x; ly = y;

        rsp1_get_status(&st);

        /* spectrum rows */
        int nrows = 0;
        while (spec_read_row(row, 0) == SPEC_BINS) {
            wf_head = (wf_head + 1) % WF_H;
            memcpy(wf_hist + (size_t)wf_head * SPEC_BINS, row, SPEC_BINS);
            update_floor(row);
            for (int i = 0; i < SPEC_BINS; i++) sm[i] += ((float)row[i] - sm[i]) * 0.5f;
            nrows++;
        }
        if (nrows) { last_row = now; plot_dirty = true; }
        const bool live = st.streaming && (now - last_row) < 1500000;

        if (full_redraw) {
            full_redraw = false;
            redraw_static();
            hdr_dirty = true;
            plot_dirty = true;
            last_center = 0;
            if (ov != OV_NONE) ui_dirty = true;
        }

        if (last_center != cfg.center || last_span != SPAN_HZ[cfg.span_idx]) {
            last_center = cfg.center; last_span = SPAN_HZ[cfg.span_idx];
            draw_axis(false);
            plot_dirty = true;
        }

        if (ov == OV_NONE) {
            if (ui_dirty) { draw_controls(); ui_dirty = false; }
            if (now - last_hdr > 100000 || hdr_dirty) { draw_header(&st); last_hdr = now; hdr_dirty = false; }
            if (live) {
                if (plot_dirty && now - last_frame > 33000) {
                    draw_spectrum();
                    draw_waterfall();
                    draw_markers();
                    plot_dirty = false;
                    last_frame = now;
                    idle_key = -1;
                }
            } else {
                const int key = st.present ? (s_want_run ? 1 : 2) : 3;
                if (idle_key != key) {
                    draw_idle_message(key == 1 ? "Starting..." : (key == 2 ? "Stopped - press START" : "No RSP1 found"),
                                      key == 3 ? "Connect the RSP1 to the USB-HS (OTG) port - it must be powered externally" : "Tap START to begin receiving");
                    idle_key = key;
                    memset(wf_hist, 0, (size_t)WF_H * SPEC_BINS);
                    plot_dirty = false;
                }
            }
        } else {
            static ov_t shown = OV_NONE;
            static char shown_kp[16];
            if (shown != ov || strcmp(shown_kp, kp) != 0 || ui_dirty) {
                ov_draw();
                shown = ov; snprintf(shown_kp, sizeof shown_kp, "%s", kp);
                ui_dirty = false;
            }
        }
        flush_dirty();

        /* persist settings 1.5 s after the last change */
        if (s_cfg_changed_us && now - s_cfg_changed_us > 1500000) {
            s_cfg_changed_us = 0;
            cfg_save();
        }
        vTaskDelay(pdMS_TO_TICKS(8));
    }
}

void gui_start(void)
{
    cfg_load();
    fb = board_fb();
    wf_hist = heap_caps_calloc(WF_H, SPEC_BINS, MALLOC_CAP_SPIRAM);
    if (!wf_hist) wf_hist = calloc(WF_H, SPEC_BINS);
    cmap_init();
    ui_layout();
    board_backlight(cfg.bright);
    demod_set_mode((demod_mode_t)cfg.mode);
    demod_set_volume(cfg.volume);
    demod_set_squelch(cfg.squelch);
    demod_set_deemph_us(cfg.deemph50 ? 50 : 75);
    demod_set_mute(cfg.mute);
    s_want_run = cfg.autostart;
    s_ctlq = xQueueCreate(16, sizeof(ctl_cmd_t));
    xTaskCreatePinnedToCore(ctl_task, "sdr_ctl", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(gui_task, "gui", 8192, NULL, 4, NULL, 0);
}

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include <stdatomic.h>
#include "render.h"
#include "gfx.h"
#include "uvc_host.h"
#include "palettes.h"

static const char *TAG = "render";
extern volatile int g_dbg[8];

volatile bool g_render_pause;
view_t g_view = { .pal = 1, .agc = true, .overlay = true, .hist_mode = 1, .span = 1000, .off = 7000 };

#define NBINS 16384
#define CLIP_PERMILLE 5          /* 0.5 % off each tail, same as cam_viewer.py */

static uint16_t *hist;           /* internal RAM; 16 bit bins: at most 240 rows x 214 samples < 65536 */
static uint16_t *lut;            /* final 14 bit -> RGB565 */
static uint8_t  *idxarr;         /* 14 bit -> 0..255 window position */
static uint16_t *rowbuf, *outrow;
static uint16_t *acc;            /* temporal filter state (value << 2) */
static uint16_t *frz;            /* frozen frame */
static uint16_t *snap, *snap_lut;
static uint16_t xmap[VID_W];
static int xmap_w;
static int acc_w, acc_h;
static float lo_s, hi_s;         /* smoothed AGC window */
static bool lo_valid;
static rinfo_t info;
static volatile bool snap_req, snap_rdy, frz_have, frz_req;
static int snap_w, snap_h;
static portMUX_TYPE info_mux = portMUX_INITIALIZER_UNLOCKED;

void render_get_info(rinfo_t *ri)
{
    taskENTER_CRITICAL(&info_mux);
    *ri = info;
    taskEXIT_CRITICAL(&info_mux);
}

void render_reset_filter(void) { acc_w = 0; lo_valid = false; }
static SemaphoreHandle_t snap_mx;
/* ---- stream taps: the converted RGB565 rows are also written to buffers owned by the web JPEG encoder ---- */
static uint16_t *sb[3];
static volatile bool s_on;
static volatile int s_done = -1, s_hold = -1;
static volatile uint32_t s_seq;
static int s_w, s_h;
void render_stream_set_buffers(uint16_t *b0, uint16_t *b1, uint16_t *b2) { sb[0] = b0; sb[1] = b1; sb[2] = b2; }
void render_stream_enable(bool on) { s_on = on; }
bool render_stream_get(uint16_t **buf, int *w, int *h, uint32_t *seq, int *idx)
{
    int i = s_done;
    if (i < 0) return false;
    s_hold = i; *idx = i; *buf = sb[i]; *w = s_w; *h = s_h; *seq = s_seq;
    return true;
}
void render_stream_release(void) { s_hold = -1; }

void render_request_snapshot(void) { snap_req = true; }
bool render_snapshot_acquire(int ms)
{
    if (!snap_mx || xSemaphoreTake(snap_mx, pdMS_TO_TICKS(ms)) != pdTRUE) return false;
    snap_rdy = false; snap_req = true;
    for (int t = 0; t < ms && !snap_rdy; t++) vTaskDelay(1);
    if (!snap_rdy) { snap_req = false; xSemaphoreGive(snap_mx); return false; }
    return true;
}
void render_snapshot_release(void) { snap_rdy = false; if (snap_mx) xSemaphoreGive(snap_mx); }
bool render_snapshot_ready(void) { return snap_rdy; }
void render_snapshot_done(void) { snap_rdy = false; }
void render_snapshot_get(const uint16_t **raw, const uint16_t **l, int *w, int *h)
{
    *raw = snap; *l = snap_lut; *w = snap_w; *h = snap_h;
}

/* ------------------------------------------------------------------------------------------ */
/* overlay helpers                                                                            */
/* ------------------------------------------------------------------------------------------ */
static void cross(int x, int y, uint16_t col)
{
    gfx_fill(x - 9, y - 1, 19, 3, C_BLACK); gfx_fill(x - 1, y - 9, 3, 19, C_BLACK);
    gfx_fill(x - 8, y, 17, 1, col);         gfx_fill(x, y - 8, 1, 17, col);
}

static void label(int x, int y, const char *t)
{
    int w = gfx_text_w(t, 1) + 4;
    if (x + w > VID_W - 24) x = VID_W - 24 - w;
    if (x < 0) x = 0;
    if (y < 24) y = 24;
    if (y > VID_H - 20) y = VID_H - 20;
    gfx_fill(x, y, w, 20, C_BLACK);
    gfx_text(x + 2, y + 1, t, C_WHITE, -1, 1);
}

static void draw_hist(const view_t *v, int lo, int hi)
{
    const int hh = 90, y0 = VID_H - hh, bins = 128;
    int a, b;
    if (v->hist_mode == 0) { a = 0; b = info.thermal ? 16383 : 255; }
    else if (v->hist_mode == 1) { a = info.vmin; b = info.vmax; }
    else { a = lo; b = hi; }
    if (b <= a) b = a + 1;
    if (b > NBINS - 1) b = NBINS - 1;
    if (a < 0) a = 0;
    static uint32_t hb[128];
    memset(hb, 0, sizeof hb);
    for (int i = a; i <= b; i++) {
        int k = (int)((int64_t)(i - a) * bins / (b - a + 1));
        hb[k] += hist ? hist[i] : 0;
    }
    uint32_t pk = 1;
    for (int i = 0; i < bins; i++) if (hb[i] > pk) pk = hb[i];
    float lpk = logf((float)pk + 1.0f);
    gfx_darken(0, y0, VID_W, hh);
    for (int i = 0; i < bins; i++) {
        int bh = (int)(logf((float)hb[i] + 1.0f) / lpk * (hh - 4));
        if (bh > 0) gfx_fill(i * VID_W / bins, VID_H - 2 - bh, VID_W / bins, bh, RGB565(230, 230, 230));
    }
    /* mark the display window */
    for (int pass = 0; pass < 2; pass++) {
        int val = pass ? hi : lo;
        if (val >= a && val <= b) gfx_vline((int)((int64_t)(val - a) * (VID_W - 1) / (b - a)), y0, hh, RGB565(255, 163, 77));
    }
    char t[48];
    snprintf(t, sizeof t, "%d-%d  win %d-%d", a, b, lo, hi);
    gfx_text(4, y0 + 1, t, C_WHITE, -1, 1);
}

static void draw_overlay(const view_t *v, int w, int h, int mxx, int mxy, int mnx, int mny, int vmx, int vmn, bool frozen)
{
    char t[96];
    /* status line */
    uvc_stats_t st;
    uvc_get_stats(&st);
    snprintf(t, sizeof t, "%s %s  %dx%d  %.0f fps%s", pal_name[v->pal], info.thermal ? "14bit" : "8bit", w, h, st.fps, frozen ? "  FROZEN" : "");
    gfx_fill(0, 0, gfx_text_w(t, 1) + 8, 22, C_BLACK);
    gfx_text(4, 2, t, frozen ? C_ACCENT : C_WHITE, -1, 1);
    if (!v->debug) return;
    char d[80], d2[48];
    uvc_debug(d, sizeof d);
    snprintf(d2, sizeof d2, "gui b%d s%d dn%d %d,%d", g_dbg[0], g_dbg[1], g_dbg[3], g_dbg[4], g_dbg[5]);
    gfx_fill(0, 22, 420, 40, C_BLACK);
    gfx_text(4, 24, d, C_ACCENT, -1, 1);
    gfx_text(4, 42, d2, C_ACCENT, -1, 1);
    /* centre crosshair + value */
    gfx_fill(VID_W / 2 - 14, VID_H / 2, 29, 1, C_WHITE);
    gfx_fill(VID_W / 2, VID_H / 2 - 14, 1, 29, C_WHITE);
    snprintf(t, sizeof t, "%d", info.centre);
    label(VID_W / 2 + 8, VID_H / 2 + 8, t);
    /* hot / cold */
    int hx = mxx * VID_W / w + VID_W / (2 * w), hy = mxy * VID_H / h + VID_H / (2 * h);
    int cx = mnx * VID_W / w + VID_W / (2 * w), cy = mny * VID_H / h + VID_H / (2 * h);
    cross(hx, hy, RGB565(255, 60, 60));
    snprintf(t, sizeof t, "H %d", vmx);
    label(hx + 10, hy - 24, t);
    cross(cx, cy, RGB565(90, 170, 255));
    snprintf(t, sizeof t, "C %d", vmn);
    label(cx + 10, cy + 6, t);
    /* scale bar */
    const int bx = VID_W - 20, by0 = 40, bh = VID_H - 80 - (v->show_hist ? 90 : 0);
    const uint16_t *pal = pal_tab[v->pal];
    for (int y = 0; y < bh; y++) {
        int i = 255 - y * 255 / (bh - 1);
        if (v->invert) i = 255 - i;
        gfx_fill(bx, by0 + y, 14, 1, pal[i]);
    }
    gfx_frame(bx - 1, by0 - 1, 16, bh + 2, C_BLACK);
    snprintf(t, sizeof t, "%d", info.hi); label(bx - gfx_text_w(t, 1) - 6, by0 - 12, t);
    snprintf(t, sizeof t, "%d", info.lo); label(bx - gfx_text_w(t, 1) - 6, by0 + bh - 8, t);
}

static void draw_message(const char *l1, const char *l2)
{
    gfx_wait_back();
    gfx_fill(0, 0, VID_W, VID_H, C_BG);
    gfx_text_c(0, VID_H / 2 - 30, VID_W, 24, l1, C_TEXT, -1, 2);
    gfx_text_c(0, VID_H / 2 + 14, VID_W, 20, l2, C_DIM, -1, 1);
    gfx_flush(0, VID_H);
}

/* ------------------------------------------------------------------------------------------ */
/* the frame pipeline                                                                         */
/* ------------------------------------------------------------------------------------------ */
static void build_xmap(int w)
{
    for (int x = 0; x < VID_W; x++) xmap[x] = (uint16_t)(x * w / VID_W);
    xmap_w = w;
}

/* raw: frame as received; returns after the video area is in the frame buffer and flushed. */
float g_stg[5], g_stg2[2];
typedef struct { int bmx, bmn, mxx, mxy, mnx, mny; } trk_t;
typedef struct { const uint16_t *src; int w, h, sh; const uint16_t *lut; uint16_t *fb, *sbuf; bool fast; atomic_int *next; uint16_t *outrow, *rowbuf; bool track; int thi, tlo; trk_t *tr; } p2_t;
static p2_t p2_job;
static TaskHandle_t p2_h, p2_waiter;
static uint16_t *outrow2, *rowbuf2;

#define P2_CHUNK 20
static void pass2_rows(const p2_t *a)
{
  trk_t *t = a->tr;
  for (;;) {
    int ys = atomic_fetch_add(a->next, P2_CHUNK);
    if (ys >= VID_H) break;
    int ye = ys + P2_CHUNK < VID_H ? ys + P2_CHUNK : VID_H;
    int last_sy = -1;
    for (int y = ys; y < ye; y++) {
        int sy = y * a->h / VID_H;
        if (sy != last_sy) {
            const uint16_t *p = a->src + (size_t)sy * a->w;
            uint16_t *srow = a->sbuf ? a->sbuf + (size_t)sy * a->w : NULL;
            const uint16_t *lut = a->lut;
            const int sh = a->sh;
            if (a->fast) {
                /* 640 -> 800 is exactly 4 -> 5 pixels (source index pattern 0,0,1,2,3), two pixels per 32-bit load */
                const uint32_t *q = (const uint32_t *)p;
                uint16_t *o = a->outrow;
                for (int g = 0; g < 160; g++, o += 5) {
                    uint32_t x0 = q[2 * g], x1 = q[2 * g + 1];
                    const int v0 = ((x0 & 0xFFFF) >> sh) & 0x3FFF, v1 = ((x0 >> 16) >> sh) & 0x3FFF;
                    const int v2 = ((x1 & 0xFFFF) >> sh) & 0x3FFF, v3 = ((x1 >> 16) >> sh) & 0x3FFF;
                    uint16_t c0 = lut[v0], c1 = lut[v1], c2 = lut[v2], c3 = lut[v3];
                    if (a->track) {
                        const int vv[4] = { v0, v1, v2, v3 };
                        for (int k = 0; k < 4; k++) {
                            const int val = vv[k];
                            if (val > t->bmx && val <= a->thi) { t->bmx = val; t->mxx = 4 * g + k; t->mxy = sy; }
                            if (val < t->bmn && val >= a->tlo) { t->bmn = val; t->mnx = 4 * g + k; t->mny = sy; }
                        }
                    }
                    o[0] = c0; o[1] = c0; o[2] = c1; o[3] = c2; o[4] = c3;
                    if (srow) { srow[4 * g] = c0; srow[4 * g + 1] = c1; srow[4 * g + 2] = c2; srow[4 * g + 3] = c3; }
                }
            } else {
                for (int x = 0; x < a->w; x++) {
                    const int val = (p[x] >> sh) & 0x3FFF;
                    a->rowbuf[x] = lut[val];
                    if (a->track) {
                        if (val > t->bmx && val <= a->thi) { t->bmx = val; t->mxx = x; t->mxy = sy; }
                        if (val < t->bmn && val >= a->tlo) { t->bmn = val; t->mnx = x; t->mny = sy; }
                    }
                }
                if (srow) memcpy(srow, a->rowbuf, (size_t)a->w * 2);
                for (int x = 0; x < VID_W; x++) a->outrow[x] = a->rowbuf[xmap[x]];
            }
            last_sy = sy;
        }
        memcpy(a->fb + (size_t)y * LCD_W, a->outrow, VID_W * 2);
    }
  }
}

static void p2_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        pass2_rows(&p2_job);
        xTaskNotifyGive(p2_waiter);
    }
}
   /* ms: prep(hist+lut) wait pass2 overlay flush */
static void render_frame(const uint16_t *raw, int w, int h, const view_t *v, bool is_frozen_copy)
{
    int64_t t0 = esp_timer_get_time();
    const uint16_t *src = raw;

    /* temporal filter (IIR on 14 bit with 2 fractional bits), skipped for a frozen copy */
    if (v->smooth && !is_frozen_copy) {
        const int k = v->smooth;                    /* alpha = 1/2, 1/4, 1/8 */
        const int n = w * h;
        if (acc_w != w || acc_h != h) {
            for (int i = 0; i < n; i++) acc[i] = (uint16_t)((raw[i] & 0x3FFF) << 2);
            acc_w = w; acc_h = h;
        } else {
            for (int i = 0; i < n; i++) {
                int a = acc[i];
                a += (((int)(raw[i] & 0x3FFF) << 2) - a) >> k;
                acc[i] = (uint16_t)a;
            }
        }
        src = acc;                                  /* values are value<<2: handled below */
    } else {
        acc_w = 0;
    }
    const int sh = (src == acc && !is_frozen_copy) ? 2 : 0;

    /* ---- pass 1: histogram over every second row ---- */
    memset(hist, 0, NBINS * sizeof(uint16_t));
    uint32_t cnt = 0;
    for (int y = 0; y < h; y += 4) {
        const uint16_t *p = src + (size_t)y * w;
        if (sh) for (int x = 0; x < w; x += 3) hist[p[x] >> 2]++;
        else    for (int x = 0; x < w; x += 3) hist[p[x] & 0x3FFF]++;
        cnt += (w + 2) / 3;
    }

    /* robust frame range + auto window */
    uint32_t clip = cnt * CLIP_PERMILLE / 1000, c = 0;
    int plo = 0, phi = NBINS - 1;
    for (int i = 0; i < NBINS; i++) { c += hist[i]; if (c > clip) { plo = i; break; } }
    c = 0;
    for (int i = NBINS - 1; i >= 0; i--) { c += hist[i]; if (c > clip) { phi = i; break; } }
    if (phi <= plo) phi = plo + 1;
    /* extreme-pixel thresholds for the hot/cold markers: 0.05 % tails (ignores dead pixels) */
    clip = cnt / 2000; c = 0;
    int tlo = 0, thi = NBINS - 1;
    for (int i = 0; i < NBINS; i++) { c += hist[i]; if (c > clip) { tlo = i; break; } }
    c = 0;
    for (int i = NBINS - 1; i >= 0; i--) { c += hist[i]; if (c > clip) { thi = i; break; } }

    int lo, hi;
    if (v->agc) {
        if (!lo_valid || fabsf(plo - lo_s) > 2048 || fabsf(phi - hi_s) > 2048) { lo_s = plo; hi_s = phi; lo_valid = true; }
        else { lo_s += (plo - lo_s) * 0.25f; hi_s += (phi - hi_s) * 0.25f; }
        lo = (int)lo_s; hi = (int)hi_s;
    } else {
        lo = v->off; hi = v->off + (v->span < 2 ? 2 : v->span);
        lo_valid = false;
    }
    if (lo < 0) lo = 0;
    if (hi > NBINS - 1) hi = NBINS - 1;
    if (hi <= lo) hi = lo + 1;

    /* ---- window -> 0..255 index per code, enhancement, palette LUT ---- */
    const uint32_t inv = (255u << 16) / (uint32_t)(hi - lo);
    for (int i = 0; i < NBINS; i++) {
        int k;
        if (i <= lo) k = 0;
        else if (i >= hi) k = 255;
        else k = (int)(((uint32_t)(i - lo) * inv) >> 16);
        idxarr[i] = (uint8_t)k;
    }
    uint8_t eq[256];
    if (v->enhance) {
        uint32_t h256[256] = {0};
        uint32_t total = 0;
        for (int i = 0; i < NBINS; i++) { h256[idxarr[i]] += hist[i]; total += hist[i]; }
        if (v->enhance == 2) {                                    /* plateau: clip tall bins (global CLAHE-ish) */
            uint32_t plateau = total / 256 * 3 / 2 + 1;
            total = 0;
            for (int i = 0; i < 256; i++) { if (h256[i] > plateau) h256[i] = plateau; total += h256[i]; }
        }
        uint32_t cdf = 0, cmin = 0;
        for (int i = 0; i < 256; i++) if (h256[i]) { cmin = h256[i]; break; }
        for (int i = 0; i < 256; i++) {
            cdf += h256[i];
            eq[i] = total > cmin ? (uint8_t)(((cdf > cmin ? cdf - cmin : 0) * 255u) / (total - cmin)) : (uint8_t)i;
        }
    } else {
        for (int i = 0; i < 256; i++) eq[i] = (uint8_t)i;
    }
    const uint16_t *pal = pal_tab[v->pal];
    uint16_t pl[256];
    for (int i = 0; i < 256; i++) pl[i] = pal[v->invert ? 255 - eq[i] : eq[i]];
    for (int i = 0; i < NBINS; i++) lut[i] = pl[idxarr[i]];

    /* ---- pass 2: convert + scale into the frame buffer ---- */
    int64_t ta = esp_timer_get_time();
    gfx_wait_back();                                 /* overlaps the vsync wait with the histogram / LUT work above */
    int64_t tb = esp_timer_get_time();
    if (xmap_w != w) build_xmap(w);
    uint16_t *fb = gfx_fb();
    uint16_t *sbuf = NULL; int sidx = -1;
    if (s_on && sb[0]) { for (sidx = 0; sidx < 3 && (sidx == s_done || sidx == s_hold); sidx++) {} sbuf = sidx < 3 ? sb[sidx] : NULL; }
    int last_sy = -1;
    int bmx = -1, bmn = 0x7FFF, mxx = 0, mxy = 0, mnx = 0, mny = 0;
    const bool fast = (w == 640 && h == 480 && VID_W == 800 && VID_H == 600);
    /* the row conversion is bound by PSRAM latency, not by the CPU: two cores (render task + helper) each do half the rows */
    static atomic_int next_row;
    atomic_store(&next_row, 0);
    trk_t ta_ = { -1, 0x7FFF, 0, 0, 0, 0 }, tb_ = { -1, 0x7FFF, 0, 0, 0, 0 };
    p2_t ja = { src, w, h, sh, lut, fb, sbuf, fast, &next_row, outrow, rowbuf, v->overlay, thi, tlo, &ta_ };
    p2_job = (p2_t){ src, w, h, sh, lut, fb, sbuf, fast, &next_row, outrow2, rowbuf2, v->overlay, thi, tlo, &tb_ };
    int64_t tp0 = esp_timer_get_time();
    xTaskNotifyGive(p2_h);
    int64_t tp1 = esp_timer_get_time();
    pass2_rows(&ja);
    int64_t tp2 = esp_timer_get_time();
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    int64_t tp3 = esp_timer_get_time();
    { const trk_t *tt[2] = { &ta_, &tb_ };
      for (int i = 0; i < 2; i++) {
          if (tt[i]->bmx > bmx) { bmx = tt[i]->bmx; mxx = tt[i]->mxx; mxy = tt[i]->mxy; }
          if (tt[i]->bmn < bmn) { bmn = tt[i]->bmn; mnx = tt[i]->mnx; mny = tt[i]->mny; }
      } }
    g_stg2[0] = (tp1 - tp0) / 1000.0f + 1000 * ((tp2 - tp1) / 1000); g_stg2[1] = (tp3 - tp2) / 1000.0f;

    /* centre 5x5 mean */
    int cs = 0;
    for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++) {
            uint16_t q = src[(size_t)(h / 2 + dy) * w + w / 2 + dx];
            cs += sh ? (q >> 2) : (q & 0x3FFF);
        }
    cs /= 25;

    if (sbuf) { s_w = w; s_h = h; s_done = sidx; s_seq++; }

    taskENTER_CRITICAL(&info_mux);
    info.lo = lo; info.hi = hi; info.vmin = plo; info.vmax = phi; info.centre = cs;
    info.thermal = phi > 255; info.w = w; info.h = h; info.frozen = is_frozen_copy;
    taskEXIT_CRITICAL(&info_mux);

    int64_t tc = esp_timer_get_time();
    if (v->overlay) draw_overlay(v, w, h, mxx, mxy, mnx, mny, bmx, bmn, is_frozen_copy);
    if (v->show_hist) draw_hist(v, lo, hi);
    int64_t td = esp_timer_get_time();
    gfx_flush(0, VID_H);
    int64_t te = esp_timer_get_time();
    g_stg[0] = (ta - t0) / 1000.0f; g_stg[1] = (tb - ta) / 1000.0f; g_stg[2] = (tc - tb) / 1000.0f; g_stg[3] = (td - tc) / 1000.0f; g_stg[4] = (te - td) / 1000.0f;

    /* snapshot / freeze requests are served from the frame we just drew */
    if (snap_req && !snap_rdy) {
        memcpy(snap, raw, (size_t)w * h * 2);
        memcpy(snap_lut, lut, NBINS * 2);
        snap_w = w; snap_h = h;
        snap_req = false; snap_rdy = true;
    }
    if (v->freeze && !frz_have && !is_frozen_copy) {
        memcpy(frz, raw, (size_t)w * h * 2);   /* frozen copy is re-windowed without the filter */
        frz_have = true;
        info.frozen = true;
    }
    info.render_ms = (esp_timer_get_time() - t0) / 1000.0f;
}

/* ------------------------------------------------------------------------------------------ */
static void render_task(void *arg)
{
    gfx_set_render_task();
    p2_waiter = xTaskGetCurrentTaskHandle();
    int64_t last_msg = 0;
    int msg_key = -1;
    int fz_w = 0, fz_h = 0;
    for (;;) {
        if (g_render_pause) { vTaskDelay(pdMS_TO_TICKS(30)); continue; }
        view_t v = g_view;
        if (v.freeze && frz_have) {
            render_frame(frz, fz_w, fz_h, &v, true);
            vTaskDelay(pdMS_TO_TICKS(120));
            continue;
        }
        if (!v.freeze) frz_have = false;

        int w, h;
        uint32_t seq;
        const uint16_t *raw = uvc_frame_acquire(&w, &h, &seq, pdMS_TO_TICKS(100));
        if (!raw) {
            int64_t now = esp_timer_get_time();
            uvc_state_t st = uvc_state();
            int key = (int)st;
            if (now - last_msg > 400000 && (st != UVC_STREAMING || msg_key != key)) {
                const char *l1 = "No camera", *l2 = "Connect the thermal bridge to the USB-HS (OTG) port";
                if (st == UVC_CONNECTING) { l1 = "Connecting..."; l2 = "Negotiating the UVC stream"; }
                else if (st == UVC_STREAMING) { l1 = "Waiting for frames..."; l2 = "Stream is committed but no complete frame yet"; }
                else if (st == UVC_STALLED) { l1 = "Stream stalled"; l2 = "No frames for 2.5 s - restarting the stream"; }
                else if (st == UVC_ERROR) { l1 = "USB error"; l2 = "The device has no usable bulk Y16 video interface"; }
                draw_message(l1, l2);
                last_msg = now; msg_key = key;
            }
            continue;
        }
        msg_key = -1;
        if (v.freeze && !frz_have) { fz_w = w; fz_h = h; }
        render_frame(raw, w, h, &v, false);
        uvc_frame_release();
    }
}

esp_err_t render_init(void)
{
    hist = heap_caps_malloc(NBINS * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    lut = heap_caps_malloc(NBINS * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    snap_mx = xSemaphoreCreateMutex();
    idxarr = heap_caps_malloc(NBINS, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    rowbuf = heap_caps_malloc(FRAME_MAX_W * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    outrow = heap_caps_malloc(VID_W * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    outrow2 = heap_caps_malloc(VID_W * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    rowbuf2 = heap_caps_malloc(FRAME_MAX_W * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    xTaskCreatePinnedToCore(p2_task, "p2", 3072, NULL, 8, &p2_h, 0);
    acc = heap_caps_aligned_alloc(64, FRAME_MAX_PIX * 2, MALLOC_CAP_SPIRAM);
    frz = heap_caps_aligned_alloc(64, FRAME_MAX_PIX * 2, MALLOC_CAP_SPIRAM);
    snap = heap_caps_aligned_alloc(64, FRAME_MAX_PIX * 2, MALLOC_CAP_SPIRAM);
    snap_lut = heap_caps_malloc(NBINS * 2, MALLOC_CAP_SPIRAM);
    if (!outrow2 || !rowbuf2 || !hist || !lut || !idxarr || !rowbuf || !outrow || !acc || !frz || !snap || !snap_lut) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "buffers ok, internal free %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    xTaskCreatePinnedToCore(render_task, "render", 6144, NULL, 6, NULL, 1);
    return ESP_OK;
}

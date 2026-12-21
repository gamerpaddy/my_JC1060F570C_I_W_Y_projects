/*
 * Dashboard pages, redrawn about 33 times a second.
 *
 * The panel has three frame buffers, and repainting all of 1024x600 takes longer than a frame, so every page is drawn
 * in three layers, each tracked per buffer:
 *   full  - background, cards, titles: after a tap, a page change, a network change, a pop-up ...
 *   slow  - names, lists, volumes, process tables: when the PC refreshes them (once a second)
 *   fast  - gauges, bars, graphs, live numbers: every frame, each clearing only its own small rectangle
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "nvs.h"
#include "ui.h"
#include "data.h"

static const char *TAG = "ui";

typedef enum { PG_OVERVIEW, PG_CPU, PG_GPU, PG_DISKS, PG_USB, PG_SYSTEM, PG_SETUP, PG_COUNT } page_t;
static const char *const TAB_NAME[PG_COUNT] = { "Overview", "CPU", "GPU", "Disks", "USB", "System", "Setup" };

enum { ID_TAB = 1, ID_USB_DEV_MORE = 100, ID_USB_NEWER, ID_USB_OLDER, ID_GO_CPU, ID_GO_GPU, ID_GO_DISKS, ID_GO_USB, ID_GO_SYS,
       ID_BL_DOWN = 900, ID_BL_UP = 901 };

enum { LEFT, RIGHT, CENTER };

typedef struct { int16_t x, y, w, h; int id; } hot_t;
static hot_t s_hot[96];
static int s_nhot;
static page_t s_page = PG_OVERVIEW;
static pcdata_t *d;                                     /* private copy of the latest snapshot */
static net_status_t s_net;
static int s_bright = 80;
static int s_dev_page, s_hist_page;
static uint32_t s_layout = 1;                           /* bumps when everything has to be repainted */
static bool s_need = true;                              /* something to show */
static bool s_online;
static int64_t s_toast_until;
static QueueHandle_t s_taps;
static volatile bool s_shot;

/* ---- shared widgets ---- */
void ui_hot(int x, int y, int w, int h, int id)
{
    if (s_nhot < (int)(sizeof s_hot / sizeof s_hot[0])) s_hot[s_nhot++] = (hot_t){ x, y, w, h, id };
}

void ui_button(int x, int y, int w, int h, const char *label, uint16_t bg, int id)
{
    gfx_round(x, y, w, h, 8, bg);
    const font_t *f = h >= 56 ? &F_L : &F_M;
    if (gfx_text_w(f, label) > w - 8) f = &F_M;
    gfx_text_c(x + w / 2, y + (h - f->line_h) / 2, f, label, C_TEXT);
    ui_hot(x, y, w, h, id);
}

void ui_card(int x, int y, int w, int h, const char *title, uint16_t accent)
{
    gfx_round(x, y, w, h, 12, C_CARD);
    if (title) {
        gfx_round(x + 12, y + 13, 5, 20, 2, accent);
        gfx_text_fit(x + 26, y + 8, w - 40, &F_M, title, C_TEXT);
    }
}

void ui_redraw(void) { s_layout++; s_need = true; }

/* a text that changes: clear its box, then write it */
static void field(int x, int y, int w, const font_t *f, const char *s, uint16_t col, uint16_t bg, int align)
{
    gfx_fill(x, y, w, f->line_h, bg);
    if (align == RIGHT) gfx_text_r(x + w, y, f, s, col);
    else if (align == CENTER) gfx_text_c(x + w / 2, y, f, s, col);
    else gfx_text_fit(x, y, w, f, s, col);
}

/* a bar that changes */
static void meter(int x, int y, int w, int h, float frac, uint16_t col, uint16_t bg)
{
    gfx_fill(x, y, w, h, bg);
    gfx_bar(x, y, w, h, frac, col, C_TRACK);
}

/* ---- formatting ---- */
static const char *rate(char *b, size_t n, float bps)
{
    if (bps >= 1e9f) snprintf(b, n, "%.2f GB/s", bps / 1e9f);
    else if (bps >= 1e6f) snprintf(b, n, "%.1f MB/s", bps / 1e6f);
    else snprintf(b, n, "%.0f KB/s", bps / 1e3f);
    return b;
}

static const char *size_gb(char *b, size_t n, float gb)
{
    if (gb >= 1000) snprintf(b, n, "%.2f TB", gb / 1000);
    else snprintf(b, n, gb >= 100 ? "%.0f GB" : "%.1f GB", gb);
    return b;
}

static uint16_t load_color(float pct, uint16_t normal) { return pct >= 90 ? C_RED : pct >= 75 ? C_AMBER : normal; }
static uint16_t temp_color(int t) { return t >= 85 ? C_RED : t >= 70 ? C_AMBER : C_DIM; }
static float last(const float *h) { return d->hn ? h[d->hn - 1] : 0; }

static float hist_max(const float *a, const float *b, int n, float floor)
{
    float m = floor;
    for (int i = 0; i < n; i++) { if (a[i] > m) m = a[i]; if (b && b[i] > m) m = b[i]; }
    return m;
}

static void graph(int x, int y, int w, int h, const float *v, float max, uint16_t col, int bg)
{
    gfx_graph(x, y, w, h, v, d->hn, HIST, max, col, bg);
}

/* ---- top bar ---- */
static void draw_top(bool full, bool slow)
{
    if (full) {
        gfx_fill(0, 0, LCD_W, 52, C_BAR);
        const char *host = d->valid ? d->host : "PC monitor";
        bool wide = gfx_text_w(&F_M, host) > 170;       /* long computer names get the small font */
        gfx_text_fit(12, wide ? 15 : 11, 172, wide ? &F_S : &F_M, host, C_TEXT);
        for (int i = 0; i < PG_COUNT; i++) {
            int x = 188 + i * 106;
            if (i == (int)s_page) gfx_round(x, 6, 102, 40, 8, C_BTN_ON);
            gfx_text_c(x + 51, 11, &F_M, TAB_NAME[i], i == (int)s_page ? C_TEXT : C_DIM);
            ui_hot(x, 0, 106, 52, ID_TAB + i);
        }
        gfx_round(942, 12, 11, 11, 5, s_online ? C_GREEN : C_RED);
    }
    if (slow && d->valid) {                             /* clock with the date under it, both from the PC */
        field(958, 1, 58, &F_M, d->clock, s_online ? C_TEXT : C_DIM, C_BAR, RIGHT);
        field(930, 27, 86, &F_S, d->date, C_DIM, C_BAR, RIGHT);
    }
}

/* ---- overview ---- */
static void gauge(int x, float pct, uint16_t accent, const char *sub, const float *hist)
{
    char b[16];
    gfx_fill(x + 94, 166, 140, 52, C_CARD);             /* the number inside the ring */
    gfx_ring(x + 164, 190, 80, 66, pct / 100.0f, load_color(pct, accent), C_TRACK, C_CARD);
    snprintf(b, sizeof b, "%.0f%%", pct);
    gfx_text_c(x + 164, 190 - F_XL.line_h / 2 - 2, &F_XL, b, C_TEXT);
    field(x + 10, 263, 308, &F_S, sub, C_DIM, C_CARD, CENTER);
    graph(x + 14, 292, 300, 56, hist, 100, accent, C_CARD);
}

static void draw_overview(bool full, bool slow)
{
    char a[64], b[64], c[64];
    if (full) {
        ui_card(8, 60, 328, 300, "CPU", C_CPU);
        ui_card(348, 60, 328, 300, "GPU", C_GPU);
        ui_card(688, 60, 328, 300, "RAM", C_RAM);
        ui_card(516, 526, 500, 66, NULL, C_CPU);
        ui_hot(8, 60, 328, 300, ID_GO_CPU);
        ui_hot(348, 60, 328, 300, ID_GO_GPU);
        ui_hot(688, 60, 328, 300, ID_GO_CPU);
        ui_hot(8, 368, 500, 224, ID_GO_DISKS);
        ui_hot(516, 368, 500, 150, ID_GO_USB);
        ui_hot(516, 526, 500, 66, ID_GO_SYS);
    }
    if (slow) {
        ui_card(8, 368, 500, 224, "Storage", C_DISK);
        for (int i = 0; i < d->nvol && i < 6; i++) {
            const vol_t *v = &d->vol[i];
            int y = 404 + i * 30;
            float pct = v->total > 0 ? 100 * v->used / v->total : 0;
            gfx_text(22, y, &F_M, v->letter, C_TEXT);
            gfx_text_fit(62, y + 3, 118, &F_S, v->label[0] ? v->label : "Local disk", C_DIM);
            gfx_bar(190, y + 10, 156, 10, pct / 100, load_color(pct, C_DISK), C_TRACK);
            snprintf(a, sizeof a, "%s free", size_gb(b, sizeof b, v->total - v->used));
            gfx_text_r(494, y + 3, &F_S, a, C_TEXT);
        }

        ui_card(516, 368, 500, 150, "USB activity", C_GPU);
        snprintf(a, sizeof a, "%d connected", d->nusb);
        gfx_text_r(1002, 378, &F_S, a, C_DIM);
        for (int i = 0; i < d->nev && i < 4; i++) {
            const usbev_t *e = &d->ev[i];
            int y = 404 + i * 27;
            bool in = e->kind == 'c';
            gfx_round(530, y + 4, 16, 16, 8, in ? C_GREEN : C_RED);
            gfx_fill(534, y + 11, 8, 2, C_CARD);
            if (in) gfx_fill(537, y + 8, 2, 8, C_CARD);
            gfx_text_fit(556, y, 330, &F_S, e->name, C_TEXT);
            gfx_text_r(1002, y, &F_S, e->when, C_DIM);
        }
        if (!d->nev) gfx_text(530, 410, &F_S, "Nothing plugged in or out yet", C_DIM);

        /* right-hand notes of the three gauges */
        a[0] = 0;
        if (d->cpu_temp >= 0) snprintf(a, sizeof a, "%d °C", d->cpu_temp);
        if (d->cpu_power >= 0) { size_t n = strlen(a); snprintf(a + n, sizeof a - n, "%s%d W", n ? "  ·  " : "", d->cpu_power); }
        if (!a[0]) snprintf(a, sizeof a, "%d processes", d->procs);
        field(130, 74, 192, &F_S, a, d->cpu_temp >= 0 ? temp_color(d->cpu_temp) : C_DIM, C_CARD, RIGHT);
        snprintf(a, sizeof a, "%.1f GB free", (d->ram_total - d->ram_used) / 1024.0f);
        field(810, 74, 192, &F_S, a, C_DIM, C_CARD, RIGHT);

        a[0] = 0;
        if (d->nnic) snprintf(a, sizeof a, "%s  ·  %s", d->nic[0].ip, d->nic[0].name);
        field(530, 564, 300, &F_S, a, C_DIM, C_CARD, LEFT);
    }

    /* every frame */
    a[0] = 0;
    if (d->has_gpu) snprintf(a, sizeof a, "%d °C  ·  %d W", d->gpu.temp, d->gpu.power);
    field(470, 74, 192, &F_S, a, temp_color(d->gpu.temp), C_CARD, RIGHT);

    snprintf(b, sizeof b, "%.2f GHz  ·  %d cores / %d threads", d->cpu_mhz / 1000.0f, d->cores, d->threads);
    gauge(8, d->cpu_load, C_CPU, b, d->h_cpu);
    if (d->has_gpu) snprintf(b, sizeof b, "VRAM %.1f / %.1f GB", d->gpu.mem / 1024.0f, d->gpu.memtot / 1024.0f);
    else snprintf(b, sizeof b, "no NVIDIA GPU data");
    gauge(348, d->has_gpu ? d->gpu.load : 0, C_GPU, b, d->h_gpu);
    snprintf(b, sizeof b, "%.1f / %.1f GB used", d->ram_used / 1024.0f, d->ram_total / 1024.0f);
    gauge(688, d->ram_total ? 100.0f * d->ram_used / d->ram_total : 0, C_RAM, b, d->h_ram);

    snprintf(a, sizeof a, "read %s   write %s", rate(b, sizeof b, last(d->h_rd)), rate(c, sizeof c, last(d->h_wr)));
    field(200, 378, 294, &F_S, a, C_DIM, C_CARD, RIGHT);

    snprintf(a, sizeof a, "↓ %s", rate(b, sizeof b, last(d->h_down)));
    field(530, 532, 146, &F_M, a, C_GREEN, C_CARD, LEFT);
    snprintf(a, sizeof a, "↑ %s", rate(b, sizeof b, last(d->h_up)));
    field(680, 532, 150, &F_M, a, C_CPU, C_CARD, LEFT);
    graph(850, 534, 152, 50, d->h_down, hist_max(d->h_down, NULL, d->hn, 1e5f), C_GREEN, C_CARD);
}

/* ---- CPU / memory ---- */
static void draw_cpu(bool full, bool slow)
{
    char a[96], b[32];
    if (full) {
        ui_card(8, 60, 1008, 214, NULL, C_CPU);
        gfx_round(20, 73, 5, 20, 2, C_CPU);
        ui_card(8, 282, 508, 100, NULL, C_CPU);
        gfx_text(22, 288, &F_S, "CPU load", C_DIM);
        ui_card(524, 282, 492, 100, NULL, C_RAM);
    }
    int n = d->ncore;
    int slot = n ? 976 / n : 0, w = slot > 40 ? 34 : slot - 5;
    if (w < 4) w = 4;
    int x0 = 24 + (976 - slot * n) / 2;
    if (slow) {
        field(34, 68, 560, &F_M, d->cpu_name, C_TEXT, C_CARD, LEFT);
        if (slot >= 26)
            for (int i = 0; i < n; i++) { snprintf(b, sizeof b, "%d", i); field(x0 + i * slot, 242, w, &F_S, b, C_DIM, C_CARD, CENTER); }

        ui_card(8, 390, 500, 202, "Top processes by CPU", C_CPU);
        for (int i = 0; i < d->ntc && i < 6; i++) {
            const proc_t *p = &d->topc[i];
            int y = 426 + i * 27;
            if (p->count > 1) snprintf(a, sizeof a, "%s  (%d)", p->name, p->count);
            else snprintf(a, sizeof a, "%s", p->name);
            gfx_text_fit(24, y, 270, &F_S, a, C_TEXT);
            gfx_bar(310, y + 8, 100, 8, p->cpu / 100, C_CPU, C_TRACK);
            snprintf(b, sizeof b, "%.1f %%", p->cpu);
            gfx_text_r(494, y, &F_S, b, C_TEXT);
        }
        ui_card(516, 390, 500, 202, "Top processes by memory", C_RAM);
        for (int i = 0; i < d->ntm && i < 6; i++) {
            const proc_t *p = &d->topm[i];
            int y = 426 + i * 27;
            if (p->count > 1) snprintf(a, sizeof a, "%s  (%d)", p->name, p->count);
            else snprintf(a, sizeof a, "%s", p->name);
            gfx_text_fit(532, y, 270, &F_S, a, C_TEXT);
            gfx_bar(818, y + 8, 100, 8, d->ram_total ? (float)p->mem / d->ram_total : 0, C_RAM, C_TRACK);
            if (p->mem >= 1024) snprintf(b, sizeof b, "%.1f GB", p->mem / 1024.0f);
            else snprintf(b, sizeof b, "%d MB", p->mem);
            gfx_text_r(1002, y, &F_S, b, C_TEXT);
        }
    }

    snprintf(a, sizeof a, "%d %%   ·   %.2f GHz", d->cpu_load, d->cpu_mhz / 1000.0f);
    if (d->cpu_temp >= 0) { size_t l = strlen(a); snprintf(a + l, sizeof a - l, "   ·   %d °C", d->cpu_temp); }
    if (d->cpu_power >= 0) { size_t l = strlen(a); snprintf(a + l, sizeof a - l, "   ·   %d W", d->cpu_power); }
    field(602, 74, 400, &F_S, a, C_TEXT, C_CARD, RIGHT);
    for (int i = 0; i < n; i++) {
        int x = x0 + i * slot, h = 130 * d->core[i] / 100;
        gfx_fill(x, 106, w, 130, C_CARD);
        gfx_round(x, 106, w, 130, 4, C_TRACK);
        if (h > 0) gfx_round(x, 236 - h, w, h, 4, load_color(d->core[i], C_CPU));
    }
    graph(22, 314, 480, 58, d->h_cpu, 100, C_CPU, C_CARD);
    snprintf(a, sizeof a, "Memory   %.1f / %.1f GB        swap %.1f / %.1f GB", d->ram_used / 1024.0f, d->ram_total / 1024.0f,
             d->swap_used / 1024.0f, d->swap_total / 1024.0f);
    field(538, 288, 466, &F_S, a, C_DIM, C_CARD, LEFT);
    graph(538, 314, 464, 58, d->h_ram, 100, C_RAM, C_CARD);
}

/* ---- GPU ---- */
#define TILE_X(i) (358 + ((i) % 3) * 218)
#define TILE_Y(i) (104 + ((i) / 3) * 88)

static void draw_gpu(bool full, bool slow)
{
    static const char *const LABEL[9] = { "Temperature", "Power draw / limit", "Fan", "Core clock", "Memory clock",
                                          "Video memory", "Video encoder", "Video decoder", "VRAM free" };
    char a[64];
    if (!d->has_gpu) {
        if (slow) {
            ui_card(8, 60, 1008, 532, "GPU", C_GPU);
            gfx_text_c(512, 300, &F_M, "No NVIDIA GPU data from the PC (nvml.dll not available)", C_DIM);
        }
        return;
    }
    if (full) {
        ui_card(8, 60, 328, 318, "Load", C_GPU);
        ui_card(344, 60, 672, 318, NULL, C_GPU);
        gfx_round(356, 73, 5, 20, 2, C_GPU);
        for (int i = 0; i < 9; i++) {
            gfx_round(TILE_X(i), TILE_Y(i), 208, 78, 10, C_CARD2);
            gfx_text(TILE_X(i) + 14, TILE_Y(i) + 6, &F_S, LABEL[i], C_DIM);
        }
        ui_card(8, 386, 328, 206, "Load %", C_GPU);
        ui_card(344, 386, 328, 206, "Temperature °C", C_AMBER);
        ui_card(680, 386, 336, 206, "Video memory %", C_RAM);
    }
    if (slow) {
        field(370, 68, 630, &F_M, d->gpu_name, C_TEXT, C_CARD, LEFT);
        snprintf(a, sizeof a, "driver %s", d->driver);
        field(20, 342, 304, &F_S, a, C_DIM, C_CARD, CENTER);
    }

    gfx_fill(102, 190, 140, 52, C_CARD);
    gfx_ring(172, 214, 100, 82, d->gpu.load / 100.0f, load_color(d->gpu.load, C_GPU), C_TRACK, C_CARD);
    snprintf(a, sizeof a, "%d%%", d->gpu.load);
    gfx_text_c(172, 214 - F_XL.line_h / 2 - 2, &F_XL, a, C_TEXT);

    for (int i = 0; i < 9; i++) {
        uint16_t col = C_TEXT;
        switch (i) {
        case 0: snprintf(a, sizeof a, "%d °C", d->gpu.temp); if (d->gpu.temp >= 70) col = temp_color(d->gpu.temp); break;
        case 1: snprintf(a, sizeof a, "%d / %d W", d->gpu.power, d->gpu.plimit); break;
        case 2: if (d->gpu.fan >= 0) snprintf(a, sizeof a, "%d %%", d->gpu.fan); else snprintf(a, sizeof a, "n/a"); break;
        case 3: snprintf(a, sizeof a, "%d MHz", d->gpu.clk); break;
        case 4: snprintf(a, sizeof a, "%d MHz", d->gpu.mclk); break;
        case 5: snprintf(a, sizeof a, "%.1f / %.0f GB", d->gpu.mem / 1024.0f, d->gpu.memtot / 1024.0f); break;
        case 6: snprintf(a, sizeof a, "%d %%", d->gpu.enc); break;
        case 7: snprintf(a, sizeof a, "%d %%", d->gpu.dec); break;
        default: snprintf(a, sizeof a, "%.1f GB", (d->gpu.memtot - d->gpu.mem) / 1024.0f); break;
        }
        field(TILE_X(i) + 14, TILE_Y(i) + 32, 188, &F_L, a, col, C_CARD2, LEFT);
    }
    graph(22, 428, 300, 150, d->h_gpu, 100, C_GPU, C_CARD);
    graph(358, 428, 300, 150, d->h_gtemp, 100, C_AMBER, C_CARD);
    graph(694, 428, 308, 150, d->h_vram, 100, C_RAM, C_CARD);
}

/* ---- disks ---- */
static void draw_disks(bool slow)
{
    char a[64], b[32], c[32];
    int n = d->ndisk, rh = n > 6 ? 488 / n : 82;
    if (slow) {
        ui_card(8, 60, 664, 532, "Drives", C_DISK);
        for (int i = 0; i < n; i++) {
            const disk_t *p = &d->disk[i];
            int y = 98 + i * rh;
            gfx_round(18, y, 644, rh - 5, 8, C_CARD2);
            gfx_text_fit(30, y + 3, 330, &F_M, p->model, C_TEXT);
            gfx_text_r(650, y + 3, &F_M, p->letters, C_DISK);
            snprintf(a, sizeof a, "%s  ·  %s", p->type, size_gb(b, sizeof b, p->size_gb));
            int w = gfx_text(30, y + 32, &F_S, a, C_DIM);
            gfx_text(30 + w + 14, y + 32, &F_S, p->health, !strcmp(p->health, "Healthy") ? C_GREEN : C_RED);
        }
        if (!n) gfx_text(30, 110, &F_S, "Waiting for drive information...", C_DIM);

        ui_card(680, 60, 336, 532, "Volumes", C_DISK);
        int nv = d->nvol, vh = nv > 7 ? 488 / nv : 68;
        for (int i = 0; i < nv; i++) {
            const vol_t *v = &d->vol[i];
            int y = 100 + i * vh;
            float pct = v->total > 0 ? 100 * v->used / v->total : 0;
            int w = gfx_text(694, y, &F_M, v->letter, C_TEXT);
            gfx_text_fit(704 + w, y + 3, 180, &F_S, v->label[0] ? v->label : v->removable ? "Removable" : "Local disk", C_DIM);
            snprintf(a, sizeof a, "%.0f %%", pct);
            gfx_text_r(1002, y + 3, &F_S, a, load_color(pct, C_TEXT));
            gfx_bar(694, y + 30, 308, 9, pct / 100, load_color(pct, C_DISK), C_TRACK);
            if (vh >= 60) {
                snprintf(a, sizeof a, "%s of %s", size_gb(b, sizeof b, v->used), size_gb(c, sizeof c, v->total));
                size_t l = strlen(a);
                snprintf(a + l, sizeof a - l, "  ·  %s free", size_gb(b, sizeof b, v->total - v->used));
                gfx_text(694, y + 42, &F_S, a, C_DIM);
            }
        }
    }

    for (int i = 0; i < n; i++) {                       /* every frame: rates and activity */
        const disk_t *p = &d->disk[i];
        int y = 98 + i * rh;
        snprintf(a, sizeof a, "R %s", rate(b, sizeof b, p->rd));
        field(430, y + 32, 110, &F_S, a, p->rd > 1e5f ? C_GREEN : C_DIM, C_CARD2, LEFT);
        snprintf(a, sizeof a, "W %s", rate(c, sizeof c, p->wr));
        field(544, y + 32, 114, &F_S, a, p->wr > 1e5f ? C_CPU : C_DIM, C_CARD2, LEFT);
        if (rh >= 70) {
            meter(30, y + 60, 300, 8, p->active / 100.0f, load_color(p->active, C_DISK), C_CARD2);
            snprintf(a, sizeof a, "%d %% busy", p->active);
            field(344, y + 52, 84, &F_S, a, C_DIM, C_CARD2, LEFT);
        }
    }
}

/* ---- USB ---- */
#define DEV_ROWS  17
#define HIST_ROWS 15

static void draw_usb(void)
{
    char a[64];
    snprintf(a, sizeof a, "Connected now (%d)", d->nusb);
    ui_card(8, 60, 430, 532, a, C_GPU);
    int pages = d->nusb ? (d->nusb + DEV_ROWS - 1) / DEV_ROWS : 1;
    if (s_dev_page >= pages) s_dev_page = 0;
    if (pages > 1) {
        snprintf(a, sizeof a, "%d/%d  →", s_dev_page + 1, pages);
        ui_button(344, 66, 86, 32, a, C_BTN, ID_USB_DEV_MORE);
    }
    for (int i = 0; i < DEV_ROWS && s_dev_page * DEV_ROWS + i < d->nusb; i++) {
        const usbdev_t *u = &d->usb[s_dev_page * DEV_ROWS + i];
        int y = 102 + i * 28;
        if (i & 1) gfx_round(14, y, 418, 27, 5, C_CARD2);
        gfx_text_fit(22, y + 2, 300, &F_S, u->name, C_TEXT);
        gfx_text_r(428, y + 2, &F_S, u->kind, C_DIM);
    }

    ui_card(446, 60, 570, 532, "Recently connected / disconnected", C_CPU);
    pages = d->nev ? (d->nev + HIST_ROWS - 1) / HIST_ROWS : 1;
    if (s_hist_page >= pages) s_hist_page = 0;
    for (int i = 0; i < HIST_ROWS && s_hist_page * HIST_ROWS + i < d->nev; i++) {
        const usbev_t *e = &d->ev[s_hist_page * HIST_ROWS + i];
        int y = 100 + i * 29;
        bool in = e->kind == 'c';
        if (i & 1) gfx_round(452, y, 558, 28, 5, C_CARD2);
        gfx_text(460, y + 2, &F_S, in ? "IN" : "OUT", in ? C_GREEN : C_RED);
        gfx_text(504, y + 2, &F_S, e->when, C_DIM);
        gfx_text_fit(614, y + 2, 298, &F_S, e->name, C_TEXT);
        gfx_text_r(1004, y + 2, &F_S, e->ids, C_DIM);
    }
    if (!d->nev) gfx_text(460, 104, &F_S, "Nothing yet", C_DIM);
    if (pages > 1) {
        ui_button(458, 542, 150, 42, "← Newer", s_hist_page ? C_BTN : C_TRACK, ID_USB_NEWER);
        snprintf(a, sizeof a, "page %d of %d", s_hist_page + 1, pages);
        gfx_text_c(731, 552, &F_S, a, C_DIM);
        ui_button(854, 542, 150, 42, "Older →", s_hist_page < pages - 1 ? C_BTN : C_TRACK, ID_USB_OLDER);
    }
}

/* ---- system ---- */
static void kv(int y, const char *k, const char *v)
{
    gfx_text(24, y, &F_S, k, C_DIM);
    gfx_text_fit(160, y, 436, &F_S, v[0] ? v : "-", C_TEXT);
}

static void draw_system(bool slow)
{
    char a[96], b[32], c[32];
    int shown = d->nnic < 4 ? d->nnic : 4;
    if (slow) {
        ui_card(8, 60, 600, 532, "This PC", C_CPU);
        int y = 104;
        kv(y, "Computer", d->host); y += 37;
        kv(y, "Windows", d->os); y += 37;
        snprintf(a, sizeof a, "%ld d  %ld h  %ld min", d->uptime / 86400, d->uptime / 3600 % 24, d->uptime / 60 % 60);
        kv(y, "Uptime", a); y += 37;
        snprintf(a, sizeof a, "%d processes, %d threads", d->procs, d->nthreads);
        kv(y, "Running", a); y += 37;
        kv(y, "Processor", d->cpu_name); y += 37;
        snprintf(a, sizeof a, "%d cores, %d threads, base %.2f GHz", d->cores, d->threads, d->base_mhz / 1000.0f);
        kv(y, "", a); y += 37;
        kv(y, "Mainboard", d->board); y += 37;
        kv(y, "BIOS", d->bios); y += 37;
        kv(y, "Graphics", d->gpu_name); y += 37;
        snprintf(a, sizeof a, "%.1f GB", d->ram_total / 1024.0f);
        kv(y, "Memory", a); y += 37;
        a[0] = 0;
        for (int i = 0; i < d->nmon; i++) {
            size_t n = strlen(a);
            snprintf(a + n, sizeof a - n, "%s%s @ %d Hz", n ? ",  " : "", d->mon[i].res, d->mon[i].hz);
        }
        kv(y, "Displays", a); y += 37;
        if (d->battery >= 0) { snprintf(a, sizeof a, "%d %%", d->battery); kv(y, "Battery", a); y += 37; }
        snprintf(a, sizeof a, "%s  %s", d->date, d->clock);
        kv(y, "Date / time", a);

        ui_card(616, 60, 400, 532, "Network", C_GPU);
        for (int i = 0; i < shown; i++) {
            const nic_t *n = &d->nic[i];
            int ny = 100 + i * 90;
            gfx_round(626, ny, 380, 82, 8, C_CARD2);
            gfx_text_fit(638, ny + 4, 360, &F_S, n->name, C_TEXT);
            if (n->speed >= 1000) snprintf(a, sizeof a, "%s  ·  %g Gbit/s", n->ip, n->speed / 1000.0);
            else snprintf(a, sizeof a, "%s  ·  %d Mbit/s", n->ip, n->speed);
            gfx_text(638, ny + 28, &F_S, a, C_DIM);
        }
    }

    for (int i = 0; i < shown; i++) {
        const nic_t *n = &d->nic[i];
        int ny = 100 + i * 90;
        snprintf(a, sizeof a, "↓ %s", rate(b, sizeof b, n->down));
        field(638, ny + 53, 170, &F_S, a, C_GREEN, C_CARD2, LEFT);
        snprintf(a, sizeof a, "↑ %s", rate(c, sizeof c, n->up));
        field(820, ny + 53, 170, &F_S, a, C_CPU, C_CARD2, LEFT);
    }
    if (d->nnic <= 3) {
        int gy = 108 + shown * 90, gh = 580 - gy;
        float m = hist_max(d->h_down, d->h_up, d->hn, 1e5f);
        snprintf(a, sizeof a, "recent traffic, peak %s", rate(b, sizeof b, m));
        field(628, gy, 376, &F_S, a, C_DIM, C_CARD, LEFT);
        graph(628, gy + 26, 376, gh - 26, d->h_down, m, C_GREEN, C_CARD);
        graph(628, gy + 26, 376, gh - 26, d->h_up, m, C_CPU, -1);
    }
}

/* ---- waiting screen ---- */
static void draw_waiting(void)
{
    char a[96];
    ui_card(112, 100, 800, 420, NULL, C_CPU);
    gfx_text_c(512, 130, &F_L, "Waiting for the PC", C_TEXT);
    gfx_text_c(512, 190, &F_M, "Start  hwmonitor\\pc\\run_gui.bat  on the computer", C_DIM);
    snprintf(a, sizeof a, "Ethernet:  %s", s_net.eth_ip[0] ? s_net.eth_ip : s_net.eth_link ? "getting an address..." : "no cable");
    gfx_text_c(512, 262, &F_M, a, s_net.eth_ip[0] ? C_GREEN : C_AMBER);
    if (s_net.wl == WL_CONNECTED && s_net.wl_ip[0]) snprintf(a, sizeof a, "Wi-Fi %s:  %s", s_net.ssid, s_net.wl_ip);
    else if (s_net.wl == WL_CONNECTING) snprintf(a, sizeof a, "Wi-Fi:  connecting to %s...", s_net.ssid);
    else snprintf(a, sizeof a, "Wi-Fi:  not connected");
    gfx_text_c(512, 304, &F_M, a, s_net.wl == WL_CONNECTED ? C_GREEN : C_AMBER);
    ui_button(362, 400, 300, 70, "Wi-Fi setup", C_BTN_ON, ID_TAB + PG_SETUP);
}

static void render(void)
{
    static uint16_t *seen[3];
    static uint32_t drawn_layout[3], drawn_slow[3], net_layout;
    uint16_t *fb = board_back();
    int k = 0;
    while (k < 2 && seen[k] && seen[k] != fb) k++;          /* which of the three buffers is this */
    seen[k] = fb;
    gfx_target(fb);

    bool full = drawn_layout[k] != s_layout;
    bool slow = full || drawn_slow[k] != d->slow_seq;
    if (s_page == PG_USB) full = slow;                  /* its buttons depend on the lists */
    drawn_layout[k] = s_layout;
    drawn_slow[k] = d->slow_seq;

    bool fullscreen = s_page == PG_SETUP && setup_fullscreen();
    if (full) {
        s_nhot = 0;
        if (net_layout != s_layout) { net_status(&s_net); net_layout = s_layout; }
        gfx_fill(0, 0, LCD_W, LCD_H, C_BG);
    }
    if (!fullscreen) draw_top(full, slow);
    if (s_page == PG_SETUP) { if (full) setup_draw(&s_net, s_bright); }
    else if (!d->valid) { if (full) draw_waiting(); }
    else switch (s_page) {
        case PG_OVERVIEW: draw_overview(full, slow); break;
        case PG_CPU: draw_cpu(full, slow); break;
        case PG_GPU: draw_gpu(full, slow); break;
        case PG_DISKS: draw_disks(slow); break;
        case PG_USB: if (slow) draw_usb(); break;
        default: draw_system(slow); break;
    }
    if (full && s_page != PG_SETUP && d->valid && !s_online) {
        char a[80];
        gfx_round(262, 552, 500, 40, 10, C_DANGER);
        snprintf(a, sizeof a, "PC not sending - data from %s", d->clock);
        gfx_text_c(512, 560, &F_S, a, C_TEXT);
    }
    if (!fullscreen && esp_timer_get_time() < s_toast_until) {     /* on top of whatever was just repainted */
        bool in = d->toast.kind == 'c';
        char a[96];
        gfx_round(182, 506, 660, 80, 14, in ? C_OK : C_DANGER);
        snprintf(a, sizeof a, "USB %s  ·  %s", in ? "connected" : "disconnected", d->toast.ids);
        gfx_text_c(512, 512, &F_S, a, C_TEXT);
        gfx_text_c(512, 540, &F_M, d->toast.name, C_TEXT);
    }
    board_flip();
}

/* ---- input ---- */
static void set_brightness(int v)
{
    s_bright = v < 10 ? 10 : v > 100 ? 100 : v;
    board_backlight(s_bright);
    nvs_handle_t h;
    if (nvs_open("hwmon", NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "bl", s_bright); nvs_commit(h); nvs_close(h); }
}

static void on_tap(int x, int y)
{
    int id = 0;
    for (int i = s_nhot - 1; i >= 0; i--) {             /* last drawn wins */
        const hot_t *h = &s_hot[i];
        if (x >= h->x && x < h->x + h->w && y >= h->y && y < h->y + h->h) { id = h->id; break; }
    }
    if (!id) return;
    if (id >= ID_SETUP_BASE) setup_tap(id);
    else if (id == ID_BL_DOWN) set_brightness(s_bright - 10);
    else if (id == ID_BL_UP) set_brightness(s_bright + 10);
    else if (id >= ID_TAB && id < ID_TAB + PG_COUNT) {
        if (s_page == PG_SETUP) setup_leave();
        s_page = (page_t)(id - ID_TAB);
        s_dev_page = s_hist_page = 0;
    } else switch (id) {
        case ID_USB_DEV_MORE: s_dev_page++; break;
        case ID_USB_NEWER: if (s_hist_page) s_hist_page--; break;
        case ID_USB_OLDER: if ((s_hist_page + 1) * HIST_ROWS < d->nev) s_hist_page++; break;
        case ID_GO_CPU: s_page = PG_CPU; break;
        case ID_GO_GPU: s_page = PG_GPU; break;
        case ID_GO_DISKS: s_page = PG_DISKS; break;
        case ID_GO_USB: s_page = PG_USB; s_dev_page = s_hist_page = 0; break;
        case ID_GO_SYS: s_page = PG_SYSTEM; break;
    }
    ui_redraw();
}

/* ---- debug console on USB serial: "shot" dumps the screen (RLE), "tap X Y" acts like a finger,
 *      "eth off" / "eth on" stops and restarts Ethernet (to try Wi-Fi alone) ---- */
static void serial_write(const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n) {
        int w = usb_serial_jtag_write_bytes(b, n > 1024 ? 1024 : n, pdMS_TO_TICKS(500));
        if (w <= 0) return;                             /* nobody is reading */
        b += w;
        n -= w;
    }
}

static void dump_screen(void)
{
    const uint16_t *fb = board_front();
    static uint16_t out[1024];
    int no = 0;
    esp_log_level_set("*", ESP_LOG_NONE);
    serial_write("\nSHOT\n", 6);
    for (int i = 0; i < LCD_W * LCD_H; ) {
        uint16_t px = fb[i];
        int n = 1;
        while (i + n < LCD_W * LCD_H && n < 65535 && fb[i + n] == px) n++;
        out[no++] = n;
        out[no++] = px;
        i += n;
        if (no == 1024) { serial_write(out, sizeof out); no = 0; }
    }
    out[no++] = 0;                                      /* run length 0 = end */
    serial_write(out, no * 2);
    esp_log_level_set("*", ESP_LOG_INFO);
}

static void console_task(void *arg)
{
    char line[32];
    int n = 0;
    for (;;) {
        char c;
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) continue;
        if (c != '\r' && c != '\n') { if (n < (int)sizeof line - 1) line[n++] = c; continue; }
        line[n] = 0;
        n = 0;
        int x, y;
        if (!strcmp(line, "shot")) s_shot = true;
        else if (!strcmp(line, "eth off")) net_ethernet(false);
        else if (!strcmp(line, "eth on")) net_ethernet(true);
        else if (sscanf(line, "tap %d %d", &x, &y) == 2) {
            uint32_t p = (uint32_t)x << 16 | (uint16_t)y;
            xQueueSend(s_taps, &p, 0);
        }
    }
}

static void touch_task(void *arg)
{
    bool was = false;
    int x = 0, y = 0;
    for (;;) {
        int tx, ty;
        bool down = board_touch(&tx, &ty);
        if (down) { x = tx; y = ty; }
        else if (was) { uint32_t p = (uint32_t)x << 16 | (uint16_t)y; xQueueSend(s_taps, &p, 0); }
        was = down;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void ui_task(void *arg)
{
    uint32_t data_ver = 0, net_ver = 0, toast_seq = 0;
    int64_t last_full = 0, t_log = esp_timer_get_time(), t_sum = 0, t_max = 0;
    int frames = 0;
    bool had_data = false;
    for (;;) {
        uint32_t p;
        if (xQueueReceive(s_taps, &p, pdMS_TO_TICKS(2)) == pdTRUE) {
            ESP_LOGI(TAG, "tap %d,%d", (int)(p >> 16), (int)(p & 0xFFFF));
            on_tap(p >> 16, p & 0xFFFF);
        }
        int64_t now = esp_timer_get_time();
        if (data_version() != data_ver) {
            data_ver = data_version();
            data_get(d);
            if (d->toast_seq != toast_seq) { toast_seq = d->toast_seq; s_toast_until = now + 5000000; ui_redraw(); }
            if (d->valid != had_data) { had_data = d->valid; ui_redraw(); }
            if (s_page != PG_SETUP) s_need = true;
        }
        bool online = d->valid && now - d->rx_us < 3000000;
        if (online != s_online) { s_online = online; ui_redraw(); }
        if (net_version() != net_ver) { net_ver = net_version(); ui_redraw(); }
        if (s_toast_until && now > s_toast_until) { s_toast_until = 0; ui_redraw(); }
        if (s_page == PG_SETUP && !setup_fullscreen() && now - last_full > 3000000) { last_full = now; ui_redraw(); }  /* signal strength */

        if (s_shot) { s_shot = false; dump_screen(); }
        if (s_need) {
            s_need = false;
            int64_t t0 = esp_timer_get_time();
            render();
            int64_t dt = esp_timer_get_time() - t0;
            frames++;
            t_sum += dt;
            if (dt > t_max) t_max = dt;
        }
        now = esp_timer_get_time();
        if (now - t_log >= 5000000) {
            if (frames) ESP_LOGI(TAG, "page %d: %.1f frames/s, draw avg %.1f ms, max %.1f ms", (int)s_page,
                                 frames * 1e6 / (now - t_log), t_sum / 1000.0 / frames, t_max / 1000.0);
            frames = 0;
            t_sum = t_max = 0;
            t_log = now;
        }
    }
}

void ui_start(void)
{
    d = heap_caps_calloc(1, sizeof *d, MALLOC_CAP_SPIRAM);
    assert(d);
    nvs_handle_t h;
    uint8_t v;
    if (nvs_open("hwmon", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "bl", &v) == ESP_OK && v >= 10 && v <= 100) s_bright = v;
        nvs_close(h);
    }
    s_taps = xQueueCreate(8, sizeof(uint32_t));
    render();
    board_backlight(s_bright);
    usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    uc.tx_buffer_size = 4096;
    if (usb_serial_jtag_driver_install(&uc) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        xTaskCreate(console_task, "console", 3072, NULL, 2, NULL);
    }
    xTaskCreate(touch_task, "touch", 3072, NULL, 6, NULL);
    xTaskCreatePinnedToCore(ui_task, "ui", 12288, NULL, 4, NULL, 1);    /* drawing gets the second core */
}

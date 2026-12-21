/* Right-hand panel (x >= 800): status, buttons, histogram. Touch on the image drops a spot marker. IP entry keypad. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "board.h"
#include "gfx.h"
#include "eth.h"
#include "cam.h"
#include "ui.h"

#define PX VID_W
#define PW (LCD_W - VID_W)

typedef struct { int x, y, w, h; char label[40]; int id; bool on; bool rep; } btn_t;
enum { B_PREV = 1, B_NEXT, B_AGC, B_INV, B_FFC, B_FRZ, B_OFFM, B_OFFP, B_RNGM, B_RNGP, B_IP };
static btn_t btns[12]; static int nb;

static void add(int id, int x, int y, int w, int h, bool rep) { btns[nb++] = (btn_t){ x, y, w, h, "", id, false, rep }; }
static void layout(void)
{
    nb = 0;
    int x = PX + 8, w = PW - 16, hw = (w - 6) / 2;
    add(B_PREV, x, 190, 44, 42, false); add(B_NEXT, x + w - 44, 190, 44, 42, false);
    add(B_AGC, x, 238, hw, 42, false); add(B_INV, x + hw + 6, 238, hw, 42, false);
    add(B_FFC, x, 286, hw, 42, false); add(B_FRZ, x + hw + 6, 286, hw, 42, false);
    add(B_OFFM, x, 334, hw, 42, true); add(B_OFFP, x + hw + 6, 334, hw, 42, true);
    add(B_RNGM, x, 382, hw, 42, true); add(B_RNGP, x + hw + 6, 382, hw, 42, true);
    add(B_IP, x, 430, w, 42, false);
}
static bool visible(const btn_t *b) { return g_cv.agc ? !(b->id >= B_OFFM && b->id <= B_RNGP) : true; }

static void label_of(btn_t *b)
{
    switch (b->id) {
    case B_PREV: strcpy(b->label, "<"); break;
    case B_NEXT: strcpy(b->label, ">"); break;
    case B_AGC: strcpy(b->label, g_cv.agc ? "AGC: auto" : "AGC: manual"); b->on = g_cv.agc; break;
    case B_INV: strcpy(b->label, "Invert"); b->on = g_cv.invert; break;
    case B_FFC: strcpy(b->label, "FFC"); b->on = false; break;
    case B_FRZ: strcpy(b->label, g_cv.freeze ? "Resume" : "Freeze"); b->on = g_cv.freeze; break;
    case B_OFFM: strcpy(b->label, "Level -"); break;
    case B_OFFP: strcpy(b->label, "Level +"); break;
    case B_RNGM: strcpy(b->label, "Range -"); break;
    case B_RNGP: strcpy(b->label, "Range +"); break;
    case B_IP: snprintf(b->label, sizeof b->label, "Cam %s", cam_ip()); break;
    }
}

static void draw_button(btn_t *b, bool down)
{
    label_of(b);
    uint16_t bg = down ? C_BTN_DN : (b->on ? C_BTN_ON : C_BTN);
    gfx_fill(b->x, b->y, b->w, b->h, bg); gfx_frame(b->x, b->y, b->w, b->h, C_EDGE);
    gfx_text_c(b->x, b->y, b->w, b->h, b->label, C_TEXT, -1, 1);
}

static uint16_t *shadows[3]; static int si;
static void draw_panel(int pressed)
{
    char t[64]; int64_t dp0 = esp_timer_get_time();
    si = (si + 1) % 3;
    if (!shadows[si]) shadows[si] = heap_caps_malloc((size_t)LCD_W * LCD_H * 2, MALLOC_CAP_SPIRAM);
    uint16_t *shadow = shadows[si];
    if (shadow) gfx_set_offscreen(shadow);
    gfx_fill(PX, 0, PW, LCD_H, C_PANEL); gfx_vline(PX, 0, LCD_H, C_EDGE);
    gfx_text(PX + 8, 6, "LAN THERMAL", C_ACCENT, -1, 1);
    snprintf(t, sizeof t, "ETH %s", eth_link() ? eth_speed() : "no cable"); gfx_text(PX + 8, 28, t, eth_link() ? C_GREEN : C_RED, -1, 1);
    snprintf(t, sizeof t, "%s", eth_ip()[0] ? eth_ip() : "no IP"); gfx_text(PX + 8, 48, t, C_DIM, -1, 1);
    gfx_text(PX + 8, 72, g_cs.msg, g_cs.state == 1 ? C_GREEN : (g_cs.state == 2 ? C_RED : C_ACCENT), -1, 1);
    snprintf(t, sizeof t, "%.1f fps %.0f Mb/s", g_cs.fps, g_cs.mbit); gfx_text(PX + 8, 92, t, C_TEXT, -1, 1);
    snprintf(t, sizeof t, "min %d avg %d", g_cs.vmin, g_cs.vavg); gfx_text(PX + 8, 112, t, C_TEXT, -1, 1);
    snprintf(t, sizeof t, "max %d", g_cs.vmax); gfx_text(PX + 8, 132, t, C_TEXT, -1, 1);
    snprintf(t, sizeof t, "win %d..%d", g_cs.lo, g_cs.hi); gfx_text(PX + 8, 152, t, C_DIM, -1, 1);
    if (g_cs.spot_val >= 0) { snprintf(t, sizeof t, "spot %d", g_cs.spot_val); gfx_text(PX + 8, 170, t, C_ACCENT, -1, 1); }
    for (int i = 0; i < nb; i++) if (visible(&btns[i])) draw_button(&btns[i], pressed == btns[i].id);
    /* palette name between < and > */
    gfx_text_c(PX + 8 + 44, 190, PW - 16 - 88, 42, cam_pal_name(g_cv.pal), C_TEXT, C_PANEL, 1);
    int hy = 486, hh = 0;
    gfx_text(PX + 8, hy + hh + 4, "tap image: spot value", C_DIM, -1, 1);
    /* the chosen palette as a bar */
    extern const uint16_t *cam_lut(void);
    const uint16_t *lt = cam_lut();
    for (int i = 0; i < PW - 16; i++) gfx_vline(PX + 8 + i, 580, 14, lt[i * 255 / (PW - 17)]);
    g_ustage = 3; if (shadow) { gfx_set_offscreen(NULL); gfx_publish(shadow, PX, PW); } else gfx_flush(0, LCD_H); g_ustage = 4; g_ui_draw_ms = (int)((esp_timer_get_time() - dp0) / 1000);
}

/* ---------------------------------------------------------------- IP keypad (modal, covers the video area) */
static bool keypad(char *buf, size_t n)
{
    g_pause = true; vTaskDelay(pdMS_TO_TICKS(120));
    char cur[20]; strlcpy(cur, buf, sizeof cur);
    const char *keys[] = { "1", "2", "3", "4", "5", "6", "7", "8", "9", ".", "0", "<" };
    int kx0 = 200, ky0 = 130, kw = 130, kh = 80, gap = 8;
    bool prev = false; int hit = -1;
    for (;;) {
        gfx_fill(0, 0, VID_W, VID_H, C_BG);
        gfx_text_c(0, 20, VID_W, 30, "Camera IP address", C_DIM, -1, 1);
        gfx_fill(200, 56, 400, 56, C_PANEL); gfx_frame(200, 56, 400, 56, C_EDGE);
        gfx_text_c(200, 56, 400, 56, cur, C_TEXT, -1, 2);
        for (int i = 0; i < 12; i++) {
            int x = kx0 + (i % 3) * (kw + gap), y = ky0 + (i / 3) * (kh + gap);
            gfx_fill(x, y, kw, kh, hit == i ? C_BTN_DN : C_BTN); gfx_frame(x, y, kw, kh, C_EDGE);
            gfx_text_c(x, y, kw, kh, keys[i], C_TEXT, -1, 2);
        }
        int by = ky0 + 4 * (kh + gap) + 6;
        gfx_fill(200, by, 190, 60, hit == 20 ? C_BTN_DN : C_BTN_ON); gfx_frame(200, by, 190, 60, C_EDGE); gfx_text_c(200, by, 190, 60, "OK", C_TEXT, -1, 1);
        gfx_fill(410, by, 190, 60, hit == 21 ? C_BTN_DN : C_BTN); gfx_frame(410, by, 190, 60, C_EDGE); gfx_text_c(410, by, 190, 60, "Cancel", C_TEXT, -1, 1);
        gfx_flush(0, LCD_H);
        int x, y; bool down = board_touch(&x, &y); int now = -1;
        if (down && x < VID_W) {
            for (int i = 0; i < 12; i++) {
                int kx = kx0 + (i % 3) * (kw + gap), ky = ky0 + (i / 3) * (kh + gap);
                if (x >= kx && x < kx + kw && y >= ky && y < ky + kh) now = i;
            }
            if (x >= 200 && x < 390 && y >= by && y < by + 60) now = 20;
            if (x >= 410 && x < 600 && y >= by && y < by + 60) now = 21;
        }
        if (!down && prev && hit >= 0) {                      /* release = press */
            if (hit == 20) {
                int a, b, c, d; char *e;
                if (sscanf(cur, "%d.%d.%d.%d", &a, &b, &c, &d) == 4 && a < 256 && b < 256 && c < 256 && d < 256) { strlcpy(buf, cur, n); g_pause = false; g_dirty = true; return true; }
            } else if (hit == 21) { g_pause = false; g_dirty = true; return false; }
            else if (hit == 11) { size_t l = strlen(cur); if (l) cur[l - 1] = 0; }
            else if (strlen(cur) < 15) { strcat(cur, keys[hit]); }
        }
        prev = down; hit = now;
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

/* ---------------------------------------------------------------- touch loop */
static void act(int id)
{
    int n = cam_pal_count();
    switch (id) {
    case B_PREV: g_cv.pal = (g_cv.pal + n - 1) % n; break;
    case B_NEXT: g_cv.pal = (g_cv.pal + 1) % n; break;
    case B_AGC: g_cv.agc = !g_cv.agc; break;
    case B_INV: g_cv.invert = !g_cv.invert; break;
    case B_FFC: cam_ffc(); break;
    case B_FRZ: g_cv.freeze = !g_cv.freeze; break;
    case B_OFFM: g_cv.off -= g_cv.rng / 16 + 1; break;
    case B_OFFP: g_cv.off += g_cv.rng / 16 + 1; break;
    case B_RNGM: g_cv.rng = g_cv.rng * 4 / 5; if (g_cv.rng < 8) g_cv.rng = 8; break;
    case B_RNGP: g_cv.rng = g_cv.rng * 5 / 4 + 1; if (g_cv.rng > 16000) g_cv.rng = 16000; break;
    case B_IP: { char ip[16]; strlcpy(ip, cam_ip(), sizeof ip); if (keypad(ip, sizeof ip)) { cam_set_ip(ip); } break; }
    }
    g_dirty = true; cam_save_settings();
}

static void ui_task(void *p)
{
    layout(); draw_panel(0);
    bool prev = false; int hit = 0; int64_t t_down = 0, t_rep = 0, t_draw = 0;
    for (;;) {
        g_ucount++; g_ustage = 1;
        int x, y; bool down = board_touch(&x, &y); int64_t now = esp_timer_get_time(); g_ustage = 2;
        int now_hit = 0;
        if (down) {
            if (x >= PX) { for (int i = 0; i < nb; i++) if (visible(&btns[i]) && x >= btns[i].x && x < btns[i].x + btns[i].w && y >= btns[i].y && y < btns[i].y + btns[i].h) now_hit = btns[i].id; }
        }
        if (down && !prev) { t_down = now; t_rep = now; if (x < PX && y < VID_H) {         /* image tap: spot marker */
                int vx = x * CAM_W / VID_W, vy = y * CAM_H / VID_H;
                int cx = g_cs.spot_x * VID_W / CAM_W, cy = g_cs.spot_y * VID_H / CAM_H;
                if (g_cs.spot_x >= 0 && abs(x - cx) < 30 && abs(y - cy) < 30) { g_cs.spot_x = g_cs.spot_y = -1; }
                else { g_cs.spot_x = vx; g_cs.spot_y = vy; }
                g_dirty = true;
            } }
        if (now_hit && !(prev && hit == now_hit)) draw_panel(now_hit);
        bool is_rep = false; for (int i = 0; i < nb; i++) if (btns[i].id == now_hit) is_rep = btns[i].rep;
        if (down && now_hit && is_rep && now - t_down > 400000 && now - t_rep > 100000) { act(now_hit); t_rep = now; }
        if (!down && prev && hit) { bool rep = false; for (int i = 0; i < nb; i++) if (btns[i].id == hit) rep = btns[i].rep;
            if (!(rep && now - t_down > 400000)) act(hit); draw_panel(0); }
        prev = down; hit = now_hit;
        if (!down && now - t_draw > 1000000) { draw_panel(0); t_draw = esp_timer_get_time(); }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

void ui_start(void) { xTaskCreatePinnedToCore(ui_task, "ui", 8192, NULL, 5, NULL, 1); }

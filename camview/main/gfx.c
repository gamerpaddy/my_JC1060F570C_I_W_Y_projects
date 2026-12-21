#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_cache.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "gfx.h"
#include "font9x18.h"

static uint16_t *fbs[2];
static volatile int back;                 /* buffer the render task draws into */
static TaskHandle_t render_task_h;
static volatile bool flip_pending;
static SemaphoreHandle_t flush_mx;
/* The render task draws only into the back buffer and flips; every other task draws into both buffers. */
static uint16_t *off_fb;                  /* when set, every draw call goes to this shadow buffer instead of the panel buffers */
#define FOR_TARGETS(body) do { bool _r = xTaskGetCurrentTaskHandle() == render_task_h; \
    for (int _t = 0; _t < 2; _t++) { if (off_fb && _t) break; if (!off_fb && _r && _t != back) continue; uint16_t *fb = off_fb ? off_fb : fbs[_t]; body } } while (0)
void gfx_wait_back(void)
{
    if (flip_pending) { board_flip_wait(); flip_pending = false; }
}
void gfx_set_render_task(void) { render_task_h = xTaskGetCurrentTaskHandle(); }

void gfx_init(void)
{
    fbs[0] = board_fb(0); fbs[1] = board_fb(1);
    flush_mx = xSemaphoreCreateMutex();
}

uint16_t *gfx_fb(void) { return fbs[back]; }

void gfx_set_offscreen(uint16_t *buf) { off_fb = buf; }
/* The UI draws the panel into a shadow buffer and publishes it. The render task (the only one that gets CPU reliably) copies the
 * published panel into its back buffer just before each flip, once per buffer per version - so nobody holds a lock for long. */
static const uint16_t *pub_shadow; static int pub_x0, pub_w; static volatile uint32_t pub_ver; static uint32_t applied[2];
void gfx_publish(const uint16_t *shadow, int x0, int w) { pub_x0 = x0; pub_w = w; pub_shadow = shadow; pub_ver++; }
bool gfx_panel_pending(void) { return pub_shadow && applied[back] != pub_ver; }
static void apply_panel(int t)
{
    const uint16_t *s = pub_shadow; if (!s) return;
    for (int y = 0; y < LCD_H; y++) memcpy(fbs[t] + (size_t)y * LCD_W + pub_x0, s + (size_t)y * LCD_W + pub_x0, pub_w * 2);
    applied[t] = pub_ver;
}

void gfx_flush(int y0, int y1)
{
    if (off_fb) return;
    int64_t f0 = esp_timer_get_time();
    xSemaphoreTake(flush_mx, portMAX_DELAY);
    int64_t f1 = esp_timer_get_time();
    if (xTaskGetCurrentTaskHandle() == render_task_h) {
        if (applied[back] != pub_ver) apply_panel(back);
        board_cache_wb(back, 0, LCD_H);
        int64_t f2 = esp_timer_get_time();
        board_flip(back);
        int64_t f3 = esp_timer_get_time();
        if (f3 - f0 > 150000) ESP_LOGW("gfx", "flush slow: lock %d ms, wb %d ms, flip %d ms", (int)((f1 - f0) / 1000), (int)((f2 - f1) / 1000), (int)((f3 - f2) / 1000));
        flip_pending = true;
        back ^= 1;
    } else {
        board_cache_wb(0, y0, y1);
        board_cache_wb(1, y0, y1);
    }
    xSemaphoreGive(flush_mx);
}

void gfx_fill(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    if (w <= 0 || h <= 0) return;
    FOR_TARGETS(for (int j = 0; j < h; j++) {
        uint16_t *p = fb + (size_t)(y + j) * LCD_W + x;
        for (int i = 0; i < w; i++) p[i] = c;
    });
}

void gfx_hline(int x, int y, int w, uint16_t c) { gfx_fill(x, y, w, 1, c); }
void gfx_vline(int x, int y, int h, uint16_t c) { gfx_fill(x, y, 1, h, c); }

void gfx_frame(int x, int y, int w, int h, uint16_t c)
{
    gfx_fill(x, y, w, 1, c); gfx_fill(x, y + h - 1, w, 1, c);
    gfx_fill(x, y, 1, h, c); gfx_fill(x + w - 1, y, 1, h, c);
}

void gfx_darken(int x, int y, int w, int h)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    FOR_TARGETS(for (int j = 0; j < h; j++) {
        uint16_t *p = fb + (size_t)(y + j) * LCD_W + x;
        for (int i = 0; i < w; i++) p[i] = (p[i] >> 1) & 0x7BEF;
    });
}

static const uint16_t glyph_sz[FONT_H] = {   /* sharp s */
    0, 0, 0b001111000, 0b011001100, 0b011001100, 0b011001100, 0b011011000, 0b011011100, 0b011001110,
    0b011000110, 0b011000110, 0b011011100, 0b011011000, 0b011000000, 0, 0, 0, 0 };

/* decode one UTF-8 code point, advance *p */
static int utf8_next(const char **p)
{
    const unsigned char *s = (const unsigned char *)*p;
    int c = *s++;
    if (c >= 0xC0 && c < 0xE0 && (s[0] & 0xC0) == 0x80) { c = ((c & 0x1F) << 6) | (s[0] & 0x3F); s++; }
    else if (c >= 0xE0 && c < 0xF0 && (s[0] & 0xC0) == 0x80 && (s[1] & 0xC0) == 0x80) { c = 0xFFFD; s += 2; }
    else if (c >= 0x80) c = 0xFFFD;
    *p = (const char *)s;
    return c;
}

static void glyph_rows(int c, uint16_t out[FONT_H])
{
    int base = -1, dots = 0;
    switch (c) {
    case 0xE4: base = 'a'; dots = 2; break;  case 0xF6: base = 'o'; dots = 2; break;  case 0xFC: base = 'u'; dots = 2; break;
    case 0xC4: base = 'A'; dots = 0; break;  case 0xD6: base = 'O'; dots = 0; break;  case 0xDC: base = 'U'; dots = 0; break;
    case 0xDF: memcpy(out, glyph_sz, sizeof glyph_sz); return;
    default: base = (c < 32 || c > 126) ? '?' : c; break;
    }
    memcpy(out, &font9x18[(base - 32) * FONT_H], FONT_H * 2);
    if (c > 126 && c != 0xFFFD && base != '?') { out[dots] |= 0x06C; out[dots + 1] |= 0x06C; }
}

int gfx_text_w(const char *t, int sc)
{
    int n = 0;
    while (*t) { utf8_next(&t); n++; }
    return n * FONT_W * sc;
}

void gfx_text(int x, int y, const char *t, uint16_t fg, int bg, int sc)
{
    while (*t) {
        int c = utf8_next(&t);
        uint16_t g[FONT_H];
        glyph_rows(c, g);
        const int gx = x; x += FONT_W * sc;
        for (int r = 0; r < FONT_H; r++) {
            const uint16_t bits = g[r];
            for (int sy = 0; sy < sc; sy++) {
                const int py = y + r * sc + sy;
                if (py < 0 || py >= LCD_H) continue;
                FOR_TARGETS(
                uint16_t *row = fb + (size_t)py * LCD_W;
                for (int b = 0; b < FONT_W; b++) {
                    const int on = (bits >> (FONT_W - 1 - b)) & 1;
                    if (!on && bg < 0) continue;
                    const uint16_t col = on ? fg : (uint16_t)bg;
                    for (int sx = 0; sx < sc; sx++) {
                        const int px = gx + b * sc + sx;
                        if (px >= 0 && px < LCD_W) row[px] = col;
                    }
                });
            }
        }
    }
}

void gfx_text_c(int x, int y, int w, int h, const char *t, uint16_t fg, int bg, int sc)
{
    gfx_text(x + (w - gfx_text_w(t, sc)) / 2, y + (h - FONT_H * sc) / 2, t, fg, bg, sc);
}

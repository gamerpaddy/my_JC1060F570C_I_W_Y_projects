/* Drawing into an RGB565 1024x600 frame buffer: anti-aliased text (UTF-8), rounded cards, ring gauges, graphs. */
#pragma once
#include <stdint.h>
#include "board.h"

#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

typedef struct { uint16_t cp; uint8_t w, h; int8_t xoff, yoff; uint8_t adv; uint32_t off; } glyph_t;
typedef struct { const glyph_t *g; int n; const uint8_t *d; int line_h; int asc; } font_t;
extern const font_t F_S, F_M, F_L, F_XL;

void gfx_target(uint16_t *fb);
void gfx_fill(int x, int y, int w, int h, uint16_t c);
void gfx_round(int x, int y, int w, int h, int r, uint16_t c);
int  gfx_text_w(const font_t *f, const char *t);
int  gfx_text(int x, int y, const font_t *f, const char *t, uint16_t c);              /* returns width */
void gfx_text_r(int xr, int y, const font_t *f, const char *t, uint16_t c);           /* right aligned at xr */
void gfx_text_c(int cx, int y, const font_t *f, const char *t, uint16_t c);           /* centred on cx */
int  gfx_text_fit(int x, int y, int maxw, const font_t *f, const char *t, uint16_t c);/* cut with "..." */
void gfx_text_band(uint16_t *buf, int y0, int y1, int xmax, int x, int y, const font_t *f, const char *t, uint16_t c);
/* 270 degree gauge, drawn completely every time (bg = colour around it) */
void gfx_ring(int cx, int cy, int r_out, int r_in, float frac, uint16_t c, uint16_t track, uint16_t bg);
void gfx_bar(int x, int y, int w, int h, float frac, uint16_t c, uint16_t track);
/* area graph of the last n of at most cap samples (newest at the right edge), scaled 0..max.
 * bg >= 0: the whole rectangle is repainted; bg < 0: only the line is drawn on top of an earlier graph */
void gfx_graph(int x, int y, int w, int h, const float *v, int n, int cap, float max, uint16_t c, int bg);

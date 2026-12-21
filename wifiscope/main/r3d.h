/*
 * A frame is a list of primitives, sorted into horizontal bands and composed band by band in internal RAM on both
 * cores (method taken from NetMap: external RAM is too slow to draw into). Only 16x8 tiles that hold something now,
 * or did the last time this frame buffer was shown, are touched.
 */
#pragma once
#include <stdint.h>
#include "gfx.h"

#define VIEW_TOP 48
#define VIEW_BOT 552
#define BG_COL   RGB565(4, 7, 16)

void r3d_init(void);
void r3d_invalidate(void);                      /* repaint all three frame buffers completely */
void r3d_begin(int view_width);
void r3d_end(uint16_t *fb, int fbi);

/* alpha: 0..32 */
void r3d_line(float x0, float y0, float x1, float y1, uint16_t c, int alpha);
void r3d_bold(float x0, float y0, float x1, float y1, uint16_t c, int alpha);
void r3d_glow(float cx, float cy, int r, uint16_t c, int k);                    /* r <= 12, k 0..16 */
void r3d_halo(float cx, float cy, float rin, float rout, uint16_t c, float k);  /* k 0..1 */
void r3d_sphere(float cx, float cy, float r, uint16_t c);
void r3d_text(int x, int y, const font_t *f, const char *t, uint16_t c);
void r3d_text_c(int cx, int y, const font_t *f, const char *t, uint16_t c);
/* a translucent hill: base line a-b, height h above it */
void r3d_arch(float xa, float ya, float xb, float yb, float h, uint16_t c, int alpha);
void r3d_rect(int x, int y, int w, int h, uint16_t c, int alpha);

uint16_t r3d_mix(uint16_t d, uint16_t s, int a);        /* a: 0..32 */

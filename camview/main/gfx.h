/* Tiny drawing helpers on the shared RGB565 frame buffer. Callers flush the rows they touched with gfx_flush(). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "board.h"

void gfx_init(void);
void gfx_wait_back(void);                        /* render task: block until the previously flipped-out buffer is free */
void gfx_set_render_task(void);                  /* call from the render task: it draws to the back buffer and flips on gfx_flush */
uint16_t *gfx_fb(void);
void gfx_fill(int x, int y, int w, int h, uint16_t c);
void gfx_frame(int x, int y, int w, int h, uint16_t c);
void gfx_hline(int x, int y, int w, uint16_t c);
void gfx_vline(int x, int y, int h, uint16_t c);
int  gfx_text_w(const char *t, int sc);
/* bg < 0 -> transparent */
void gfx_text(int x, int y, const char *t, uint16_t fg, int bg, int sc);
void gfx_text_c(int x, int y, int w, int h, const char *t, uint16_t fg, int bg, int sc);
void gfx_set_offscreen(uint16_t *buf);           /* NULL = draw to the screen buffers again */
void gfx_publish(const uint16_t *shadow, int x0, int w);   /* hand a finished panel to the render task */
bool gfx_panel_pending(void);
void gfx_flush(int y0, int y1);                  /* thread-safe cache write-back of rows y0..y1-1 */
void gfx_darken(int x, int y, int w, int h);     /* 50 % dim, for text/histogram backgrounds */

#define C_BG      RGB565(10, 12, 18)
#define C_PANEL   RGB565(24, 28, 40)
#define C_BTN     RGB565(38, 46, 66)
#define C_BTN_ON  RGB565(0, 80, 150)
#define C_BTN_DN  RGB565(90, 110, 160)
#define C_EDGE    RGB565(70, 84, 115)
#define C_TEXT    RGB565(235, 240, 250)
#define C_DIM     RGB565(130, 142, 165)
#define C_ACCENT  RGB565(255, 205, 0)
#define C_GREEN   RGB565(60, 220, 100)
#define C_RED     RGB565(240, 70, 70)
#define C_BLACK   0
#define C_WHITE   0xFFFF

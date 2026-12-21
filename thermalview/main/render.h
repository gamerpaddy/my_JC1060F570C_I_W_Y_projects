/* Thermal image pipeline: Y16 (14 bit) -> window (AGC / manual) -> enhance -> palette LUT -> scaled RGB565 into the video area. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define VID_W 800                /* video area on the 1024x600 panel (both camera sizes are 4:3 -> exact fit) */
#define VID_H 600

typedef struct {
    uint8_t  pal;                /* palette index */
    bool     agc;                /* auto window (percentile clip) */
    bool     invert;
    bool     overlay;            /* scale bar, hot/cold markers, centre value, status text */
    bool     show_hist;
    uint8_t  hist_mode;          /* 0 = full range, 1 = frame min/max, 2 = display window */
    uint8_t  enhance;            /* 0 off, 1 equalize, 2 plateau (CLAHE-like) */
    uint8_t  smooth;             /* temporal filter 0..3 */
    int32_t  off, span;          /* manual window, counts */
    volatile bool freeze;
    bool     debug;              /* yellow diagnostics lines */
} view_t;

typedef struct {
    int  lo, hi;                 /* display window (counts) */
    int  vmin, vmax;             /* robust frame min / max (counts) */
    int  centre;                 /* mean of the 5x5 block at the image centre */
    bool thermal;                /* 14-bit thermal phase (else 8-bit video phase) */
    int  w, h;
    float render_ms;
    bool frozen;
} rinfo_t;

extern view_t g_view;
extern volatile bool g_render_pause;         /* GUI sets this while a full-screen page covers the video */

esp_err_t render_init(void);                 /* allocates buffers, starts the render task */
void render_get_info(rinfo_t *ri);
void render_reset_filter(void);              /* call after a resolution change */
void render_request_snapshot(void);          /* next rendered frame is stored for the SD save task */
/* Snapshot access for save.c: valid after render_snapshot_ready() returned true until render_snapshot_done(). */
bool render_snapshot_ready(void);
void render_snapshot_get(const uint16_t **raw, const uint16_t **lut, int *w, int *h);
void render_snapshot_done(void);
/* Exclusive snapshot of the next rendered frame (SD save / web live view): true = valid until render_snapshot_release(). */
bool render_snapshot_acquire(int timeout_ms);
void render_snapshot_release(void);
/* RGB565 frame tap for the web JPEG stream */
void render_stream_set_buffers(uint16_t *b0, uint16_t *b1, uint16_t *b2);
void render_stream_enable(bool on);
bool render_stream_get(uint16_t **buf, int *w, int *h, uint32_t *seq, int *idx);   /* newest finished frame; hold until release */
void render_stream_release(void);

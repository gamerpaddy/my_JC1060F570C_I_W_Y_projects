#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CAM_W 640
#define CAM_H 480
#define VID_W 800
#define VID_H 600
#define HIST_N 96

typedef struct {
    volatile int state;            /* 0 idle/connecting, 1 live, 2 error */
    char msg[48];
    float fps, mbit;
    int vmin, vmax, vavg;          /* robust frame min / max, mean (counts) */
    int lo, hi;                    /* display window */
    int spot_val;                  /* count under the spot marker, -1 = none */
    volatile int spot_x, spot_y;   /* video pixel (CAM_W x CAM_H) or -1 */
    uint32_t frames, resyncs;
    uint16_t hist[HIST_N];         /* histogram over the window (+25 % each side), 0..255 scaled */
} cam_stat_t;

typedef struct { int pal; bool agc, invert, freeze; int off, rng; } cam_view_t;

extern cam_stat_t g_cs;
extern volatile int g_rstage, g_ustage;          /* where the render / UI task currently is (hang diagnosis) */
extern volatile uint32_t g_rcount, g_ucount, g_disp;
extern volatile int g_ui_draw_ms, g_render_ms;
extern cam_view_t g_cv;
extern volatile bool g_pause;      /* UI covers the video: render task idles */
extern volatile bool g_dirty;      /* UI changed a view setting: re-render the held frame */

void cam_start(void);
void cam_set_ip(const char *ip);
const char *cam_ip(void);
void cam_ffc(void);
int  cam_pal_count(void);
const char *cam_pal_name(int i);
void cam_load_settings(void);
void cam_save_settings(void);

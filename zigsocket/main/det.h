#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Live AI detections pushed by the camera (Hikvision "mixed target detection": people, faces, vehicles). */
typedef struct {
    int      id;
    uint32_t t_ms;                 /* last update (esp_timer ms) */
    char     clock[9];             /* camera time hh:mm:ss */
    bool     has_human, has_face, has_other;
    float    hx, hy, hw, hh;       /* normalised rectangles, origin top-left */
    float    fx, fy, fw, fh;
    float    ox, oy, ow, oh;
    char     h_gender[10], h_jacket[14], h_trousers[14], h_jtype[16], h_ttype[16];
    char     h_bag[6], h_things[6], h_hat[6], h_glass[6], h_mask[6], h_hair[14], h_dir[14];
    char     h_score[6];
    char     f_age[6], f_agegrp[12], f_gender[10], f_glass[6], f_mask[6], f_hat[6], f_beard[6], f_race[12], f_expr[14];
    char     o_kind[8];            /* CAR or BIKE */
    char     v_plate[16], v_type[18], v_color[14], v_brand[20];
} det_t;

void det_start(int cam_slot);      /* connect to the camera's event push (idempotent) */
void det_stop(void);
int  det_get(det_t *out, int max, char *status, int status_n);   /* newest first, returns count */
/* draw boxes of fresh detections over the live picture (called by the viewer before it flushes) */
void det_overlay(uint16_t *fb, int stride, int ox, int oy, int dw, int dh);

/* cropped pictures of a detection, RGB565 (BGR order as the panel wants). kind: 0 face, 1 body, 2 vehicle.
 * Returns NULL while not (yet) available. Valid until ~16 newer pictures arrived. */
const uint16_t *det_thumb(int id, int kind, int *w, int *h);
bool det_busy(void);               /* the JPEG engine is in use by the detection client */

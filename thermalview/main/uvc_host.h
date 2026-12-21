/* USB host driver for the "Thermal Bridge" (VID 303A / PID 8000): UVC bulk Y16 video + CDC-ACM camera command channel. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

#define MAX_RES        4
#define FRAME_MAX_W    640
#define FRAME_MAX_H    480
#define FRAME_MAX_PIX  (FRAME_MAX_W * FRAME_MAX_H)

typedef enum { UVC_NO_DEVICE = 0, UVC_CONNECTING, UVC_STREAMING, UVC_STALLED, UVC_ERROR } uvc_state_t;

typedef struct {
    uvc_state_t state;
    int      res_idx;
    uint32_t frames;        /* complete frames received */
    uint32_t dropped;       /* complete frames the renderer never picked up */
    uint32_t bad;           /* incomplete / wrong-size frames */
    uint32_t usb_err;
    uint32_t restarts;
    float    fps;           /* measured over the last second */
    float    mbps;          /* payload MB/s */
} uvc_stats_t;

esp_err_t uvc_init(void);
void      uvc_get_stats(uvc_stats_t *st);
void      uvc_debug(char *out, size_t n);
uvc_state_t uvc_state(void);

int       uvc_nres(void);
void      uvc_res_wh(int idx, int *w, int *h);
int       uvc_cur_res(void);
/* Ask the connection task to (re)select a resolution: re-commits the UVC stream and tells the camera RES,w,h. */
void      uvc_request_res(int idx, bool tell_camera);
void      uvc_request_restart(void);

/* Frame hand-off: returns the newest complete frame (width*height uint16, low 14 bits valid) or NULL on timeout.
 * The buffer stays valid until uvc_frame_release(). */
const uint16_t *uvc_frame_acquire(int *w, int *h, uint32_t *seq, TickType_t wait);
void      uvc_frame_release(void);

/* Camera command channel (CDC-ACM). Text lines, e.g. "KBD,C". Queued; never blocks long. */
bool      cdc_send(const char *line);
/* Pops one received line (NUL terminated, framing bytes kept) or returns false. */
bool      cdc_get_line(char *out, size_t cap);

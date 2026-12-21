/* The three 3D pictures: spectrum landscape, signal orbit, devices of the joined network. */
#pragma once
#include <stdint.h>
#include "radio.h"
#include "lan.h"
#include "r3d.h"

enum { SC_SPECTRUM, SC_ORBIT, SC_DEVICES };

#define C_TEXT  RGB565(232, 238, 248)
#define C_DIM   RGB565(130, 146, 176)
#define C_CARD  RGB565(18, 26, 48)
#define C_GREEN RGB565(72, 222, 128)
#define C_AMBER RGB565(252, 186, 56)
#define C_RED   RGB565(248, 92, 92)
#define C_CYAN  RGB565(60, 214, 240)

typedef struct {
    const ap_t *ap;
    const air_t *air;
    const link_t *link;
    const host_t *dev;
    const lan_info_t *lan;
    const uint8_t *order;               /* AP slots shown (band filter applied), strongest first */
    int norder;
    int chan;                           /* channel filter, 0 = all */
    int sel_ap, sel_dev;                /* slot, -1 = none */
    int best;                           /* least crowded of 1 / 6 / 11, 0 = unknown */
} scene_in_t;

void scene_init(void);
void scene_frame(int which, uint16_t *fb, int fbi, float dt, int width, const scene_in_t *in);
int  scene_pick(int x, int y);          /* AP or device slot under the finger, -1 = none */
void scene_drag(int dx, int dy);
void scene_zoom(float factor, int dx, int dy);
void scene_reset(void);

uint16_t ap_color(const ap_t *a);
uint16_t kind_color(int kind);
uint16_t sec_color(int sec);
const char *ap_name(const ap_t *a);     /* "(hidden)" when it gives none */
const char *dev_name(const host_t *d, char *buf, int cap);
int ap_center_mhz(const ap_t *a);
int chan_mhz(int chan);

/* The 3D scene: hosts around the router, packets flying between them. */
#pragma once
#include <stdint.h>
#include "cap.h"
#include "gfx.h"

#define VIEW_TOP 44
#define VIEW_BOT 556
#define BG_COL   RGB565(4, 7, 15)

extern const char *const TYPE_NAME[T_COUNT];
extern const uint16_t TYPE_COL[T_COUNT];

enum { V_PLANETS, V_RADAR, V_TOWERS, V_WARP, V_COUNT };
extern const char *const VIEW_NAME[V_COUNT];

void view_init(void);
void view_set_mode(int mode);                            /* one of V_..., wraps around */
int  view_mode(void);
void view_invalidate(void);                              /* repaint every frame buffer from scratch */
void view_drag(int dx, int dy);
void view_zoom(float factor, int dx, int dy);            /* pinch: scale and move */
int  view_pick(int x, int y);                            /* host under the finger, -1 = none */
void view_select(int host);                              /* -1 = none; narrows the view to make room for the panel */
int  view_selected(void);
void view_filter(uint32_t hidden_types);
/* draw one frame into fb (frame buffer number fbi). Returns the number of packets in the air. */
int  view_frame(uint16_t *fb, int fbi, float dt, const host_t *hosts);
const char *view_label(const host_t *h, int i, char *buf, int cap);

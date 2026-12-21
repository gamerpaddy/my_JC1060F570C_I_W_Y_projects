/* Screen UI: the map with its overlays, touch, and the setup page (Wi-Fi, router password, brightness). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "gfx.h"
#include "net.h"

#define C_BG     RGB565(10, 13, 19)
#define C_BAR    RGB565(14, 20, 34)
#define C_CARD   RGB565(22, 28, 40)
#define C_CARD2  RGB565(34, 42, 58)
#define C_TRACK  RGB565(42, 50, 68)
#define C_TEXT   RGB565(232, 238, 246)
#define C_DIM    RGB565(132, 146, 170)
#define C_CPU    RGB565(80, 160, 255)
#define C_GPU    RGB565(72, 214, 136)
#define C_DISK   RGB565(255, 182, 70)
#define C_RED    RGB565(242, 86, 86)
#define C_GREEN  RGB565(72, 214, 120)
#define C_AMBER  RGB565(250, 180, 52)
#define C_BTN    RGB565(44, 60, 92)
#define C_BTN_ON RGB565(30, 96, 190)
#define C_OK     RGB565(28, 130, 70)
#define C_DANGER RGB565(140, 46, 52)

void ui_start(void);

void ui_hot(int x, int y, int w, int h, int id);        /* register a touch area for the frame being drawn */
void ui_button(int x, int y, int w, int h, const char *label, uint16_t bg, int id);
void ui_card(int x, int y, int w, int h, const char *title, uint16_t accent);

#define ID_BL_DOWN 900
#define ID_BL_UP   901
#define ID_CLOSE   902                                  /* leave the setup page */
#define ID_SETUP_BASE 1000                              /* hotspot ids owned by ui_setup.c */
bool setup_fullscreen(void);                            /* scan list / keyboard */
void setup_draw(const net_status_t *st, int brightness);
void setup_tap(int id);
void setup_leave(void);
void setup_rename(const uint8_t mac[6], const char *name);   /* open the keyboard for a device name */
bool setup_wants_map(void);                              /* true once, when that keyboard is done */

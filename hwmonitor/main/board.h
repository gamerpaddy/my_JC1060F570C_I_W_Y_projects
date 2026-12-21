/* JC1060F570C: 1024x600 RGB LCD (3 frame buffers), backlight, GT911 touch */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define LCD_W 1024
#define LCD_H 600

esp_err_t board_init(void);
uint16_t *board_back(void);              /* frame buffer to draw into (waits until the panel has let go of it) */
void      board_flip(void);              /* show the buffer returned by board_back() */
const uint16_t *board_front(void);       /* the buffer being shown (for debug screenshots) */
void      board_backlight(int pct);
bool      board_touch(int *x, int *y);   /* true while a finger is down */

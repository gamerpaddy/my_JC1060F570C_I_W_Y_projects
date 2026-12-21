/* JC1060F570C: 1024x600 RGB LCD (3 frame buffers), backlight, GT911 touch */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define LCD_W 1024
#define LCD_H 600

esp_err_t board_init(void);
uint16_t *board_back(void);              /* frame buffer to draw into (waits until the panel has let go of it) */
int       board_back_index(void);          /* which of the 3 buffers board_back() returns */
void      board_poll_button(void);
uint32_t  board_underruns(void);
void      board_set_pclk(uint32_t hz);
void      board_check_sync(void);          /* re-aligns the panel after an underrun */
void      board_flip(void);              /* show the buffer returned by board_back() */
const uint16_t *board_front(void);       /* the buffer being shown (for debug screenshots) */
void      board_backlight(int pct);
int       board_touch(int *x, int *y, int *x2, int *y2);   /* number of fingers down: 0, 1, 2 */

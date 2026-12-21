#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

#define LCD_W 1024
#define LCD_H 600
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

/* JC1060F570C: RGB LCD 1024x600, GT911 touch, ES8389 codec + NS4150 speaker amp. */
esp_err_t board_init(void);
uint16_t *board_fb(void);
void      board_lcd_flush(int y0, int y1);       /* write back rows y0..y1-1 of the frame buffer so the LCD DMA sees them */
void      board_backlight(int pct);
/* Polls the GT911. Returns true while a finger is down (x,y = first point). */
bool      board_touch(int *x, int *y);
/* Audio out: 48 kHz, 16 bit, stereo interleaved. Blocks until the DMA has room. */
esp_err_t board_audio_write(const int16_t *stereo, size_t frames, TickType_t wait);
void      board_audio_amp(bool on);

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
uint16_t *board_fb(int i);                       /* two frame buffers; the panel shows the one last passed to board_flip() */
void      board_cache_wb(int i, int y0, int y1);
void      board_flip(int i);                     /* async: switch happens at the end of the running frame */
void      board_flip_wait(void);                 /* wait until the old buffer is free again */
void      board_backlight(int pct);
/* Polls the GT911. Returns true while a finger is down (x,y = first point). */
bool      board_touch(int *x, int *y);
esp_err_t board_sd_mount(void);                  /* mounts the SD card at /sdcard (FAT) */
void      board_sd_unmount(void);
void      board_sd_info(char *out, size_t n);          /* bus width / clock of the mounted card */

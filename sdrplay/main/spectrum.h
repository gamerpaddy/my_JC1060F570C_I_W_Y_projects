#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

/*
 * Wide-band spectrum analyser on the full-rate (up to 6 MS/s) ADC stream.
 * Takes periodic 1024 sample snapshots, 1024 point FFT, averages 4 of them per output row.
 * Row format: 1024 bytes, FFT-shifted (index 0 = -Fs/2 ... 512 = centre ... 1023 = +Fs/2),
 * value = (dBFS + 120) * 255/120, clamped to 0..255.
 */
#define SPEC_BINS 1024

esp_err_t spec_init(void);
void      spec_enable(bool on);
/* Called from the USB data path for every block of 8-bit IQ pairs; very cheap when no snapshot is wanted. */
void      spec_feed_cs8(const int8_t *iq, size_t n_pairs);
/* Returns SPEC_BINS when a row was available, else 0. */
size_t    spec_read_row(uint8_t *row, TickType_t wait);

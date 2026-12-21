#pragma once
#include <stdbool.h>
#include <stdint.h>

/*
 * Audio demodulator: takes the 192 kS/s complex channel from the RSP1 driver (rsp1_read_iq),
 * demodulates to 48 kS/s audio, adaptively resamples to the I2S clock and plays it on the board's speaker.
 */
typedef enum { MODE_WFM = 0, MODE_NFM, MODE_AM, MODE_USB, MODE_LSB, MODE_CW, MODE_COUNT } demod_mode_t;

void        demod_init(void);                    /* starts the demodulator and audio tasks */
void        demod_set_mode(demod_mode_t m);
void        demod_set_volume(int pct);           /* 0..100 */
void        demod_set_squelch(int pct);          /* 0 = off, 1..100 -> -90 .. -20 dBFS */
void        demod_set_deemph_us(int us);         /* WFM de-emphasis: 50 (EU) or 75 (US) */
void        demod_set_mute(bool mute);
float       demod_level_db(void);                /* channel power, dBFS (smoothed) */
bool        demod_squelch_open(void);
const char *demod_mode_name(demod_mode_t m);

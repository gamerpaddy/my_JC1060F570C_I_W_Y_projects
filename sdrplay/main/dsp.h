#pragma once
#include <stdint.h>
#include <stddef.h>

/*
 * Digital down-converter for the 8-bit IQ stream of the RSP1:
 *
 *   NCO mix (tune any frequency inside the ADC span to DC)
 *   -> CIC4 /R   (R = Fs/384k = 4, 8 or 16)  -> 384 kS/s
 *   -> 31-tap FIR /2                           -> 192 kS/s int16 IQ, full scale ~ +-8192
 */
#define DSP_FIR_TAPS 31

typedef struct {
    /* NCO */
    uint32_t phase;
    volatile uint32_t inc;
    /* CIC */
    int      cic_r;
    int      cic_shift;
    int      cic_cnt;
    uint32_t integ[2][4];
    uint32_t comb[2][4];
    /* FIR */
    int16_t  hist[2][2 * DSP_FIR_TAPS];
    int      hpos;
    int      fir_phase;
} dsp_dec_t;

void   dsp_init(dsp_dec_t *d, int cic_r);                 /* cic_r: 4, 8 or 16 */
void   dsp_reset(dsp_dec_t *d);                            /* clears filter state, keeps rate / offset */
void   dsp_set_offset(dsp_dec_t *d, int32_t offset_hz, uint32_t fs_hz);
/* in: interleaved I,Q signed 8-bit. out: interleaved int16 I,Q. Returns number of output PAIRS. */
size_t dsp_process_cs8(dsp_dec_t *d, const int8_t *in, size_t n_pairs, int16_t *out);

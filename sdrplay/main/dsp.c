#include "dsp.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "esp_attr.h"

#define NCO_BITS 10
#define NCO_SIZE (1 << NCO_BITS)

static int16_t s_fir[DSP_FIR_TAPS];     /* Q15 */
static int16_t s_cos[NCO_SIZE], s_sin[NCO_SIZE];
static bool s_tables_ready;

static void tables_init(void)
{
    if (s_tables_ready) return;
    /* Windowed-sinc low-pass, cutoff 80 kHz at fs = 384 kHz (output Nyquist is 96 kHz) */
    const double fc = 80000.0 / 384000.0;
    const int M = DSP_FIR_TAPS - 1;
    double h[DSP_FIR_TAPS], sum = 0;
    for (int n = 0; n <= M; n++) {
        double x = n - M / 2.0;
        double s = (fabs(x) < 1e-9) ? 2.0 * fc : sin(2.0 * M_PI * fc * x) / (M_PI * x);
        double w = 0.42 - 0.5 * cos(2.0 * M_PI * n / M) + 0.08 * cos(4.0 * M_PI * n / M);
        h[n] = s * w;
        sum += h[n];
    }
    for (int n = 0; n <= M; n++) {
        s_fir[n] = (int16_t)lrint(h[n] / sum * 32768.0 * 0.999);
    }
    for (int i = 0; i < NCO_SIZE; i++) {
        s_cos[i] = (int16_t)lrint(32767.0 * cos(2.0 * M_PI * i / NCO_SIZE));
        s_sin[i] = (int16_t)lrint(32767.0 * sin(2.0 * M_PI * i / NCO_SIZE));
    }
    s_tables_ready = true;
}

void dsp_init(dsp_dec_t *d, int cic_r)
{
    tables_init();
    memset(d, 0, sizeof(*d));
    d->cic_r = cic_r;
    d->cic_shift = 4 * __builtin_ctz(cic_r);     /* CIC4 gain is R^4 */
}

void dsp_reset(dsp_dec_t *d)
{
    uint32_t inc = d->inc;
    int r = d->cic_r, sh = d->cic_shift;
    memset(d, 0, sizeof(*d));
    d->inc = inc;
    d->cic_r = r;
    d->cic_shift = sh;
}

void dsp_set_offset(dsp_dec_t *d, int32_t offset_hz, uint32_t fs_hz)
{
    int64_t v = ((int64_t)offset_hz << 32) / (int64_t)fs_hz;
    d->inc = (uint32_t)(int32_t)v;
}

size_t IRAM_ATTR dsp_process_cs8(dsp_dec_t *d, const int8_t *in, size_t n_pairs, int16_t *out)
{
    uint32_t ph = d->phase, inc = d->inc;
    uint32_t i0 = d->integ[0][0], i1 = d->integ[0][1], i2 = d->integ[0][2], i3 = d->integ[0][3];
    uint32_t q0 = d->integ[1][0], q1 = d->integ[1][1], q2 = d->integ[1][2], q3 = d->integ[1][3];
    int cnt = d->cic_cnt;
    const int R = d->cic_r, shift = d->cic_shift;
    size_t no = 0;

    for (size_t n = 0; n < n_pairs; n++) {
        const unsigned idx = ph >> (32 - NCO_BITS);
        ph += inc;
        const int c = s_cos[idx], s = s_sin[idx];
        const int xi = in[2 * n], xq = in[2 * n + 1];
        /* multiply by e^{-j phi}; result has ~12 bit amplitude (input x16) */
        const int zi = (xi * c + xq * s) >> 11;
        const int zq = (xq * c - xi * s) >> 11;

        i0 += (uint32_t)zi; i1 += i0; i2 += i1; i3 += i2;
        q0 += (uint32_t)zq; q1 += q0; q2 += q1; q3 += q2;

        if (++cnt < R) continue;
        cnt = 0;

        /* CIC combs (wrap-around arithmetic) */
        uint32_t ci = i3, cq = q3, t;
        for (int k = 0; k < 4; k++) {
            t = ci - d->comb[0][k]; d->comb[0][k] = ci; ci = t;
            t = cq - d->comb[1][k]; d->comb[1][k] = cq; cq = t;
        }
        const int16_t yi = (int16_t)((int32_t)ci >> shift);
        const int16_t yq = (int16_t)((int32_t)cq >> shift);

        /* circular history written twice => contiguous window */
        const int p = d->hpos;
        d->hist[0][p] = d->hist[0][p + DSP_FIR_TAPS] = yi;
        d->hist[1][p] = d->hist[1][p + DSP_FIR_TAPS] = yq;
        if (++d->hpos == DSP_FIR_TAPS) d->hpos = 0;

        if (++d->fir_phase < 2) continue;
        d->fir_phase = 0;

        int32_t ai = 0, aq = 0;
        const int16_t *hi = &d->hist[0][p + DSP_FIR_TAPS];
        const int16_t *hq = &d->hist[1][p + DSP_FIR_TAPS];
        for (int k = 0; k < DSP_FIR_TAPS; k++) {
            ai += (int32_t)s_fir[k] * hi[-k];
            aq += (int32_t)s_fir[k] * hq[-k];
        }
        ai >>= 14;      /* Q15 filter, x2 to bring the 12 bit signal to ~14 bit full scale */
        aq >>= 14;
        if (ai > 32767) ai = 32767; else if (ai < -32768) ai = -32768;
        if (aq > 32767) aq = 32767; else if (aq < -32768) aq = -32768;
        out[2 * no] = (int16_t)ai;
        out[2 * no + 1] = (int16_t)aq;
        no++;
    }

    d->phase = ph;
    d->integ[0][0] = i0; d->integ[0][1] = i1; d->integ[0][2] = i2; d->integ[0][3] = i3;
    d->integ[1][0] = q0; d->integ[1][1] = q1; d->integ[1][2] = q2; d->integ[1][3] = q3;
    d->cic_cnt = cnt;
    return no;
}

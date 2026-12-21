#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "demod.h"
#include "rsp1.h"
#include "board.h"

static const char *TAG = "demod";

#define IQ_SCALE      (1.0f / 8192.0f)
#define AUDIO_RATE    48000.0f
#define DEC           4                /* 192 k -> 48 k */
#define WFM_TAPS      73
#define CH_TAPS       65
#define BLK_PAIRS     512
#define ASB_FRAMES    4096             /* audio stream buffer (stereo int16 frames) */
#define ASB_TARGET    1800             /* fill level the resampler regulates to */
#define I2S_BLOCK     480

typedef struct { float b0, b1, b2, a1, a2, z1, z2; } biquad_t;
typedef struct { float re, im, cre, sim; } rot_t;

static volatile demod_mode_t s_mode_req = MODE_WFM;
static volatile int s_volume = 60, s_squelch = 0, s_deemph_us = 50;
static volatile bool s_mute;
static volatile float s_level_db = -120.0f;
static volatile bool s_sq_open = true;
static StreamBufferHandle_t s_asb;

static const char *mode_names[MODE_COUNT] = { "WFM", "NFM", "AM", "USB", "LSB", "CW" };

const char *demod_mode_name(demod_mode_t m) { return m < MODE_COUNT ? mode_names[m] : "?"; }
void  demod_set_mode(demod_mode_t m) { s_mode_req = m; }
void  demod_set_volume(int p) { s_volume = p < 0 ? 0 : (p > 100 ? 100 : p); }
void  demod_set_squelch(int p) { s_squelch = p < 0 ? 0 : (p > 100 ? 100 : p); }
void  demod_set_deemph_us(int us) { s_deemph_us = us; }
void  demod_set_mute(bool m) { s_mute = m; }
float demod_level_db(void) { return s_level_db; }
bool  demod_squelch_open(void) { return s_sq_open; }

/* ------------------------------------------------------------------------------------------ */
/* helpers                                                                                    */
/* ------------------------------------------------------------------------------------------ */

static inline float fast_atan2(float y, float x)
{
    const float ax = fabsf(x), ay = fabsf(y);
    const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    const float a = mn / (mx + 1e-20f), s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0) r = 3.14159274f - r;
    return y < 0 ? -r : r;
}

static void fir_lowpass(float *h, int taps, float fc_hz, float fs_hz)
{
    const float fc = fc_hz / fs_hz, M = taps - 1;
    float sum = 0;
    for (int n = 0; n < taps; n++) {
        const float x = n - M / 2.0f;
        const float s = fabsf(x) < 1e-6f ? 2.0f * fc : sinf(2.0f * (float)M_PI * fc * x) / ((float)M_PI * x);
        const float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * n / M) + 0.08f * cosf(4.0f * (float)M_PI * n / M);
        h[n] = s * w;
        sum += h[n];
    }
    for (int n = 0; n < taps; n++) h[n] /= sum;
}

static void bq_lowpass(biquad_t *b, float fc, float fs, float q)
{
    const float w0 = 2.0f * (float)M_PI * fc / fs, c = cosf(w0), al = sinf(w0) / (2.0f * q);
    const float a0 = 1.0f + al;
    b->b0 = (1.0f - c) / 2.0f / a0;
    b->b1 = (1.0f - c) / a0;
    b->b2 = b->b0;
    b->a1 = -2.0f * c / a0;
    b->a2 = (1.0f - al) / a0;
    b->z1 = b->z2 = 0;
}

static inline float bq_run(biquad_t *b, float x)
{
    const float y = b->b0 * x + b->z1;
    b->z1 = b->b1 * x - b->a1 * y + b->z2;
    b->z2 = b->b2 * x - b->a2 * y;
    return y;
}

static void rot_set(rot_t *r, float hz, float fs)
{
    const float w = 2.0f * (float)M_PI * hz / fs;
    r->cre = cosf(w); r->sim = sinf(w);
    r->re = 1; r->im = 0;
}
static inline void rot_step(rot_t *r)
{
    const float re = r->re * r->cre - r->im * r->sim;
    r->im = r->re * r->sim + r->im * r->cre;
    r->re = re;
}
static inline void rot_norm(rot_t *r)
{
    const float k = 1.0f / sqrtf(r->re * r->re + r->im * r->im);
    r->re *= k; r->im *= k;
}

/* ------------------------------------------------------------------------------------------ */
/* demodulator state                                                                          */
/* ------------------------------------------------------------------------------------------ */

static float s_h_wfm[WFM_TAPS], s_h_ch[CH_TAPS];
static float s_hist_r[2][2 * WFM_TAPS];       /* [0]=I (or discriminator), [1]=Q, doubled ring */
static int   s_hpos, s_dcnt;

static demod_mode_t s_mode = MODE_COUNT;
static biquad_t s_ch[2][2];                  /* channel filter: [I/Q][section] */
static biquad_t s_alp[2];                    /* audio low-pass (NFM) */
static rot_t s_pre, s_post;
static bool s_has_pre, s_has_post;
static float s_prev_i, s_prev_q;             /* discriminator memory */
static float s_deemph_y, s_deemph_a;
static float s_am_avg, s_agc_env;
static float s_gate = 1.0f;
static int   s_hold;

static void configure(demod_mode_t m)
{
    float fc = 0, pre = 0, post = 0;
    s_has_pre = s_has_post = false;
    memset(s_hist_r, 0, sizeof s_hist_r);
    s_hpos = s_dcnt = 0;
    s_prev_i = s_prev_q = 0;
    s_am_avg = 0.01f; s_agc_env = 1e-4f;
    switch (m) {
    case MODE_NFM: fc = 7500; break;
    case MODE_AM:  fc = 4500; break;
    case MODE_USB: fc = 1450; pre = 1500; post = 1500; break;
    case MODE_LSB: fc = 1450; pre = -1500; post = -1500; break;
    case MODE_CW:  fc = 200;  post = 700; break;
    default: break;
    }
    if (m != MODE_WFM) {
        for (int c = 0; c < 2; c++) {
            bq_lowpass(&s_ch[c][0], fc, AUDIO_RATE, 0.5412f);
            bq_lowpass(&s_ch[c][1], fc, AUDIO_RATE, 1.3066f);
        }
        bq_lowpass(&s_alp[0], 3500, AUDIO_RATE, 0.7071f);
        bq_lowpass(&s_alp[1], 3500, AUDIO_RATE, 0.7071f);
        if (pre != 0) { rot_set(&s_pre, pre, AUDIO_RATE); s_has_pre = true; }
        if (post != 0) { rot_set(&s_post, post, AUDIO_RATE); s_has_post = true; }
    }
    s_mode = m;
}

/* One 48 kS/s complex sample (non-WFM modes) -> audio sample */
static inline float demod_narrow(float i, float q, float *pw)
{
    if (s_has_pre) {
        const float c = s_pre.re, s = s_pre.im;       /* x * conj(pre) */
        const float ni = i * c + q * s, nq = q * c - i * s;
        i = ni; q = nq;
        rot_step(&s_pre);
    }
    i = bq_run(&s_ch[0][1], bq_run(&s_ch[0][0], i));
    q = bq_run(&s_ch[1][1], bq_run(&s_ch[1][0], q));
    *pw += i * i + q * q;

    float a;
    switch (s_mode) {
    case MODE_NFM: {
        const float re = i * s_prev_i + q * s_prev_q, im = q * s_prev_i - i * s_prev_q;
        s_prev_i = i; s_prev_q = q;
        a = fast_atan2(im, re) * 1.5278f * 0.8f;        /* +-5 kHz deviation at 48 kS/s -> +-0.8 */
        a = bq_run(&s_alp[1], bq_run(&s_alp[0], a));
        break;
    }
    case MODE_AM: {
        const float mag = sqrtf(i * i + q * q);
        s_am_avg += (mag - s_am_avg) * 0.0001f;
        a = (mag - s_am_avg) / (s_am_avg + 1e-6f) * 0.7f;
        break;
    }
    default: {                                           /* USB / LSB / CW */
        float oi = i;
        if (s_has_post) {
            oi = i * s_post.re - q * s_post.im;          /* Re{ y * post } */
            rot_step(&s_post);
        }
        const float aa = fabsf(oi);
        if (aa > s_agc_env) s_agc_env = aa; else s_agc_env *= 0.99997f;
        float g = 0.3f / (s_agc_env + 1e-7f);
        if (g > 3000.0f) g = 3000.0f;
        a = oi * g;
        break;
    }
    }
    return a;
}

/* ------------------------------------------------------------------------------------------ */
/* main demodulator task                                                                      */
/* ------------------------------------------------------------------------------------------ */

static float s_out48[BLK_PAIRS / DEC + 8];

/* Demodulate n pairs of 192 kS/s IQ -> returns number of 48 kS/s audio samples in s_out48 */
static int process(const int16_t *iq, int n, float *pw_out)
{
    int no = 0;
    float pw = 0;
    if (s_mode == MODE_WFM) {
        const float da = s_deemph_a;
        for (int k = 0; k < n; k++) {
            const float i = iq[2 * k] * IQ_SCALE, q = iq[2 * k + 1] * IQ_SCALE;
            pw += i * i + q * q;
            const float re = i * s_prev_i + q * s_prev_q, im = q * s_prev_i - i * s_prev_q;
            s_prev_i = i; s_prev_q = q;
            const float d = fast_atan2(im, re) * (1.0f / 2.45f);    /* 75 kHz at 192 kS/s = 2.45 rad */
            const int p = s_hpos;
            s_hist_r[0][p] = s_hist_r[0][p + WFM_TAPS] = d;
            if (++s_hpos == WFM_TAPS) s_hpos = 0;
            if (++s_dcnt < DEC) continue;
            s_dcnt = 0;
            const float *hh = &s_hist_r[0][p + WFM_TAPS];
            float acc = 0;
            for (int t = 0; t < WFM_TAPS; t++) acc += s_h_wfm[t] * hh[-t];
            s_deemph_y += da * (acc - s_deemph_y);
            s_out48[no++] = s_deemph_y;
        }
        *pw_out = pw / (n ? n : 1);
        return no;
    }

    /* narrow modes: complex decimating FIR to 48 kS/s, then channel filter + demodulation */
    float pwn = 0;
    for (int k = 0; k < n; k++) {
        const float i = iq[2 * k] * IQ_SCALE, q = iq[2 * k + 1] * IQ_SCALE;
        const int p = s_hpos;
        s_hist_r[0][p] = s_hist_r[0][p + CH_TAPS] = i;
        s_hist_r[1][p] = s_hist_r[1][p + CH_TAPS] = q;
        if (++s_hpos == CH_TAPS) s_hpos = 0;
        if (++s_dcnt < DEC) continue;
        s_dcnt = 0;
        const float *hi = &s_hist_r[0][p + CH_TAPS], *hq = &s_hist_r[1][p + CH_TAPS];
        float ai = 0, aq = 0;
        for (int t = 0; t < CH_TAPS; t++) { ai += s_h_ch[t] * hi[-t]; aq += s_h_ch[t] * hq[-t]; }
        s_out48[no++] = demod_narrow(ai, aq, &pwn);
    }
    if (s_has_pre) rot_norm(&s_pre);
    if (s_has_post) rot_norm(&s_post);
    *pw_out = no ? pwn / no : 0;
    return no;
}

/* adaptive linear-interpolation resampler 48 kS/s (nominal) -> I2S clock, regulated by the audio buffer fill */
static float s_rs_pos, s_rs_prev;
static int16_t s_stereo[2 * (BLK_PAIRS / DEC + 64) * 2];

static void demod_task(void *arg)
{
    static int16_t buf[2 * BLK_PAIRS];
    uint8_t carry[4]; int ncarry = 0;
    float lvl = 1e-12f;

    fir_lowpass(s_h_wfm, WFM_TAPS, 13000, 192000);
    fir_lowpass(s_h_ch, CH_TAPS, 14000, 192000);
    configure(MODE_WFM);

    while (1) {
        const demod_mode_t want = s_mode_req;
        if (want != s_mode) configure(want);
        s_deemph_a = 1.0f - expf(-1.0f / ((float)s_deemph_us * 1e-6f * AUDIO_RATE));

        /* read a whole number of IQ pairs */
        if (ncarry) memcpy(buf, carry, ncarry);
        size_t got = rsp1_read_iq((uint8_t *)buf + ncarry, sizeof(buf) - ncarry, pdMS_TO_TICKS(50));
        size_t total = got + ncarry;
        ncarry = total & 3;
        if (ncarry) memcpy(carry, (uint8_t *)buf + (total & ~3u), ncarry);
        int pairs = total / 4;
        if (pairs <= 0) { vTaskDelay(1); continue; }

        float pw;
        const int no = process(buf, pairs, &pw);

        /* level / squelch */
        lvl += (pw - lvl) * 0.15f;
        const float db = 10.0f * log10f(lvl + 1e-12f);
        s_level_db = db;
        bool open = true;
        if (s_squelch > 0) {
            const float thr = -90.0f + 0.7f * s_squelch;
            if (db > thr + (s_sq_open ? -2.0f : 0.0f)) { open = true; s_hold = 8; }
            else open = s_hold-- > 0;
        }
        s_sq_open = open;

        /* resample + volume + gate */
        const float vol = (s_mute ? 0.0f : (float)s_volume / 100.0f);
        const float vgain = vol * vol * 0.9f * 32767.0f;
        const float target = open ? 1.0f : 0.0f;
        const int fill = (int)(xStreamBufferBytesAvailable(s_asb) / 4);
        float err = (float)(fill - ASB_TARGET) / ASB_TARGET;
        if (err > 1) err = 1; else if (err < -1) err = -1;
        const float step = 1.0f + 0.004f * err;
        int nf = 0;
        for (int k = 0; k < no; k++) {
            const float x = s_out48[k];
            while (s_rs_pos < 1.0f && nf < (int)(sizeof s_stereo / 4) - 1) {
                float y = s_rs_prev + (x - s_rs_prev) * s_rs_pos;
                s_rs_pos += step;
                s_gate += (target - s_gate) * 0.01f;
                y *= vgain * s_gate;
                if (y > 32767.0f) y = 32767.0f; else if (y < -32767.0f) y = -32767.0f;
                s_stereo[2 * nf] = s_stereo[2 * nf + 1] = (int16_t)y;
                nf++;
            }
            s_rs_pos -= 1.0f;
            s_rs_prev = x;
        }
        if (nf && xStreamBufferSpacesAvailable(s_asb) >= (size_t)nf * 4) {
            xStreamBufferSend(s_asb, s_stereo, (size_t)nf * 4, 0);
        }
    }
}

/* I2S feeder: paced by the I2S DMA (blocking write), plays silence on underrun */
static void audio_task(void *arg)
{
    static int16_t blk[2 * I2S_BLOCK];
    bool primed = false, amp = false;
    int silent_blocks = 0;
    while (1) {
        size_t fill = xStreamBufferBytesAvailable(s_asb) / 4;
        if (!primed && fill >= ASB_TARGET / 2) primed = true;
        if (primed && fill >= I2S_BLOCK) {
            xStreamBufferReceive(s_asb, blk, I2S_BLOCK * 4, 0);
            silent_blocks = 0;
            if (!amp) { board_audio_amp(true); amp = true; }
        } else {
            memset(blk, 0, sizeof blk);
            if (primed) primed = false;
            if (++silent_blocks > 150 && amp) { board_audio_amp(false); amp = false; }   /* 1.5 s without audio */
        }
        if (board_audio_write(blk, I2S_BLOCK, pdMS_TO_TICKS(200)) != ESP_OK) vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void demod_init(void)
{
    s_asb = xStreamBufferCreate(ASB_FRAMES * 4, 1);
    if (!s_asb) { ESP_LOGE(TAG, "no memory for audio buffer"); return; }
    xTaskCreatePinnedToCore(demod_task, "demod", 6144, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(audio_task, "audio", 4096, NULL, 7, NULL, 0);
}

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/message_buffer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "spectrum.h"

#define N       1024
#define LOGN    10
#define AVG     4

static const char *TAG = "spectrum";

static float *s_re, *s_im, *s_cos, *s_sin, *s_win, *s_acc;
static uint16_t *s_rev;
static int8_t *s_snap;
static float s_norm;
static volatile bool s_want;
static volatile bool s_enabled;
static volatile size_t s_fill;
static TaskHandle_t s_task;
static MessageBufferHandle_t s_mb;

void spec_feed_cs8(const int8_t *iq, size_t n_pairs)
{
    if (!s_want) return;
    size_t fill = s_fill;
    size_t n = N - fill;
    if (n > n_pairs) n = n_pairs;
    memcpy(s_snap + 2 * fill, iq, 2 * n);
    fill += n;
    s_fill = fill;
    if (fill >= N) {
        s_want = false;
        xTaskNotifyGive(s_task);
    }
}

static void fft(float *re, float *im)
{
    for (int i = 0; i < N; i++) {
        int j = s_rev[i];
        if (j > i) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int size = 2; size <= N; size <<= 1) {
        const int half = size >> 1, step = N / size;
        for (int s = 0; s < N; s += size) {
            for (int k = 0; k < half; k++) {
                const float wr = s_cos[k * step], wi = s_sin[k * step];
                const int a = s + k, b = a + half;
                const float tr = re[b] * wr - im[b] * wi;
                const float ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr;        im[a] += ti;
            }
        }
    }
}

static void spec_task(void *arg)
{
    static uint8_t row[SPEC_BINS];
    while (1) {
        if (!s_enabled) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        memset(s_acc, 0, N * sizeof(float));
        bool ok = true;
        for (int k = 0; k < AVG && ok; k++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            s_fill = 0;
            s_want = true;
            if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0) {
                s_want = false;
                ok = false;
                break;
            }
            /* remove the ADC DC offset so the centre bin is not a permanent spike */
            int sumi = 0, sumq = 0;
            for (int i = 0; i < N; i++) { sumi += s_snap[2 * i]; sumq += s_snap[2 * i + 1]; }
            const float mi = (float)sumi / N, mq = (float)sumq / N;
            for (int i = 0; i < N; i++) {
                s_re[i] = ((float)s_snap[2 * i] - mi) * (1.0f / 128.0f) * s_win[i];
                s_im[i] = ((float)s_snap[2 * i + 1] - mq) * (1.0f / 128.0f) * s_win[i];
            }
            fft(s_re, s_im);
            for (int i = 0; i < N; i++) s_acc[i] += s_re[i] * s_re[i] + s_im[i] * s_im[i];
        }
        if (!ok) continue;
        for (int x = 0; x < SPEC_BINS; x++) {
            const float p = s_acc[(x + N / 2) & (N - 1)] * (1.0f / AVG) * s_norm;
            const float db = 10.0f * log10f(p + 1e-13f);
            int v = (int)((db + 120.0f) * (255.0f / 120.0f) + 0.5f);
            row[x] = v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v);
        }
        xMessageBufferSend(s_mb, row, SPEC_BINS, 0);
    }
}

size_t spec_read_row(uint8_t *row, TickType_t wait)
{
    return xMessageBufferReceive(s_mb, row, SPEC_BINS, wait);
}

void spec_enable(bool on)
{
    if (on) xMessageBufferReset(s_mb);
    s_enabled = on;
    if (!on) s_want = false;
}

esp_err_t spec_init(void)
{
    s_re = heap_caps_malloc(N * sizeof(float), MALLOC_CAP_INTERNAL);
    s_im = heap_caps_malloc(N * sizeof(float), MALLOC_CAP_INTERNAL);
    s_cos = heap_caps_malloc(N / 2 * sizeof(float), MALLOC_CAP_INTERNAL);
    s_sin = heap_caps_malloc(N / 2 * sizeof(float), MALLOC_CAP_INTERNAL);
    s_win = heap_caps_malloc(N * sizeof(float), MALLOC_CAP_INTERNAL);
    s_acc = heap_caps_malloc(N * sizeof(float), MALLOC_CAP_INTERNAL);
    s_rev = heap_caps_malloc(N * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
    s_snap = heap_caps_malloc(2 * N, MALLOC_CAP_INTERNAL);
    s_mb = xMessageBufferCreate(3 * (SPEC_BINS + 4));
    if (!s_re || !s_im || !s_cos || !s_sin || !s_win || !s_acc || !s_rev || !s_snap || !s_mb) {
        ESP_LOGE(TAG, "out of memory");
        return ESP_ERR_NO_MEM;
    }
    double wsum = 0;
    for (int i = 0; i < N; i++) {
        /* 4-term Blackman-Harris */
        const double a = 2.0 * M_PI * i / (N - 1);
        const double w = 0.35875 - 0.48829 * cos(a) + 0.14128 * cos(2 * a) - 0.01168 * cos(3 * a);
        s_win[i] = (float)w;
        wsum += w;
        int r = 0;
        for (int b = 0; b < LOGN; b++) if (i & (1 << b)) r |= 1 << (LOGN - 1 - b);
        s_rev[i] = (uint16_t)r;
    }
    for (int i = 0; i < N / 2; i++) {
        s_cos[i] = (float)cos(2.0 * M_PI * i / N);
        s_sin[i] = (float)-sin(2.0 * M_PI * i / N);
    }
    /* a full-scale complex tone (amplitude 1) gives 0 dBFS */
    s_norm = (float)(1.0 / (wsum * wsum));
    xTaskCreatePinnedToCore(spec_task, "spec", 4096, NULL, 3, &s_task, 0);
    return ESP_OK;
}

/*
 * SDRplay RSP1 (Mirics MSi2500 USB bridge + MSi001 tuner, VID 1df7 / PID 2500) host driver for ESP-IDF.
 *
 * Protocol (as implemented by the Linux msi2500 / msi001 drivers):
 *  - vendor control OUT requests: bRequest = cmd, wValue = data[15:0], wIndex = data[31:16]
 *      0x41 WREG (ADC/PLL registers; reg 9 forwards a 24 bit word to the MSi001 tuner SPI)
 *      0x43 START_STREAMING, 0x45 STOP_STREAMING
 *  - interface 0, alt 1: isochronous IN endpoint 0x81, 3x1024 bytes per micro-frame max
 *  - each 1024 byte block: 4 byte sequence number, 12 bytes garbage, 1008 bytes of IQ samples
 */
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "usb/usb_host.h"
#include "usb/usb_helpers.h"
#include "rsp1.h"
#include "dsp.h"
#include "spectrum.h"

static const char *TAG = "rsp1";

#define RSP1_VID            0x1df7
#define RSP1_PID            0x2500
#define EP_ISO_IN           0x81
#define INTF_NUM            0
#ifndef RSP1_ALT
#define RSP1_ALT            1   /* 1 = isoc 3x1024, 2 = isoc 1x1024 */
#endif
#define ALT_STREAM          RSP1_ALT

#define CMD_WREG            0x41
#define CMD_START_STREAMING 0x43
#define CMD_STOP_STREAMING  0x45

/* 8 bit IQ, 504 samples per 1024 byte block. ADC rate (IQ pairs / s) is selectable: 1.536, 3.072 or 6.144 MS/s */
#define DEFAULT_ADC_RATE    1536000u
#define F_REF               24000000u

//#define RSP1_DUMP 1
#define ISO_PKT_SIZE        1024
#define ISO_MULT            3             /* high-bandwidth: transactions per micro-frame */
#define ISO_PKT_MAX         (ISO_MULT * ISO_PKT_SIZE)
#define ISO_PKTS            8             /* micro-frames per transfer (1 ms) */
#define NUM_ISO_XFERS       4
#define BLOCK_HDR           16
#define BLOCK_PAYLOAD       1008

#define STREAM_BUF_BYTES    (24 * 1024)

typedef struct {
    usb_host_client_handle_t client;
    usb_device_handle_t      dev;
    uint8_t                  dev_addr;
    bool                     present;
    bool                     gone;          /* DEV_GONE seen, cleanup pending in client task */
    bool                     streaming;
    atomic_bool              stopping;
    atomic_int               inflight;
    bool                     intf_claimed;

    SemaphoreHandle_t        api_lock;      /* serialises public API */
    SemaphoreHandle_t        ctrl_lock;     /* serialises EP0 */
    SemaphoreHandle_t        ctrl_done;
    usb_transfer_t          *ctrl_xfer;
    usb_transfer_t          *iso[NUM_ISO_XFERS];

    StreamBufferHandle_t     sb;
    dsp_dec_t                dsp;
    int16_t                  outbuf[2 * (ISO_PKTS * ISO_MULT * 504 / 8 + 16)];

    uint16_t vid, pid;
    uint32_t freq;
    int lna, mixer, if_gain, bw_idx;
    uint32_t adc_rate;
    int32_t  ch_offset;

    uint32_t next_seq;
    int64_t  last_data_us;
    uint32_t dump_cnt;
    bool     seq_valid;
    rsp1_status_t st;
    int64_t  last_log_us;
    uint32_t log_ok, log_err, log_empty;
} rsp1_t;

static rsp1_t s;

/* ------------------------------------------------------------------------------------------- */
/* control transfers                                                                           */
/* ------------------------------------------------------------------------------------------- */

static void ctrl_cb(usb_transfer_t *t)
{
    xSemaphoreGive((SemaphoreHandle_t)t->context);
}

static esp_err_t ctrl_send(uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex)
{
    if (!s.present || s.dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s.ctrl_lock, portMAX_DELAY);
    usb_transfer_t *t = s.ctrl_xfer;
    usb_setup_packet_t *sp = (usb_setup_packet_t *)t->data_buffer;
    sp->bmRequestType = bmRequestType;
    sp->bRequest = bRequest;
    sp->wValue = wValue;
    sp->wIndex = wIndex;
    sp->wLength = 0;
    t->num_bytes = sizeof(usb_setup_packet_t);
    t->device_handle = s.dev;
    t->bEndpointAddress = 0;
    t->callback = ctrl_cb;
    t->context = s.ctrl_done;
    t->timeout_ms = 1000;
    xSemaphoreTake(s.ctrl_done, 0);            /* drain */
    esp_err_t err = usb_host_transfer_submit_control(s.client, t);
    if (err == ESP_OK) {
        if (xSemaphoreTake(s.ctrl_done, pdMS_TO_TICKS(1500)) != pdTRUE) {
            err = ESP_ERR_TIMEOUT;
        } else if (t->status != USB_TRANSFER_STATUS_COMPLETED) {
            ESP_LOGW(TAG, "ctrl req %02x/%02x failed, status %d", bmRequestType, bRequest, t->status);
            err = ESP_FAIL;
        }
    }
    xSemaphoreGive(s.ctrl_lock);
    return err;
}

static esp_err_t wreg(uint32_t data)
{
    return ctrl_send(0x40 /* OUT | VENDOR | DEVICE */, CMD_WREG, data & 0xffff, data >> 16);
}

static esp_err_t cmd(uint8_t c)
{
    return ctrl_send(0x40, c, 0, 0);
}

/* ------------------------------------------------------------------------------------------- */
/* MSi001 tuner (24 bit words forwarded through MSi2500 register 9)                            */
/* ------------------------------------------------------------------------------------------- */

static esp_err_t tuner_wreg(uint32_t w24)
{
    return wreg(0x09 | (w24 << 8));
}

static uint32_t gcd_u32(uint32_t a, uint32_t b)
{
    while (b) { uint32_t t = a % b; a = b; b = t; }
    return a;
}

static esp_err_t tuner_set_gain(int lna, int mixer, int if_gain)
{
    uint32_t reg = 1u << 0;
    reg |= (uint32_t)(59 - if_gain) << 4;
    reg |= 0u << 10;
    reg |= (uint32_t)(1 - mixer) << 12;
    reg |= (uint32_t)(1 - lna) << 13;
    reg |= 4u << 14;
    reg |= 0u << 17;
    return tuner_wreg(reg);
}

static esp_err_t tuner_apply(void)
{
    static const struct { uint32_t rf; uint8_t mode; uint8_t div_lo; } band_lut[] = {
        { 50000000, 0xe1, 16 },   /* AM_MODE2, antenna 2 */
        { 108000000, 0x42, 32 },  /* VHF_MODE */
        { 330000000, 0x44, 16 },  /* B3_MODE */
        { 960000000, 0x48,  4 },  /* B45_MODE */
        { 0xffffffffu, 0x50, 2 }, /* BL_MODE */
    };
    /* MSi001 IF filter: 0..7 = 200k 300k 600k 1.536M 5M 6M 7M 8M */
    const uint32_t f_rf = s.freq;
    uint8_t mode = 0, div_lo = 0;
    for (size_t i = 0; i < sizeof(band_lut) / sizeof(band_lut[0]); i++) {
        if (f_rf <= band_lut[i].rf) { mode = band_lut[i].mode; div_lo = band_lut[i].div_lo; break; }
    }
    const uint32_t filter_mode = 0x03;                  /* zero IF */
    const uint64_t f_if1 = (mode & 1) ? 5ull * F_REF : 0;   /* AM mode is up-converted */

    /* Fractional-N PLL */
    const uint32_t pre_n = 4;
    uint64_t f_vco = ((uint64_t)f_rf + f_if1) * div_lo;
    uint32_t div_n = (uint32_t)(f_vco / (pre_n * F_REF));
    uint32_t k = (uint32_t)(f_vco % (pre_n * F_REF));
    uint32_t k_thresh = (pre_n * F_REF) / div_lo;
    uint32_t k_frac = (uint32_t)((uint64_t)k * k_thresh / (pre_n * F_REF));
    uint32_t g = gcd_u32(k_thresh, k_frac);
    k_thresh /= g;
    k_frac /= g;
    uint32_t div = (k_thresh + 4094) / 4095;           /* force into 12 bit registers */
    k_thresh = (k_thresh + div / 2) / div;
    k_frac = (k_frac + div / 2) / div;

    ESP_LOGD(TAG, "tune f_rf=%lu mode=%02x div_lo=%u div_n=%lu k_thresh=%lu k_frac=%lu",
             (unsigned long)f_rf, mode, div_lo, (unsigned long)div_n, (unsigned long)k_thresh, (unsigned long)k_frac);

    esp_err_t e;
    if ((e = tuner_wreg(0x00000e)) != ESP_OK) return e;
    if ((e = tuner_wreg(0x000003)) != ESP_OK) return e;

    uint32_t reg = 0;
    reg |= (uint32_t)mode << 4;
    reg |= filter_mode << 12;
    reg |= (uint32_t)(s.bw_idx & 7) << 14;
    reg |= 0x02u << 17;
    if ((e = tuner_wreg(reg)) != ESP_OK) return e;

    reg = 5u | (k_thresh << 4) | (1u << 19) | (1u << 21);
    if ((e = tuner_wreg(reg)) != ESP_OK) return e;

    reg = 2u | (k_frac << 4) | (div_n << 16);
    if ((e = tuner_wreg(reg)) != ESP_OK) return e;

    if ((e = tuner_set_gain(s.lna, s.mixer, s.if_gain)) != ESP_OK) return e;

    reg = 6u | (63u << 4) | (4095u << 10);
    return tuner_wreg(reg);
}

/* ------------------------------------------------------------------------------------------- */
/* MSi2500 ADC / PLL                                                                           */
/* ------------------------------------------------------------------------------------------- */

static esp_err_t adc_setup(void)
{
    const uint32_t reg7 = 0x000c9407;   /* 504 samples per block, 8 bit  */
    const uint32_t f_sr = s.adc_rate;
    const uint32_t pre_n = 2, lo_out = 12;
    uint32_t reg3 = 0x01000303, reg4 = 0x00000004;

    if (f_sr < 6000000) reg3 |= 0x1u << 20;
    else if (f_sr < 7000000) reg3 |= 0x5u << 20;
    else if (f_sr < 8500000) reg3 |= 0x9u << 20;
    else reg3 |= 0xdu << 20;

    uint32_t div_out, f_vco = 0;
    for (div_out = 4; div_out < 16; div_out += 2) {
        f_vco = f_sr * div_out * lo_out;
        if (f_vco >= 202000000u) break;
    }
    uint32_t div_n = f_vco / (pre_n * F_REF);
    uint32_t k = f_vco % (pre_n * F_REF);
    uint32_t k_cw = (uint32_t)((uint64_t)k * 0x200000 / (pre_n * F_REF));

    reg3 |= div_n << 16;
    reg3 |= (div_out / 2 - 1) << 10;
    reg3 |= ((k_cw >> 20) & 1u) << 15;
    reg4 |= (k_cw & 0x0fffffu) << 8;

    ESP_LOGI(TAG, "ADC %lu Hz: f_vco=%lu div_n=%lu div_out=%lu reg3=%08lx reg4=%08lx",
             (unsigned long)f_sr, (unsigned long)f_vco, (unsigned long)div_n, (unsigned long)div_out,
             (unsigned long)reg3, (unsigned long)reg4);

    static const uint32_t seq[] = { 0x00608008, 0x00000c05, 0x00020000, 0x00480102, 0x00f38008 };
    esp_err_t e;
    for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        if ((e = wreg(seq[i])) != ESP_OK) return e;
    }
    if ((e = wreg(reg7)) != ESP_OK) return e;
    if ((e = wreg(reg4)) != ESP_OK) return e;
    return wreg(reg3);
}

/* ------------------------------------------------------------------------------------------- */
/* isochronous streaming                                                                       */
/* ------------------------------------------------------------------------------------------- */

static void iso_cb(usb_transfer_t *t)
{
    if (atomic_load(&s.stopping) || t->status == USB_TRANSFER_STATUS_CANCELED ||
        t->status == USB_TRANSFER_STATUS_NO_DEVICE) {
        atomic_fetch_sub(&s.inflight, 1);
        return;
    }

    if (t->status != USB_TRANSFER_STATUS_COMPLETED) {
        s.st.usb_errs++;
        ESP_EARLY_LOGW(TAG, "iso transfer status %d", t->status);
    }
    size_t out_pairs = 0;
    for (int i = 0; i < t->num_isoc_packets; i++) {
        usb_isoc_packet_desc_t *pd = &t->isoc_packet_desc[i];
        if (pd->status == USB_TRANSFER_STATUS_COMPLETED) {
            if (pd->actual_num_bytes < ISO_PKT_SIZE) {
                s.st.pkts_empty++; s.log_empty++;
                continue;
            }
            s.st.pkts_ok++; s.log_ok++;
            const uint8_t *p = t->data_buffer + (size_t)i * ISO_PKT_MAX;
            int blocks = pd->actual_num_bytes / ISO_PKT_SIZE;
            for (int b = 0; b < blocks; b++, p += ISO_PKT_SIZE) {
                uint32_t seq = p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
                if (s.seq_valid && seq != s.next_seq) {
                    uint32_t d = seq - s.next_seq;
                    if (d < 100000000u) s.st.samples_lost += d;   /* huge jumps = device counter restart */
                }
#ifdef RSP1_DUMP
                if (s.dump_cnt++ % 3000 == 0) {
                    ESP_LOG_BUFFER_HEX_LEVEL(TAG, p, 64, ESP_LOG_INFO);
                }
#endif
                s.seq_valid = true;
                s.next_seq = seq + 504;
                spec_feed_cs8((const int8_t *)(p + BLOCK_HDR), 504);
                out_pairs += dsp_process_cs8(&s.dsp, (const int8_t *)(p + BLOCK_HDR), 504, s.outbuf + 2 * out_pairs);
                s.st.bytes += BLOCK_PAYLOAD;
            }
        } else if (pd->status != USB_TRANSFER_STATUS_SKIPPED) {
            s.st.pkts_err++; s.log_err++;
        } else {
            s.st.pkts_empty++; s.log_empty++;
        }
    }

    if (out_pairs) {
        s.last_data_us = esp_timer_get_time();
        size_t bytes = out_pairs * 4;
        if (xStreamBufferSpacesAvailable(s.sb) >= bytes) {
            xStreamBufferSend(s.sb, s.outbuf, bytes, 0);
        } else {
            s.st.ring_drops++;
        }
    }

    int64_t now = esp_timer_get_time();
    if (now - s.last_log_us > 2000000) {
        ESP_LOGI(TAG, "heap free=%u min=%u | iso: ok=%lu empty=%lu err=%lu lost=%lu drops=%lu", (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
                 (unsigned long)s.log_ok, (unsigned long)s.log_empty, (unsigned long)s.log_err,
                 (unsigned long)s.st.samples_lost, (unsigned long)s.st.ring_drops);
        s.log_ok = s.log_err = s.log_empty = 0;
        s.last_log_us = now;
    }

    /* resubmit */
    t->num_bytes = ISO_PKTS * ISO_PKT_MAX;
    for (int i = 0; i < ISO_PKTS; i++) {
        t->isoc_packet_desc[i].num_bytes = ISO_PKT_MAX;
    }
    esp_err_t se = usb_host_transfer_submit(t);
    if (se != ESP_OK) {
        ESP_EARLY_LOGW(TAG, "iso resubmit failed: %s", esp_err_to_name(se));
        atomic_fetch_sub(&s.inflight, 1);
    }
}

static void iso_free(void)
{
    for (int i = 0; i < NUM_ISO_XFERS; i++) {
        if (s.iso[i]) {
            usb_host_transfer_free(s.iso[i]);
            s.iso[i] = NULL;
        }
    }
}

static esp_err_t iso_alloc(void)
{
    for (int i = 0; i < NUM_ISO_XFERS; i++) {
        if (s.iso[i]) continue;
        esp_err_t e = usb_host_transfer_alloc(ISO_PKTS * ISO_PKT_MAX, ISO_PKTS, &s.iso[i]);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "iso transfer alloc failed: %s", esp_err_to_name(e));
            return e;
        }
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------------------------------- */
/* public API                                                                                  */
/* ------------------------------------------------------------------------------------------- */

static esp_err_t stop_locked(void)
{
    /* Same order as the Linux msi2500 driver: kill the URBs, wait, STOP_STREAMING, then put the ADC/USB IF to sleep.
     * The interface stays claimed (alt 1) so a restart only has to resubmit the transfers. */
    if (!s.streaming) return ESP_OK;
    atomic_store(&s.stopping, true);
    spec_enable(false);
    if (s.present) {
        usb_host_endpoint_halt(s.dev, EP_ISO_IN);
        usb_host_endpoint_flush(s.dev, EP_ISO_IN);
    }
    for (int i = 0; i < 200 && atomic_load(&s.inflight) > 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (atomic_load(&s.inflight) > 0) {
        ESP_LOGW(TAG, "%d iso transfers still in flight at stop", atomic_load(&s.inflight));
    }
    if (s.present) {
        usb_host_endpoint_clear(s.dev, EP_ISO_IN);
        vTaskDelay(pdMS_TO_TICKS(20));
        cmd(CMD_STOP_STREAMING);
        wreg(0x01000003);        /* sleep USB IF / ADC */
    }
    s.streaming = false;
    ESP_LOGI(TAG, "streaming stopped");
    return ESP_OK;
}

esp_err_t rsp1_stop(void)
{
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    esp_err_t e = stop_locked();
    xSemaphoreGive(s.api_lock);
    return e;
}

esp_err_t rsp1_start(void)
{
    esp_err_t e = ESP_OK;
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    if (!s.present) { e = ESP_ERR_INVALID_STATE; goto out; }
    if (s.streaming) goto out;

    if ((e = tuner_apply()) != ESP_OK) { ESP_LOGE(TAG, "tuner setup failed"); goto out; }
    if ((e = adc_setup()) != ESP_OK) { ESP_LOGE(TAG, "ADC setup failed"); goto out; }

    /* claim interface (allocates endpoint 0x81 of alt setting 1) + switch device to that alt setting */
    if (!s.intf_claimed) {
        if ((e = usb_host_interface_claim(s.client, s.dev, INTF_NUM, ALT_STREAM)) != ESP_OK) {
            ESP_LOGE(TAG, "interface claim failed: %s", esp_err_to_name(e));
            goto out;
        }
        s.intf_claimed = true;
    }
    if ((e = ctrl_send(0x01, USB_B_REQUEST_SET_INTERFACE, ALT_STREAM, INTF_NUM)) != ESP_OK) {
        ESP_LOGE(TAG, "SET_INTERFACE failed");
        goto fail;
    }
    if ((e = iso_alloc()) != ESP_OK) goto fail;
    ESP_LOGI(TAG, "iso buffers allocated, free heap %u", (unsigned)esp_get_free_heap_size());

    dsp_init(&s.dsp, s.adc_rate / 384000);
    dsp_set_offset(&s.dsp, s.ch_offset, s.adc_rate);
    xStreamBufferReset(s.sb);
    spec_enable(true);
    s.seq_valid = false;
    s.st.pkts_ok = s.st.pkts_err = s.st.pkts_empty = s.st.samples_lost = s.st.ring_drops = 0;
    s.st.bytes = 0;
    s.last_log_us = esp_timer_get_time();
    s.last_data_us = s.last_log_us;
    atomic_store(&s.stopping, false);
    atomic_store(&s.inflight, 0);

    for (int i = 0; i < NUM_ISO_XFERS; i++) {
        usb_transfer_t *t = s.iso[i];
        t->device_handle = s.dev;
        t->bEndpointAddress = EP_ISO_IN;
        t->callback = iso_cb;
        t->context = NULL;
        t->num_bytes = ISO_PKTS * ISO_PKT_MAX;
        for (int p = 0; p < ISO_PKTS; p++) t->isoc_packet_desc[p].num_bytes = ISO_PKT_MAX;
        atomic_fetch_add(&s.inflight, 1);
        if ((e = usb_host_transfer_submit(t)) != ESP_OK) {
            atomic_fetch_sub(&s.inflight, 1);
            ESP_LOGE(TAG, "iso submit %d failed: %s", i, esp_err_to_name(e));
            s.streaming = true;       /* so stop_locked() cleans up */
            stop_locked();
            goto out;
        }
    }
    if ((e = cmd(CMD_START_STREAMING)) != ESP_OK) {
        s.streaming = true;
        stop_locked();
        goto out;
    }
    s.streaming = true;
    ESP_LOGI(TAG, "streaming started: f=%lu Hz, adc=%lu, out=%d S/s", (unsigned long)s.freq,
             (unsigned long)s.adc_rate, RSP1_OUT_RATE);
    goto out;
fail:
    usb_host_interface_release(s.client, s.dev, INTF_NUM);
    s.intf_claimed = false;
out:
    xSemaphoreGive(s.api_lock);
    return e;
}

esp_err_t rsp1_set_freq(uint32_t hz)
{
    if (hz < 100000) hz = 100000;
    if (hz > 1999000000u) hz = 1999000000u;
    esp_err_t e = ESP_OK;
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    s.freq = hz;
    if (s.streaming) e = tuner_apply();
    xSemaphoreGive(s.api_lock);
    return e;
}

esp_err_t rsp1_set_gain(int lna, int mixer, int if_gain)
{
    if (if_gain < 0) if_gain = 0;
    if (if_gain > 59) if_gain = 59;
    esp_err_t e = ESP_OK;
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    s.lna = !!lna; s.mixer = !!mixer; s.if_gain = if_gain;
    if (s.streaming) e = tuner_set_gain(s.lna, s.mixer, s.if_gain);
    xSemaphoreGive(s.api_lock);
    return e;
}

esp_err_t rsp1_set_bw(int bw_idx)
{
    if (bw_idx < 0) bw_idx = 0;
    if (bw_idx > 7) bw_idx = 7;
    esp_err_t e = ESP_OK;
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    s.bw_idx = bw_idx;
    if (s.streaming) e = tuner_apply();
    xSemaphoreGive(s.api_lock);
    return e;
}

bool rsp1_stalled(void)
{
    return s.streaming && !atomic_load(&s.stopping) && (esp_timer_get_time() - s.last_data_us) > 2000000;
}

esp_err_t rsp1_restart(void)
{
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    bool was = s.streaming;
    if (was) stop_locked();
    s.st.restarts++;
    xSemaphoreGive(s.api_lock);
    return was ? rsp1_start() : ESP_OK;
}

esp_err_t rsp1_set_rate(uint32_t adc_hz)
{
    if (adc_hz != 1536000 && adc_hz != 3072000 && adc_hz != 6144000) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s.api_lock, portMAX_DELAY);
    bool was = s.streaming;
    if (was) stop_locked();
    s.adc_rate = adc_hz;
    s.bw_idx = (adc_hz == 1536000) ? 3 : (adc_hz == 3072000 ? 4 : 6);   /* smallest filter >= ADC rate */
    xSemaphoreGive(s.api_lock);
    return was ? rsp1_start() : ESP_OK;
}

esp_err_t rsp1_set_channel(int32_t offset_hz)
{
    s.ch_offset = offset_hz;
    dsp_set_offset(&s.dsp, offset_hz, s.adc_rate);
    return ESP_OK;
}

bool rsp1_present(void)
{
    return s.present;
}

void rsp1_get_status(rsp1_status_t *st)
{
    *st = s.st;
    st->present = s.present;
    st->streaming = s.streaming;
    st->vid = s.vid;
    st->pid = s.pid;
    st->freq = s.freq;
    st->lna = s.lna;
    st->mixer = s.mixer;
    st->if_gain = s.if_gain;
    st->bw_idx = s.bw_idx;
    st->out_rate = RSP1_OUT_RATE;
    st->adc_rate = s.adc_rate;
    st->ch_offset = s.ch_offset;
}

size_t rsp1_read_iq(void *buf, size_t max_bytes, TickType_t wait)
{
    return xStreamBufferReceive(s.sb, buf, max_bytes, wait);
}

/* ------------------------------------------------------------------------------------------- */
/* USB host library / client tasks                                                             */
/* ------------------------------------------------------------------------------------------- */

static void lib_task(void *arg)
{
    while (1) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

static void dev_open(uint8_t addr)
{
    if (s.dev) return;
    usb_device_handle_t dev;
    esp_err_t e = usb_host_device_open(s.client, addr, &dev);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "device open failed: %s", esp_err_to_name(e));
        return;
    }
    const usb_device_desc_t *dd;
    usb_host_get_device_descriptor(dev, &dd);
    ESP_LOGI(TAG, "USB device addr %u: VID %04x PID %04x", addr, dd->idVendor, dd->idProduct);
    if (dd->idVendor != RSP1_VID || dd->idProduct != RSP1_PID) {
        ESP_LOGW(TAG, "not an RSP1 (1df7:2500), ignoring");
        usb_host_device_close(s.client, dev);
        return;
    }
    usb_device_info_t info;
    if (usb_host_device_info(dev, &info) == ESP_OK) {
        ESP_LOGI(TAG, "speed=%s", info.speed == USB_SPEED_HIGH ? "HIGH" : (info.speed == USB_SPEED_FULL ? "FULL" : "LOW"));
    }
    const usb_config_desc_t *cfg;
    if (usb_host_get_active_config_descriptor(dev, &cfg) == ESP_OK) {
        usb_print_config_descriptor(cfg, NULL);
        int off = 0;
        const usb_ep_desc_t *ep = usb_parse_endpoint_descriptor_by_address(cfg, INTF_NUM, ALT_STREAM, EP_ISO_IN, &off);
        if (ep) {
            ESP_LOGI(TAG, "iso ep 0x81: wMaxPacketSize=0x%04x (mps %d, mult %d) bInterval=%d",
                     ep->wMaxPacketSize, USB_EP_DESC_GET_MPS(ep), USB_EP_DESC_GET_MULT(ep) + 1, ep->bInterval);
        } else {
            ESP_LOGW(TAG, "alt %d endpoint 0x81 not found in config descriptor", ALT_STREAM);
        }
    }
    s.dev = dev;
    s.dev_addr = addr;
    s.vid = dd->idVendor;
    s.pid = dd->idProduct;
    s.gone = false;
    s.present = true;
    ESP_LOGI(TAG, "RSP1 ready");
}

static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    switch (msg->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        dev_open(msg->new_dev.address);
        break;
    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        if (s.dev && msg->dev_gone.dev_hdl == s.dev) {
            ESP_LOGW(TAG, "RSP1 unplugged");
            s.present = false;
            s.gone = true;
            atomic_store(&s.stopping, true);
        }
        break;
    default:
        break;
    }
}

static void client_task(void *arg)
{
    while (1) {
        usb_host_client_handle_events(s.client, pdMS_TO_TICKS(100));
        if (s.gone && atomic_load(&s.inflight) <= 0) {
            xSemaphoreTake(s.api_lock, portMAX_DELAY);
            if (s.intf_claimed) {
                usb_host_interface_release(s.client, s.dev, INTF_NUM);
                s.intf_claimed = false;
            }
            iso_free();
            usb_host_device_close(s.client, s.dev);
            s.dev = NULL;
            s.gone = false;
            s.streaming = false;
            xSemaphoreGive(s.api_lock);
            ESP_LOGI(TAG, "device closed, waiting for RSP1");
        }
    }
}

esp_err_t rsp1_init(void)
{
    s.api_lock = xSemaphoreCreateMutex();
    s.ctrl_lock = xSemaphoreCreateMutex();
    s.ctrl_done = xSemaphoreCreateBinary();
    s.sb = xStreamBufferCreate(STREAM_BUF_BYTES, 1);
    if (!s.api_lock || !s.ctrl_lock || !s.ctrl_done || !s.sb) return ESP_ERR_NO_MEM;
    dsp_init(&s.dsp, DEFAULT_ADC_RATE / 384000);
    s.adc_rate = DEFAULT_ADC_RATE;
    if (spec_init() != ESP_OK) return ESP_ERR_NO_MEM;
    s.freq = 100000000;
    s.lna = 1; s.mixer = 1; s.if_gain = 35; s.bw_idx = 3;
    atomic_store(&s.stopping, true);
    atomic_store(&s.inflight, 0);

    const usb_host_config_t hc = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&hc));

    const usb_host_client_config_t cc = {
        .is_synchronous = false,
        .max_num_event_msg = 8,
        .async = { .client_event_callback = client_event_cb, .callback_arg = NULL },
    };
    ESP_ERROR_CHECK(usb_host_client_register(&cc, &s.client));
    ESP_ERROR_CHECK(usb_host_transfer_alloc(sizeof(usb_setup_packet_t), 0, &s.ctrl_xfer));

    xTaskCreatePinnedToCore(lib_task, "usb_lib", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(client_task, "usb_cli", 6144, NULL, 9, NULL, 1);
    return ESP_OK;
}

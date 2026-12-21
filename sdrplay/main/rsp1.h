#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

/* IQ sample rate delivered by rsp1_read_iq() (after on-chip decimation) */
#define RSP1_OUT_RATE   192000

typedef struct {
    bool     present;      /* RSP1 enumerated and opened                */
    bool     streaming;
    uint16_t vid, pid;
    uint32_t freq;         /* Hz                                         */
    int      lna;          /* 0/1                                        */
    int      mixer;        /* 0/1                                        */
    int      if_gain;      /* 0..59 (dB)                                 */
    int      bw_idx;       /* 0..7 = 200k 300k 600k 1.536M 5M 6M 7M 8M analog IF */
    uint32_t out_rate;      /* IQ rate of rsp1_read_iq() */
    uint32_t adc_rate;      /* ADC rate = wide-band span in Hz */
    int32_t  ch_offset;     /* demodulated channel, Hz relative to the tuner centre */
    uint32_t pkts_ok, pkts_err, pkts_empty;
    uint32_t samples_lost;
    uint32_t restarts;     /* automatic stream restarts after a USB stall */
    uint32_t usb_errs;     /* iso transfers that completed with an error status */
    uint32_t ring_drops;   /* chunks dropped because the Wi-Fi side was too slow */
    uint64_t bytes;
} rsp1_status_t;

esp_err_t rsp1_init(void);                       /* installs USB host stack and starts the driver tasks */
bool      rsp1_present(void);
esp_err_t rsp1_start(void);                      /* program tuner/ADC and start isochronous streaming   */
esp_err_t rsp1_stop(void);
esp_err_t rsp1_set_freq(uint32_t hz);
esp_err_t rsp1_set_gain(int lna, int mixer, int if_gain);
esp_err_t rsp1_set_bw(int bw_idx);
bool      rsp1_stalled(void);                    /* streaming but no data for > 2 s */
esp_err_t rsp1_restart(void);                    /* stop + start, counted in status.restarts */
esp_err_t rsp1_set_rate(uint32_t adc_hz);        /* 1536000, 3072000 or 6144000 (restarts a running stream) */
esp_err_t rsp1_set_channel(int32_t offset_hz);   /* NCO offset of the 192 kS/s channel inside the ADC span */
void      rsp1_get_status(rsp1_status_t *st);

/* Read decimated int16 IQ (interleaved) from the stream ring. Returns bytes read. */
size_t    rsp1_read_iq(void *buf, size_t max_bytes, TickType_t wait);

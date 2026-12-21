/*
 * USB host for the thermal bridge (esp32p4 thermal video grabber): composite device
 *   - UVC 1.5 video streaming interface, BULK IN, one uncompressed 16 bpp format (Y16), 1..N frame sizes
 *   - CDC-ACM: text console tunnelled to the camera UART ("KBD,C", "GCO", "RES,640,480", ...)
 * Every bulk transfer is one UVC payload: [len][bmHeaderInfo: bit0 FID, bit1 EOF, bit6 ERR][data...]. The frame is
 * assembled straight from the USB callback into one of three PSRAM buffers; the renderer always gets the newest.
 */
#include <string.h>
#include <stdio.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "usb/usb_host.h"
#include "usb/usb_helpers.h"
#include "uvc_host.h"

static const char *TAG = "uvc";

#define CAM_VID        0x303A
#define CAM_PID        0x8000
#define NUM_VXFER      3
#define NUM_FRAMES     3
#define CDC_RX_SIZE    512
#define CTRL_DATA_MAX  64

#define UVC_SET_CUR    0x01
#define UVC_GET_CUR    0x81
#define UVC_GET_LEN    0x85
#define VS_PROBE       0x0100
#define VS_COMMIT      0x0200

typedef struct { int w, h; uint8_t frm_idx; uint32_t interval; } res_t;

typedef enum { REQ_RES, REQ_RESTART } req_type_t;
typedef struct { req_type_t type; int idx; bool tell; } req_t;

typedef struct {
    usb_host_client_handle_t client;
    usb_device_handle_t dev;
    uint8_t  dev_addr;
    volatile bool present, gone, setup_done, streaming;
    atomic_bool   vstop, cstop;
    atomic_int    vinflight, cinflight;
    volatile bool need_restart;

    /* descriptor derived */
    int      vs_itf, cdc_comm, cdc_data;
    uint8_t  vid_ep, cdc_in, cdc_out;
    uint16_t vid_mps, cdc_in_mps, cdc_out_mps;
    uint8_t  fmt_idx;
    res_t    res[MAX_RES];
    int      nres;
    int      res_idx;                 /* currently committed */
    uint32_t max_payload;

    /* transfers */
    SemaphoreHandle_t ctrl_lock, ctrl_done, cdc_out_done;
    usb_transfer_t *ctrl_xfer;
    usb_transfer_t *vx[NUM_VXFER];
    usb_transfer_t *cdc_rx;
    usb_transfer_t *cdc_tx;
    size_t vx_size;

    /* frame assembly (only touched from the USB client task) */
    uint16_t *fbuf[NUM_FRAMES];
    int       fill;
    size_t    fill_len, expected;
    bool      synced, last_fid, bad_frame;
    int       cur_w, cur_h;

    /* frame hand-off */
    SemaphoreHandle_t fm, frame_sem;
    int       ready, busy;
    int       ready_w, ready_h;
    uint32_t  ready_seq, seq;

    QueueHandle_t reqq, cmdq, rxq;
    volatile int res_reply_w, res_reply_h;
    char      rxline[128];
    int       rxlen;

    uvc_stats_t st;
    int64_t   last_frame_us;
    uint32_t  payload_bytes;
} uvc_t;

static uvc_t s;

/* -------------------------------------------------------------------------------------------- */
/* control transfers                                                                            */
/* -------------------------------------------------------------------------------------------- */
static void ctrl_cb(usb_transfer_t *t) { xSemaphoreGive((SemaphoreHandle_t)t->context); }

static esp_err_t ctrl(uint8_t rt, uint8_t req, uint16_t val, uint16_t idx, void *data, uint16_t len)
{
    if (!s.present || !s.dev) return ESP_ERR_INVALID_STATE;
    if (len > CTRL_DATA_MAX) return ESP_ERR_INVALID_SIZE;
    xSemaphoreTake(s.ctrl_lock, portMAX_DELAY);
    usb_transfer_t *t = s.ctrl_xfer;
    usb_setup_packet_t *sp = (usb_setup_packet_t *)t->data_buffer;
    sp->bmRequestType = rt; sp->bRequest = req; sp->wValue = val; sp->wIndex = idx; sp->wLength = len;
    if (!(rt & 0x80) && len) memcpy(t->data_buffer + sizeof(*sp), data, len);
    t->num_bytes = sizeof(usb_setup_packet_t) + len;
    t->device_handle = s.dev;
    t->bEndpointAddress = 0;
    t->callback = ctrl_cb;
    t->context = s.ctrl_done;
    t->timeout_ms = 1000;
    xSemaphoreTake(s.ctrl_done, 0);
    esp_err_t err = usb_host_transfer_submit_control(s.client, t);
    if (err == ESP_OK) {
        if (xSemaphoreTake(s.ctrl_done, pdMS_TO_TICKS(1500)) != pdTRUE) err = ESP_ERR_TIMEOUT;
        else if (t->status != USB_TRANSFER_STATUS_COMPLETED) { ESP_LOGW(TAG, "ctrl %02x/%02x status %d", rt, req, t->status); err = ESP_FAIL; }
        else if ((rt & 0x80) && len) memcpy(data, t->data_buffer + sizeof(*sp), len);
    }
    xSemaphoreGive(s.ctrl_lock);
    return err;
}

/* -------------------------------------------------------------------------------------------- */
/* frame hand-off                                                                               */
/* -------------------------------------------------------------------------------------------- */
static void frame_publish(void)
{
    xSemaphoreTake(s.fm, portMAX_DELAY);
    if (s.ready >= 0) s.st.dropped++;
    s.ready = s.fill;
    s.ready_w = s.cur_w; s.ready_h = s.cur_h;
    s.ready_seq = ++s.seq;
    for (int i = 0; i < NUM_FRAMES; i++) {
        if (i != s.ready && i != s.busy) { s.fill = i; break; }
    }
    xSemaphoreGive(s.fm);
    xSemaphoreGive(s.frame_sem);
    s.st.frames++;
    s.last_frame_us = esp_timer_get_time();
}

const uint16_t *uvc_frame_acquire(int *w, int *h, uint32_t *seq, TickType_t wait)
{
    if (xSemaphoreTake(s.frame_sem, wait) != pdTRUE) return NULL;
    const uint16_t *p = NULL;
    xSemaphoreTake(s.fm, portMAX_DELAY);
    if (s.ready >= 0) {
        s.busy = s.ready;
        s.ready = -1;
        *w = s.ready_w; *h = s.ready_h; *seq = s.ready_seq;
        p = s.fbuf[s.busy];
    }
    xSemaphoreGive(s.fm);
    return p;
}

void uvc_frame_release(void)
{
    xSemaphoreTake(s.fm, portMAX_DELAY);
    s.busy = -1;
    xSemaphoreGive(s.fm);
}

/* One UVC payload (header + data). Runs in the USB client task. */
static inline void handle_payload(const uint8_t *d, size_t len)
{
    size_t hl = d[0];
    if (hl < 2 || hl > len) { s.bad_frame = true; return; }
    uint8_t info = d[1];
    bool fid = info & 1, eof = info & 2;
    size_t n = len - hl;
    s.payload_bytes += (uint32_t)n;

    if (info & 0x40) s.bad_frame = true;                         /* device flagged an error */
    if (s.synced && fid != s.last_fid && s.fill_len) {           /* new frame began without EOF on the old one */
        s.st.bad++;
        s.fill_len = 0;
        s.bad_frame = false;
    }
    s.last_fid = fid;
    if (s.synced && n) {
        if (s.fill_len + n <= s.expected) {
            memcpy((uint8_t *)s.fbuf[s.fill] + s.fill_len, d + hl, n);
            s.fill_len += n;
        } else {
            s.bad_frame = true;
        }
    }
    if (eof) {
        if (s.synced) {
            if (!s.bad_frame && s.fill_len == s.expected) frame_publish();
            else s.st.bad++;
        }
        s.synced = true;                                         /* the next payload starts a fresh frame */
        s.fill_len = 0;
        s.bad_frame = false;
    }
}

static void vid_cb(usb_transfer_t *t)
{
    atomic_fetch_sub(&s.vinflight, 1);
    if (atomic_load(&s.vstop)) return;
    if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
        if (t->actual_num_bytes >= 2) handle_payload(t->data_buffer, t->actual_num_bytes);
        atomic_fetch_add(&s.vinflight, 1);
        if (usb_host_transfer_submit(t) != ESP_OK) {
            atomic_fetch_sub(&s.vinflight, 1);
            s.need_restart = true;
        }
    } else if (t->status == USB_TRANSFER_STATUS_CANCELED || t->status == USB_TRANSFER_STATUS_NO_DEVICE) {
        /* teardown */
    } else {
        s.st.usb_err++;
        s.need_restart = true;
    }
}

/* -------------------------------------------------------------------------------------------- */
/* CDC                                                                                          */
/* -------------------------------------------------------------------------------------------- */
static void cdc_rx_cb(usb_transfer_t *t)
{
    atomic_fetch_sub(&s.cinflight, 1);
    if (atomic_load(&s.cstop)) return;
    if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
        for (int i = 0; i < t->actual_num_bytes; i++) {
            char c = (char)t->data_buffer[i];
            if (c == '\n' || c == '\r') {
                if (s.rxlen > 0) {
                    s.rxline[s.rxlen] = 0;
                    const char *p = strstr(s.rxline, "RES,");
                    int w, h;
                    if (p && sscanf(p, "RES,%d,%d", &w, &h) == 2) { s.res_reply_w = w; s.res_reply_h = h; }
                    xQueueSend(s.rxq, s.rxline, 0);
                    s.rxlen = 0;
                }
            } else if (s.rxlen < (int)sizeof(s.rxline) - 1) {
                s.rxline[s.rxlen++] = c;
            }
        }
        atomic_fetch_add(&s.cinflight, 1);
        if (usb_host_transfer_submit(t) != ESP_OK) atomic_fetch_sub(&s.cinflight, 1);
    }
}

static void cdc_tx_cb(usb_transfer_t *t) { xSemaphoreGive(s.cdc_out_done); }

static void cdc_write(const char *line)
{
    if (!s.cdc_tx || !s.present) return;
    usb_transfer_t *t = s.cdc_tx;
    int n = snprintf((char *)t->data_buffer, 128, "%s\r\n", line);
    t->num_bytes = n;
    t->device_handle = s.dev;
    t->bEndpointAddress = s.cdc_out;
    t->callback = cdc_tx_cb;
    t->timeout_ms = 500;
    xSemaphoreTake(s.cdc_out_done, 0);
    if (usb_host_transfer_submit(t) == ESP_OK) {
        if (xSemaphoreTake(s.cdc_out_done, pdMS_TO_TICKS(1000)) != pdTRUE) ESP_LOGW(TAG, "cdc write timeout");
    }
}

bool cdc_send(const char *line)
{
    char b[64];
    strlcpy(b, line, sizeof b);
    return xQueueSend(s.cmdq, b, 0) == pdTRUE;
}

bool cdc_get_line(char *out, size_t cap)
{
    char b[128];
    if (xQueueReceive(s.rxq, b, 0) != pdTRUE) return false;
    strlcpy(out, b, cap);
    return true;
}

/* -------------------------------------------------------------------------------------------- */
/* descriptor parsing                                                                           */
/* -------------------------------------------------------------------------------------------- */
static void parse_cfg(const usb_config_desc_t *cfg)
{
    const uint8_t *p = (const uint8_t *)cfg, *end = p + cfg->wTotalLength;
    int cls = -1, sub = 0, alt = 0, itf = -1;
    bool fmt_ok = false;
    s.vs_itf = s.cdc_comm = s.cdc_data = -1;
    s.vid_ep = s.cdc_in = s.cdc_out = 0;
    s.fmt_idx = 0; s.nres = 0;
    while (p + 2 <= end && p[0] >= 2 && p + p[0] <= end) {
        uint8_t len = p[0], type = p[1];
        if (type == 4) {
            itf = p[2]; alt = p[3]; cls = p[5]; sub = p[6];
            if (cls == 0x0E && sub == 2 && alt == 0) s.vs_itf = itf;
            if (cls == 0x02 && sub == 2) s.cdc_comm = itf;
            if (cls == 0x0A) s.cdc_data = itf;
        } else if (type == 5 && len >= 7) {
            uint8_t addr = p[2], attr = p[3] & 3;
            uint16_t mps = (p[4] | (p[5] << 8)) & 0x7FF;
            if (cls == 0x0E && sub == 2 && alt == 0 && (addr & 0x80) && attr == 2) { s.vid_ep = addr; s.vid_mps = mps; }
            if (cls == 0x0A && attr == 2) {
                if (addr & 0x80) { s.cdc_in = addr; s.cdc_in_mps = mps; } else { s.cdc_out = addr; s.cdc_out_mps = mps; }
            }
        } else if (type == 0x24 && cls == 0x0E && sub == 2) {
            if (p[2] == 0x04 && len >= 27) {                        /* VS_FORMAT_UNCOMPRESSED */
                fmt_ok = (p[21] == 16) && s.fmt_idx == 0;
                if (fmt_ok) s.fmt_idx = p[3];
            } else if (p[2] == 0x05 && len >= 26 && fmt_ok) {       /* VS_FRAME_UNCOMPRESSED */
                int w = p[5] | (p[6] << 8), h = p[7] | (p[8] << 8);
                if (w * h <= FRAME_MAX_PIX && w > 0 && h > 0 && s.nres < MAX_RES) {
                    s.res[s.nres].w = w; s.res[s.nres].h = h; s.res[s.nres].frm_idx = p[3];
                    s.res[s.nres].interval = p[21] | (p[22] << 8) | (p[23] << 16) | ((uint32_t)p[24] << 24);
                    s.nres++;
                }
            }
        }
        p += len;
    }
    /* ascending by size */
    for (int i = 0; i < s.nres; i++)
        for (int j = i + 1; j < s.nres; j++)
            if (s.res[j].w * s.res[j].h < s.res[i].w * s.res[i].h) { res_t t = s.res[i]; s.res[i] = s.res[j]; s.res[j] = t; }
}

/* -------------------------------------------------------------------------------------------- */
/* stream control                                                                               */
/* -------------------------------------------------------------------------------------------- */
static void stream_stop(void)
{
    if (!s.streaming && atomic_load(&s.vinflight) == 0) return;
    atomic_store(&s.vstop, true);
    if (s.present && s.dev) {
        usb_host_endpoint_halt(s.dev, s.vid_ep);
        usb_host_endpoint_flush(s.dev, s.vid_ep);
    }
    for (int i = 0; i < 100 && atomic_load(&s.vinflight) > 0; i++) vTaskDelay(pdMS_TO_TICKS(10));
    if (s.present && s.dev) usb_host_endpoint_clear(s.dev, s.vid_ep);
    s.streaming = false;
}

static esp_err_t vx_alloc(size_t size)
{
    if (s.vx[0] && s.vx_size >= size) return ESP_OK;
    for (int i = 0; i < NUM_VXFER; i++) {
        if (s.vx[i]) { usb_host_transfer_free(s.vx[i]); s.vx[i] = NULL; }
    }
    for (int i = 0; i < NUM_VXFER; i++) {
        esp_err_t e = usb_host_transfer_alloc(size, 0, &s.vx[i]);
        if (e != ESP_OK) return e;
    }
    s.vx_size = size;
    return ESP_OK;
}

static esp_err_t stream_start(int idx)
{
    if (idx < 0 || idx >= s.nres) return ESP_ERR_INVALID_ARG;
    uint8_t buf[CTRL_DATA_MAX];
    uint16_t plen = 0;
    uint8_t l2[2] = {0};
    if (ctrl(0xA1, UVC_GET_LEN, VS_PROBE, s.vs_itf, l2, 2) == ESP_OK) plen = l2[0] | (l2[1] << 8);
    if (plen < 26 || plen > 48) plen = 26;
    memset(buf, 0, sizeof buf);
    buf[0] = 1;                                   /* bmHint: dwFrameInterval is fixed */
    buf[2] = s.fmt_idx; buf[3] = s.res[idx].frm_idx;
    memcpy(buf + 4, &s.res[idx].interval, 4);
    esp_err_t e = ctrl(0x21, UVC_SET_CUR, VS_PROBE, s.vs_itf, buf, plen);
    if (e != ESP_OK) { ESP_LOGE(TAG, "probe set: %s", esp_err_to_name(e)); return e; }
    e = ctrl(0xA1, UVC_GET_CUR, VS_PROBE, s.vs_itf, buf, plen);
    if (e != ESP_OK) { ESP_LOGE(TAG, "probe get: %s", esp_err_to_name(e)); return e; }
    buf[2] = s.fmt_idx; buf[3] = s.res[idx].frm_idx;
    memcpy(&s.max_payload, buf + 22, 4);
    e = ctrl(0x21, UVC_SET_CUR, VS_COMMIT, s.vs_itf, buf, plen);
    if (e != ESP_OK) { ESP_LOGE(TAG, "commit: %s", esp_err_to_name(e)); return e; }

    size_t mps = s.vid_mps ? s.vid_mps : 512;
    size_t sz = s.max_payload ? s.max_payload : 32768;
    if (sz < mps) sz = mps;
    sz = (sz + mps - 1) / mps * mps;
    if ((e = vx_alloc(sz)) != ESP_OK) { ESP_LOGE(TAG, "alloc %u: %s", (unsigned)sz, esp_err_to_name(e)); return e; }

    s.res_idx = idx;
    s.cur_w = s.res[idx].w; s.cur_h = s.res[idx].h;
    s.expected = (size_t)s.cur_w * s.cur_h * 2;
    s.fill_len = 0; s.synced = false; s.bad_frame = false; s.need_restart = false;
    s.last_frame_us = esp_timer_get_time();
    atomic_store(&s.vstop, false);
    atomic_store(&s.vinflight, 0);
    for (int i = 0; i < NUM_VXFER; i++) {
        usb_transfer_t *t = s.vx[i];
        t->device_handle = s.dev;
        t->bEndpointAddress = s.vid_ep;
        t->callback = vid_cb;
        t->context = NULL;
        t->num_bytes = sz;
        t->timeout_ms = 0;
        atomic_fetch_add(&s.vinflight, 1);
        if ((e = usb_host_transfer_submit(t)) != ESP_OK) {
            atomic_fetch_sub(&s.vinflight, 1);
            ESP_LOGE(TAG, "bulk submit: %s", esp_err_to_name(e));
            s.streaming = true;
            stream_stop();
            return e;
        }
    }
    s.streaming = true;
    ESP_LOGI(TAG, "streaming %dx%d, max payload %u, xfer %u", s.cur_w, s.cur_h, (unsigned)s.max_payload, (unsigned)sz);
    return ESP_OK;
}

/* -------------------------------------------------------------------------------------------- */
/* device lifecycle                                                                             */
/* -------------------------------------------------------------------------------------------- */
static void dev_open(uint8_t addr)
{
    if (s.dev) return;
    usb_device_handle_t dev;
    if (usb_host_device_open(s.client, addr, &dev) != ESP_OK) return;
    const usb_device_desc_t *dd;
    usb_host_get_device_descriptor(dev, &dd);
    ESP_LOGI(TAG, "USB device %04x:%04x", dd->idVendor, dd->idProduct);
    const usb_config_desc_t *cfg;
    if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) {
        usb_host_device_close(s.client, dev);
        return;
    }
    if (dd->idVendor != CAM_VID || dd->idProduct != CAM_PID) usb_print_config_descriptor(cfg, NULL);
    parse_cfg(cfg);
    if (s.vs_itf < 0 || !s.vid_ep || s.nres == 0) {      /* not a UVC bulk Y16 camera */
        ESP_LOGW(TAG, "no UVC bulk Y16 stream on %04x:%04x (vs_itf %d ep 0x%02x nres %d), ignoring",
                 dd->idVendor, dd->idProduct, s.vs_itf, s.vid_ep, s.nres);
        usb_host_device_close(s.client, dev);
        return;
    }
    s.dev = dev;
    s.dev_addr = addr;
    usb_device_info_t info;
    if (usb_host_device_info(dev, &info) == ESP_OK)
        ESP_LOGI(TAG, "speed %s", info.speed == USB_SPEED_HIGH ? "HIGH" : "FULL/LOW");
    ESP_LOGI(TAG, "vs itf %d ep 0x%02x mps %d fmt %d, %d frame sizes; cdc comm %d data %d in 0x%02x out 0x%02x",
             s.vs_itf, s.vid_ep, s.vid_mps, s.fmt_idx, s.nres, s.cdc_comm, s.cdc_data, s.cdc_in, s.cdc_out);
    for (int i = 0; i < s.nres; i++) ESP_LOGI(TAG, "  frame %d: %dx%d", s.res[i].frm_idx, s.res[i].w, s.res[i].h);
    s.gone = false;
    s.setup_done = false;
    s.present = true;
}

static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        dev_open(msg->new_dev.address);
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        if (s.dev && msg->dev_gone.dev_hdl == s.dev) {
            ESP_LOGW(TAG, "camera unplugged");
            s.present = false;
            s.gone = true;
            atomic_store(&s.vstop, true);
            atomic_store(&s.cstop, true);
        }
    }
}

static void lib_task(void *arg)
{
    while (1) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

static void client_task(void *arg)
{
    while (1) usb_host_client_handle_events(s.client, portMAX_DELAY);
}

static void free_xfers(void)
{
    for (int i = 0; i < NUM_VXFER; i++) if (s.vx[i]) { usb_host_transfer_free(s.vx[i]); s.vx[i] = NULL; }
    if (s.cdc_rx) { usb_host_transfer_free(s.cdc_rx); s.cdc_rx = NULL; }
    if (s.cdc_tx) { usb_host_transfer_free(s.cdc_tx); s.cdc_tx = NULL; }
    s.vx_size = 0;
}

static void device_cleanup(void)
{
    if (s.vs_itf >= 0) usb_host_interface_release(s.client, s.dev, s.vs_itf);
    if (s.cdc_comm >= 0) usb_host_interface_release(s.client, s.dev, s.cdc_comm);
    if (s.cdc_data >= 0) usb_host_interface_release(s.client, s.dev, s.cdc_data);
    free_xfers();
    usb_host_device_close(s.client, s.dev);
    s.dev = NULL;
    s.gone = false;
    s.streaming = false;
    s.setup_done = false;
    ESP_LOGI(TAG, "device closed, waiting for camera");
}

static bool device_setup(void)
{
    if (s.vs_itf < 0 || !s.vid_ep || s.nres == 0) {
        ESP_LOGE(TAG, "no usable bulk Y16 video interface");
        return false;
    }
    ESP_LOGI(TAG, "setup: claiming interfaces");
    ESP_LOGI(TAG, "setup: claiming interfaces");
    if (usb_host_interface_claim(s.client, s.dev, s.vs_itf, 0) != ESP_OK) { ESP_LOGE(TAG, "claim vs failed"); return false; }
    bool cdc = s.cdc_comm >= 0 && s.cdc_data >= 0 && s.cdc_in && s.cdc_out;
    if (cdc) {
        if (usb_host_interface_claim(s.client, s.dev, s.cdc_comm, 0) != ESP_OK ||
            usb_host_interface_claim(s.client, s.dev, s.cdc_data, 0) != ESP_OK) {
            ESP_LOGW(TAG, "cdc claim failed, no command channel");
            cdc = false;
        }
    }
    ESP_LOGI(TAG, "setup: cdc %d", cdc);
    if (cdc) {
        uint8_t lc[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };          /* 115200 8N1 */
        ctrl(0x21, 0x20, 0, s.cdc_comm, lc, 7);
        ctrl(0x21, 0x22, 0x0003, s.cdc_comm, NULL, 0);                /* DTR + RTS: firmware only talks when connected */
        if (usb_host_transfer_alloc(CDC_RX_SIZE, 0, &s.cdc_rx) == ESP_OK &&
            usb_host_transfer_alloc(128, 0, &s.cdc_tx) == ESP_OK) {
            atomic_store(&s.cstop, false);
            atomic_store(&s.cinflight, 1);
            usb_transfer_t *t = s.cdc_rx;
            t->device_handle = s.dev; t->bEndpointAddress = s.cdc_in; t->callback = cdc_rx_cb; t->context = NULL;
            t->num_bytes = (CDC_RX_SIZE / s.cdc_in_mps) * s.cdc_in_mps; t->timeout_ms = 0;
            s.rxlen = 0;
            if (usb_host_transfer_submit(t) != ESP_OK) atomic_store(&s.cinflight, 0);
        }
    }
    ESP_LOGI(TAG, "setup: querying RES");
    /* ask what resolution the camera has persisted; adopt it (the UVC commit alone would not tell us) */
    s.res_reply_w = s.res_reply_h = 0;
    if (s.cdc_tx) {
        cdc_write("RES");
        for (int i = 0; i < 60 && !s.res_reply_w; i++) vTaskDelay(pdMS_TO_TICKS(10));
        if (s.res_reply_w) {
            for (int i = 0; i < s.nres; i++)
                if (s.res[i].w == s.res_reply_w && s.res[i].h == s.res_reply_h) s.res_idx = i;
        }
    }
    if (s.res_idx < 0 || s.res_idx >= s.nres) s.res_idx = 0;
    return true;
}

static void conn_task(void *arg)
{
    int64_t t_stat = esp_timer_get_time();
    uint32_t last_frames = 0, last_bytes = 0;
    int64_t restart_not_before = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(15));
        int64_t now = esp_timer_get_time();

        if (s.gone) {
            if (atomic_load(&s.vinflight) <= 0 && atomic_load(&s.cinflight) <= 0) device_cleanup();
            s.st.state = UVC_NO_DEVICE;
            continue;
        }
        if (!s.present) { s.st.state = UVC_NO_DEVICE; continue; }

        if (!s.setup_done) {
            s.st.state = UVC_CONNECTING;
            if (!device_setup()) { s.st.state = UVC_ERROR; vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
            s.setup_done = true;
            if (stream_start(s.res_idx) != ESP_OK) { s.setup_done = true; s.need_restart = true; restart_not_before = now + 1000000; }
        }

        req_t r;
        while (xQueueReceive(s.reqq, &r, 0) == pdTRUE) {
            if (r.type == REQ_RES && r.idx >= 0 && r.idx < s.nres) s.res_idx = r.idx;
            stream_stop();
            vTaskDelay(pdMS_TO_TICKS(50));
            stream_start(s.res_idx);
            if (r.type == REQ_RES && r.tell && s.cdc_tx) {
                char b[32];
                snprintf(b, sizeof b, "RES,%d,%d", s.res[s.res_idx].w, s.res[s.res_idx].h);
                cdc_write(b);
            }
            s.st.restarts += (r.type == REQ_RESTART);
        }

        char cmd[64];
        while (s.cdc_tx && xQueueReceive(s.cmdq, cmd, 0) == pdTRUE) cdc_write(cmd);

        /* watchdogs: USB error, or no frame for 2.5 s -> re-commit the stream */
        bool stalled = s.streaming && (now - s.last_frame_us) > 2500000;
        s.st.state = !s.streaming ? UVC_CONNECTING : (stalled ? UVC_STALLED : UVC_STREAMING);
        if ((s.need_restart || stalled || !s.streaming) && now >= restart_not_before) {
            ESP_LOGW(TAG, "restarting stream (%s)", s.need_restart ? "usb error" : (stalled ? "no frames" : "not running"));
            stream_stop();
            vTaskDelay(pdMS_TO_TICKS(100));
            if (stream_start(s.res_idx) != ESP_OK) { /* retry later */ }
            s.st.restarts++;
            restart_not_before = now + 2000000;
        }
        s.st.res_idx = s.res_idx;

        if (now - t_stat >= 1000000) {
            float dt = (now - t_stat) / 1e6f;
            s.st.fps = (s.st.frames - last_frames) / dt;
            s.st.mbps = (s.payload_bytes - last_bytes) / dt / 1048576.0f;
            last_frames = s.st.frames; last_bytes = s.payload_bytes;
            t_stat = now;
        }
    }
}

/* -------------------------------------------------------------------------------------------- */
/* public API                                                                                   */
/* -------------------------------------------------------------------------------------------- */
void uvc_debug(char *out, size_t n)
{
    snprintf(out, n, "st%d inf%d syn%d f%u/%u pl%u r%u", (int)s.st.state, (int)atomic_load(&s.vinflight), (int)s.synced,
             (unsigned)s.fill_len, (unsigned)s.expected, (unsigned)s.payload_bytes, (unsigned)s.st.restarts);
}

void uvc_get_stats(uvc_stats_t *st) { *st = s.st; st->res_idx = s.res_idx; }
uvc_state_t uvc_state(void) { return s.st.state; }
int uvc_nres(void) { return s.present ? s.nres : 0; }
void uvc_res_wh(int idx, int *w, int *h)
{
    if (idx < 0 || idx >= s.nres) { *w = *h = 0; return; }
    *w = s.res[idx].w; *h = s.res[idx].h;
}
int uvc_cur_res(void) { return s.res_idx; }

void uvc_request_res(int idx, bool tell_camera)
{
    req_t r = { REQ_RES, idx, tell_camera };
    xQueueSend(s.reqq, &r, 0);
}

void uvc_request_restart(void)
{
    req_t r = { REQ_RESTART, 0, false };
    xQueueSend(s.reqq, &r, 0);
}

esp_err_t uvc_init(void)
{
    memset(&s, 0, sizeof s);
    s.ctrl_lock = xSemaphoreCreateMutex();
    s.ctrl_done = xSemaphoreCreateBinary();
    s.cdc_out_done = xSemaphoreCreateBinary();
    s.fm = xSemaphoreCreateMutex();
    s.frame_sem = xSemaphoreCreateBinary();
    s.reqq = xQueueCreate(8, sizeof(req_t));
    s.cmdq = xQueueCreate(16, 64);
    s.rxq = xQueueCreate(48, 128);
    if (!s.ctrl_lock || !s.ctrl_done || !s.cdc_out_done || !s.fm || !s.frame_sem || !s.reqq || !s.cmdq || !s.rxq) return ESP_ERR_NO_MEM;
    s.ready = s.busy = -1;
    s.vs_itf = s.cdc_comm = s.cdc_data = -1;
    atomic_store(&s.vstop, true);
    atomic_store(&s.cstop, true);
    for (int i = 0; i < NUM_FRAMES; i++) {
        s.fbuf[i] = heap_caps_aligned_alloc(64, FRAME_MAX_PIX * 2, MALLOC_CAP_SPIRAM);
        if (!s.fbuf[i]) return ESP_ERR_NO_MEM;
        memset(s.fbuf[i], 0, FRAME_MAX_PIX * 2);
    }
    const usb_host_config_t hc = { .skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LEVEL1 };
    ESP_ERROR_CHECK(usb_host_install(&hc));
    const usb_host_client_config_t cc = {
        .is_synchronous = false, .max_num_event_msg = 8,
        .async = { .client_event_callback = client_event_cb, .callback_arg = NULL },
    };
    ESP_ERROR_CHECK(usb_host_client_register(&cc, &s.client));
    ESP_ERROR_CHECK(usb_host_transfer_alloc(sizeof(usb_setup_packet_t) + CTRL_DATA_MAX + 64, 0, &s.ctrl_xfer));
    /* grab the big DMA-capable transfer buffers now: Wi-Fi started later would otherwise take the internal RAM */
    ESP_ERROR_CHECK(vx_alloc(32768));
    xTaskCreatePinnedToCore(lib_task, "usb_lib", 4096, NULL, 20, NULL, 1);
    xTaskCreatePinnedToCore(client_task, "usb_cli", 6144, NULL, 19, NULL, 1);
    xTaskCreatePinnedToCore(conn_task, "uvc_conn", 6144, NULL, 8, NULL, 1);
    return ESP_OK;
}

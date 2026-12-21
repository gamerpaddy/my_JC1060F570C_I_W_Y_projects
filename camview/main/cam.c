/* Camera RAW stream over LAN -> 14-bit frames -> AGC + palette -> LCD.
 * Stream: GET :5000/stream?Type=RAW&Source=Raw  -> packets  66 DD DD 66 | ... | u32 payload length @+0x10 | payload.
 * payload 0x96000 = a frame: 307200 low bytes, then 307200 high bytes (pixel = hi<<8 | lo, 14 bit).
 * payload 0x200 = an info packet ("DL700B12 ..."), skipped. */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "lwip/sockets.h"
#include "lwip/stats.h"
#include "board.h"
#include "gfx.h"
#include "eth.h"
#include "cam.h"

static const char *TAG = "cam";
#define NPIX (CAM_W * CAM_H)
#define PAYLOAD (NPIX * 2)
#define HDR 0x14
static uint32_t g_drop, g_fr;

cam_stat_t g_cs = { .spot_x = -1, .spot_y = -1, .spot_val = -1 };
cam_view_t g_cv = { .pal = 1, .agc = true, .off = 7600, .rng = 256 };
volatile bool g_pause, g_dirty;
volatile int g_rstage, g_ustage, g_ui_draw_ms, g_render_ms; volatile uint32_t g_rcount, g_ucount, g_disp;

static char g_ip[16] = "192.168.178.91";
static uint8_t *fbuf[3];
static int latest = -1, busy = -1;
static SemaphoreHandle_t mx, newframe;

const char *cam_ip(void) { return g_ip; }
void cam_set_ip(const char *ip) { strlcpy(g_ip, ip, sizeof g_ip); cam_save_settings(); }

void cam_load_settings(void)
{
    nvs_handle_t h;
    if (nvs_open("camview", NVS_READONLY, &h) != ESP_OK) return;
    size_t n = sizeof g_ip; nvs_get_str(h, "ip", g_ip, &n);
    int32_t v;
    if (nvs_get_i32(h, "pal", &v) == ESP_OK) g_cv.pal = v;
    if (nvs_get_i32(h, "agc", &v) == ESP_OK) g_cv.agc = v;
    if (nvs_get_i32(h, "inv", &v) == ESP_OK) g_cv.invert = v;
    if (nvs_get_i32(h, "off", &v) == ESP_OK) g_cv.off = v;
    if (nvs_get_i32(h, "rng", &v) == ESP_OK) g_cv.rng = v;
    nvs_close(h);
}
void cam_save_settings(void)
{
    nvs_handle_t h;
    if (nvs_open("camview", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, "ip", g_ip); nvs_set_i32(h, "pal", g_cv.pal); nvs_set_i32(h, "agc", g_cv.agc);
    nvs_set_i32(h, "inv", g_cv.invert); nvs_set_i32(h, "off", g_cv.off); nvs_set_i32(h, "rng", g_cv.rng);
    nvs_commit(h); nvs_close(h);
}

/* ------------------------------------------------------------------ network */
static volatile int g_wait_ms, g_errno, g_stage;
static uint64_t g_bytes;
static TaskHandle_t h_net, h_rend;
static volatile uint32_t g_ovf;
static void mon_task(void *p)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI("mon", "disp=%u rms=%d uidraw=%dms R%d/%u U%d/%u stage=%d bytes=%u frames=%u resync=%u drop=%u ovf=%u heap_int=%u", (unsigned)g_disp, g_render_ms, g_ui_draw_ms, g_rstage, (unsigned)g_rcount, g_ustage, (unsigned)g_ucount, g_stage, (unsigned)g_bytes, (unsigned)g_cs.frames,
                 (unsigned)g_cs.resyncs, (unsigned)g_drop, (unsigned)g_ovf, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        ESP_LOGI("lwip", "link rx=%u drop=%u memerr=%u | tcp rx=%u drop=%u memerr=%u rterr=%u chk=%u len=%u ",
                 (unsigned)lwip_stats.link.recv, (unsigned)lwip_stats.link.drop, (unsigned)lwip_stats.link.memerr,
                 (unsigned)lwip_stats.tcp.recv, (unsigned)lwip_stats.tcp.drop, (unsigned)lwip_stats.tcp.memerr, (unsigned)lwip_stats.tcp.rterr,
                 (unsigned)lwip_stats.tcp.chkerr, (unsigned)lwip_stats.tcp.lenerr);
    }
}

static void set_state(int st, const char *m) { if (strcmp(m, g_cs.msg)) ESP_LOGI(TAG, "state %d: %s", st, m); g_cs.state = st; strlcpy(g_cs.msg, m, sizeof g_cs.msg); }

static int pick_free(void)
{
    int r = 0;
    xSemaphoreTake(mx, portMAX_DELAY);
    for (int i = 0; i < 3; i++) if (i != latest && i != busy) { r = i; break; }
    xSemaphoreGive(mx);
    return r;
}

/* Packet parser fed with arbitrary chunks. The camera's TCP is not trustworthy: when segments are lost it has been seen
 * to deliver extra or missing bytes inside a frame. So frames are only accepted if the next packet's magic follows
 * exactly; otherwise the frame is dropped and we hunt for the next magic at memory speed (never byte-wise recv). */
typedef enum { P_HUNT, P_HDR, P_PAY, P_SKIP, P_TAIL } pst_t;
typedef struct {
    pst_t st; int have, need; uint32_t len; uint8_t hdr[HDR]; uint8_t tail[4];
    int w; uint32_t hunted;  /* frame buffer being filled, -1 when none */
    bool first;
} parser_t;

static const uint8_t MAGIC[4] = { 0x66, 0xDD, 0xDD, 0x66 };

static void parse_chunk(parser_t *ps, const uint8_t *d, int n)
{
    while (n > 0) {
        switch (ps->st) {
        case P_HUNT: {
            /* find the magic, allowing it to straddle chunks: ps->have = matched prefix length */
            int i = 0;
            while (i < n) {
                uint8_t bt = d[i++];
                if (bt == MAGIC[ps->have]) ps->have++;
                else ps->have = (bt == MAGIC[0]) ? 1 : 0;
                if (ps->have == 4) break;
            }
            d += i; n -= i; ps->hunted += i;
            if (ps->have == 4) { if (ps->hunted > 4) ESP_LOGW(TAG, "hunt: next magic after %u bytes (tail was %02x%02x%02x%02x)", (unsigned)ps->hunted, ps->tail[0], ps->tail[1], ps->tail[2], ps->tail[3]); ps->hunted = 0; memcpy(ps->hdr, MAGIC, 4); ps->st = P_HDR; ps->have = 4; }
            break; }
        case P_HDR: {
            int t = HDR - ps->have; if (t > n) t = n;
            memcpy(ps->hdr + ps->have, d, t); ps->have += t; d += t; n -= t;
            if (ps->have == HDR) {
                ps->len = ps->hdr[0x10] | (ps->hdr[0x11] << 8) | (ps->hdr[0x12] << 16) | ((uint32_t)ps->hdr[0x13] << 24);
                g_bytes += HDR; ps->have = 0;
                if (ps->len == PAYLOAD) { ps->w = pick_free(); ps->st = P_PAY; g_stage = 3; }
                else if (ps->len < 4096) { ps->st = P_SKIP; }
                else { g_cs.resyncs++; ps->st = P_HUNT; }          /* implausible: not a header */
            }
            break; }
        case P_PAY: {
            int t = PAYLOAD - ps->have; if (t > n) t = n;
            memcpy(fbuf[ps->w] + ps->have, d, t); ps->have += t; d += t; n -= t; g_bytes += t;
            if (ps->have == PAYLOAD) { ps->st = P_TAIL; ps->have = 0; }
            break; }
        case P_SKIP: {
            int t = (int)ps->len - ps->have; if (t > n) t = n;
            ps->have += t; d += t; n -= t; g_bytes += t;
            if (ps->have == (int)ps->len) { ps->st = P_TAIL; ps->have = 0; ps->w = -1; }
            break; }
        case P_TAIL: {                                             /* the next 4 bytes must be the next magic */
            int t = 4 - ps->have; if (t > n) t = n;
            memcpy(ps->tail + ps->have, d, t); ps->have += t; d += t; n -= t;
            if (ps->have == 4) {
                bool ok = !memcmp(ps->tail, MAGIC, 4);
                if (ps->w >= 0) {                                  /* a frame just ended */
                    if (ok) {
                        if (ps->first) ps->first = false;          /* first frame after connect is stale */
                        else { xSemaphoreTake(mx, portMAX_DELAY); latest = ps->w; xSemaphoreGive(mx); xSemaphoreGive(newframe); g_cs.frames++; g_fr++; }
                    } else g_drop++;
                    ps->w = -1;
                }
                if (ok) { memcpy(ps->hdr, MAGIC, 4); ps->st = P_HDR; ps->have = 4; }
                else {                                             /* hunt; the 4 bytes may already hold a magic start */
                    g_cs.resyncs++; ps->st = P_HUNT; ps->have = 0; ps->hunted = 0;
                    parse_chunk(ps, ps->tail, 4);
                }
            }
            break; }
        }
    }
}

/* net_task only recv()s into internal-RAM slots; the parser task (lower priority) does the PSRAM copies, so a slow PSRAM
 * write no longer stops the socket from being drained (the camera drops bytes if our window stays closed). */
#define NSLOT 32
#define SLOTSZ 4096
typedef struct { int idx; int len; } slot_msg_t;      /* len -1: new connection (reset parser) */
static uint8_t *slots[NSLOT];
static QueueHandle_t q_free, q_full;
static volatile uint32_t g_ovf;

static void parse_task(void *p)
{
    parser_t ps = { .st = P_HUNT, .w = -1, .first = true };
    for (;;) {
        slot_msg_t m;
        if (xQueueReceive(q_full, &m, portMAX_DELAY) != pdTRUE) continue;
        if (m.len < 0) { ps = (parser_t){ .st = P_HUNT, .w = -1, .first = true }; }
        else { parse_chunk(&ps, slots[m.idx], m.len); }
        if (m.idx >= 0) xQueueSend(q_free, &m.idx, 0);
    }
}

static void stream_once(void)
{
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) { set_state(2, "socket failed"); return; }
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(5000) };
    if (inet_pton(AF_INET, g_ip, &a.sin_addr) != 1) { set_state(2, "bad camera IP"); close(s); return; }
    struct timeval tv = { .tv_sec = 2 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv); setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    set_state(0, "connecting...");
    if (connect(s, (struct sockaddr *)&a, sizeof a) != 0) { set_state(2, "connect failed"); close(s); return; }
    char req[160];
    int n = snprintf(req, sizeof req, "GET /stream?Type=RAW&Source=Raw&Frames=100000000 HTTP/1.1\r\nHost: %s\r\nConnection: keep-alive\r\n\r\n", g_ip);
    send(s, req, n, 0);
    static uint8_t rx[16384];
    /* response headers: scan until the blank line; whatever follows goes to the parser */
    int hl = 0; int body = -1;
    while (body < 0) {
        int r = recv(s, rx + hl, sizeof rx - hl, 0);
        if (r <= 0) { set_state(2, "no response"); close(s); return; }
        hl += r;
        for (int i = 3; i < hl; i++) if (!memcmp(rx + i - 3, "\r\n\r\n", 4)) { body = i + 1; break; }
        if (body < 0 && hl >= (int)sizeof rx) { set_state(2, "bad response"); close(s); return; }
    }
    if (!memmem(rx, body, " 200 ", 5)) { set_state(2, "camera refused"); close(s); return; }
    set_state(1, "live");
    parser_t ps = { .st = P_HUNT, .w = -1, .first = true };
    int64_t t0 = esp_timer_get_time(); uint64_t b0 = g_bytes; g_fr = 0;
    parse_chunk(&ps, rx + body, hl - body);
    for (;;) {
        g_stage = 0;
        int r = recv(s, rx, sizeof rx, 0);
        if (r <= 0) break;
        parse_chunk(&ps, rx, r);
        int64_t now = esp_timer_get_time();
        if (now - t0 > 1000000) {
            g_cs.fps = g_fr * 1e6f / (now - t0); g_cs.mbit = (g_bytes - b0) * 8.0f / (now - t0);
            ESP_LOGI(TAG, "%.1f fps  %.1f Mbit/s  frames=%u resync=%u dropped=%u", g_cs.fps, g_cs.mbit, (unsigned)g_cs.frames, (unsigned)g_cs.resyncs, (unsigned)g_drop);
            t0 = now; g_fr = 0; b0 = g_bytes;
        }
    }
    set_state(2, "stream lost");
    g_cs.fps = g_cs.mbit = 0;
    close(s);
}

static void net_task(void *p)
{
    for (;;) {
        if (!eth_ip()[0]) { set_state(0, eth_link() ? "waiting for DHCP" : "no LAN cable"); vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        stream_once();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void ffc_task(void *p)
{
    int s = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(80) };
    struct timeval tv = { .tv_sec = 3 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv); setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    if (inet_pton(AF_INET, g_ip, &a.sin_addr) == 1 && connect(s, (struct sockaddr *)&a, sizeof a) == 0) {
        char req[160]; int n = snprintf(req, sizeof req, "GET /cgi-bin/dmcmd?Command=KBD%%2CC HTTP/1.0\r\nHost: %s\r\n\r\n", g_ip);
        send(s, req, n, 0); char r[64]; recv(s, r, sizeof r, 0);
        ESP_LOGI(TAG, "FFC sent");
    }
    close(s); vTaskDelete(NULL);
}
void cam_ffc(void) { xTaskCreate(ffc_task, "ffc", 4096, NULL, 4, NULL); }

/* ------------------------------------------------------------------ palettes */
typedef struct { uint8_t r, g, b; } rgb_t;
typedef struct { const char *name; int n; rgb_t c[8]; } pal_t;
static const pal_t PALS[] = {
    { "Gray", 2, { {0,0,0}, {255,255,255} } },
    { "Ironbow", 7, { {0,0,0}, {32,0,90}, {160,0,120}, {230,70,20}, {255,170,0}, {255,255,120}, {255,255,255} } },
    { "Hot", 4, { {0,0,0}, {255,0,0}, {255,255,0}, {255,255,255} } },
    { "Rainbow", 6, { {0,0,160}, {0,120,255}, {0,255,200}, {120,255,0}, {255,200,0}, {255,0,0} } },
    { "Viridis", 5, { {68,1,84}, {59,82,139}, {33,145,140}, {94,201,98}, {253,231,37} } },
    { "Inferno", 5, { {0,0,4}, {87,16,110}, {188,55,84}, {249,142,9}, {252,255,164} } },
    { "Magma", 5, { {0,0,4}, {81,18,124}, {183,55,121}, {252,137,97}, {252,253,191} } },
    { "Turbo", 7, { {48,18,59}, {70,107,227}, {40,188,235}, {50,240,140}, {190,240,50}, {250,130,30}, {122,4,3} } },
    { "Ice", 5, { {0,0,0}, {0,40,120}, {0,160,255}, {200,240,255}, {255,255,255} } },
};
#define NPAL ((int)(sizeof PALS / sizeof PALS[0]))
int cam_pal_count(void) { return NPAL; }
const char *cam_pal_name(int i) { return PALS[(i % NPAL + NPAL) % NPAL].name; }

static uint16_t lut[256];
static void build_lut(int pal, bool inv)
{
    const pal_t *p = &PALS[(pal % NPAL + NPAL) % NPAL];
    for (int i = 0; i < 256; i++) {
        int k = inv ? 255 - i : i;
        float pos = k * (p->n - 1) / 255.0f; int a = (int)pos; if (a >= p->n - 1) a = p->n - 2;
        float f = pos - a;
        int r = p->c[a].r + (int)((p->c[a + 1].r - p->c[a].r) * f);
        int g = p->c[a].g + (int)((p->c[a + 1].g - p->c[a].g) * f);
        int b = p->c[a].b + (int)((p->c[a + 1].b - p->c[a].b) * f);
        lut[i] = RGB565(r, g, b);
    }
}

/* ------------------------------------------------------------------ render */
#define SAMPLE 3                           /* stride (coprime with 640 and 307200 is not required for a linear walk) */
static void analyse(const uint8_t *lo8, const uint8_t *hi8, float *plo, float *phi)
{
    static uint32_t hist[1024];
    memset(hist, 0, sizeof hist);
    int mn = 16383, mx_ = 0; uint32_t cnt = 0; uint64_t sum = 0;
    for (int y = 0; y < CAM_H; y += 4) {                    /* every 4th row, whole row: contiguous reads, 1/4 of the traffic */
        const uint8_t *l = lo8 + y * CAM_W, *h = hi8 + y * CAM_W;
        for (int x = 0; x < CAM_W; x++) {
            int v = ((h[x] << 8) | l[x]) & 0x3FFF;
            hist[v >> 4]++; sum += v; cnt++;
            if (v < mn) mn = v;
            if (v > mx_) mx_ = v;
        }
    }
    uint32_t q = cnt * 5 / 1000;            /* 0.5 % each tail, same as the PC viewers */
    uint32_t acc = 0; float l = 0, h = 16383;
    for (int b = 0; b < 1024; b++) {
        if (acc + hist[b] > q) { l = b * 16 + 16.0f * (q - acc) / (hist[b] ? hist[b] : 1); break; }
        acc += hist[b];
    }
    acc = 0;
    for (int b = 1023; b >= 0; b--) {
        if (acc + hist[b] > q) { h = (b + 1) * 16 - 16.0f * (q - acc) / (hist[b] ? hist[b] : 1); break; }
        acc += hist[b];
    }
    *plo = l; *phi = h;
    g_cs.vmin = (int)l; g_cs.vmax = (int)h; g_cs.vavg = (int)(sum / (cnt ? cnt : 1));
}

static int64_t last_frame_us;
static void render_task(void *p)
{
    gfx_set_render_task();
    static uint16_t row[CAM_W];
    static int xmap[VID_W];
    for (int x = 0; x < VID_W; x++) xmap[x] = x * CAM_W / VID_W;
    int cur = -1, last_pal = -1; bool last_inv = false;
    float wlo = 0, whi = 0; bool have_win = false;
    for (;;) {
        g_rcount++; g_rstage = 1;
        if (g_pause) { vTaskDelay(pdMS_TO_TICKS(30)); continue; }
        bool got = xSemaphoreTake(newframe, pdMS_TO_TICKS(40)) == pdTRUE, need = false;
        if (got) last_frame_us = esp_timer_get_time();
        if (got && !g_cv.freeze) {
            xSemaphoreTake(mx, portMAX_DELAY); cur = latest; busy = cur; xSemaphoreGive(mx); need = true;
        }
        if (g_dirty) { g_dirty = false; need = true; }
        if (gfx_panel_pending() && esp_timer_get_time() - last_frame_us > 200000) need = true;   /* panel rides along with the next video flip */
        if (!need) continue;
        if (cur < 0) {                                          /* no frame yet (cable out / connecting): keep the panel alive */
            gfx_wait_back(); gfx_fill(0, 0, VID_W, VID_H, C_BLACK); gfx_flush(0, VID_H); continue;
        }

        int64_t t0 = esp_timer_get_time(); 
        const uint8_t *lo8 = fbuf[cur], *hi8 = fbuf[cur] + NPIX;
        g_rstage = 2; float plo, phi; analyse(lo8, hi8, &plo, &phi);
        float tlo, thi;
        if (g_cv.agc) {
            float m = (phi - plo) * 0.05f + 2; tlo = plo - m; thi = phi + m;
            if (!have_win || fabsf(tlo - wlo) > 2048 || fabsf(thi - whi) > 2048) { wlo = tlo; whi = thi; have_win = true; }
            else { wlo += (tlo - wlo) * 0.25f; whi += (thi - whi) * 0.25f; }   /* ease: no flicker from frame to frame */
            g_cv.off = (int)((wlo + whi) / 2); g_cv.rng = (int)(whi - wlo);
        } else { wlo = g_cv.off - g_cv.rng / 2.0f; whi = g_cv.off + g_cv.rng / 2.0f; have_win = true; }
        int lo = (int)wlo, hi = (int)whi; if (hi <= lo) hi = lo + 1;
        g_cs.lo = lo; g_cs.hi = hi;
        if (g_cv.pal != last_pal || g_cv.invert != last_inv) { build_lut(g_cv.pal, g_cv.invert); last_pal = g_cv.pal; last_inv = g_cv.invert; }

        /* raw count -> final RGB565 in one lookup (rebuilt per frame; only the window itself needs arithmetic) */
        static uint16_t cmap[16384];
        {
            int l0 = lo < 0 ? 0 : (lo > 16383 ? 16383 : lo), h0 = hi < 0 ? 0 : (hi > 16384 ? 16384 : hi);
            for (int v = 0; v < l0; v++) cmap[v] = lut[0];
            float inv = 255.0f / (hi - lo);
            for (int v = l0; v < h0; v++) cmap[v] = lut[(int)((v - lo) * inv)];
            for (int v = h0; v < 16384; v++) cmap[v] = lut[255];
        }
        g_rstage = 3; gfx_wait_back(); g_rstage = 4;
        uint16_t *fb = gfx_fb();
        int last_sy = -1;
        for (int y = 0; y < VID_H; y++) {
            int sy = y * CAM_H / VID_H;
            uint16_t *dst = fb + (size_t)y * LCD_W;
            if (sy == last_sy) { memcpy(dst, dst - LCD_W, VID_W * 2); continue; }
            last_sy = sy;
            const uint8_t *l = lo8 + sy * CAM_W, *h = hi8 + sy * CAM_W;
            for (int x = 0; x < CAM_W; x += 4, dst += 5) {          /* 4 source px -> 5 screen px (x1.25): s0 s0 s1 s2 s3 */
                uint16_t c0 = cmap[((h[x] << 8) | l[x]) & 0x3FFF], c1 = cmap[((h[x + 1] << 8) | l[x + 1]) & 0x3FFF];
                uint16_t c2 = cmap[((h[x + 2] << 8) | l[x + 2]) & 0x3FFF], c3 = cmap[((h[x + 3] << 8) | l[x + 3]) & 0x3FFF];
                dst[0] = c0; dst[1] = c0; dst[2] = c1; dst[3] = c2; dst[4] = c3;
            }
        }
        int sx = g_cs.spot_x, sy = g_cs.spot_y;
        if (sx >= 0 && sy >= 0) {
            g_cs.spot_val = ((hi8[sy * CAM_W + sx] << 8) | lo8[sy * CAM_W + sx]) & 0x3FFF;
            int px = sx * VID_W / CAM_W, py = sy * VID_H / CAM_H;
            gfx_fill(px - 14, py - 1, 29, 3, C_BLACK); gfx_fill(px - 1, py - 14, 3, 29, C_BLACK);
            gfx_fill(px - 12, py, 25, 1, C_WHITE); gfx_fill(px, py - 12, 1, 25, C_WHITE);
            char t[24]; snprintf(t, sizeof t, "%d", g_cs.spot_val);
            gfx_text(px + 18 + 2 > VID_W - 80 ? px - 90 : px + 18, py + 18 > VID_H - 30 ? py - 40 : py + 18, t, C_WHITE, C_BLACK, 1);
        } else g_cs.spot_val = -1;
        if (g_cv.freeze) gfx_text(8, 8, "FROZEN", C_ACCENT, C_BLACK, 2);
        g_rstage = 5; gfx_flush(0, VID_H); g_rstage = 6; g_disp++; g_render_ms = (int)((esp_timer_get_time() - t0) / 1000);
        
    }
}

void cam_start(void)
{
    mx = xSemaphoreCreateMutex(); newframe = xSemaphoreCreateBinary();
    for (int i = 0; i < 3; i++) {
        fbuf[i] = heap_caps_malloc(PAYLOAD, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!fbuf[i]) { ESP_LOGE(TAG, "no PSRAM for frame buffer %d", i); return; }
        memset(fbuf[i], 0, PAYLOAD);
    }
    build_lut(g_cv.pal, g_cv.invert);
    xTaskCreatePinnedToCore(net_task, "camnet", 12288, NULL, 6, &h_net, 0); xTaskCreate(mon_task, "mon", 3072, NULL, 2, NULL);
    xTaskCreatePinnedToCore(render_task, "camrender", 8192, NULL, 4, &h_rend, 1);
}
const uint16_t *cam_lut(void) { return lut; }

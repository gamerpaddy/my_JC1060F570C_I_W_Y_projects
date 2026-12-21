/* HTTP server: live false-colour view (8-bit BMP per request), SD card browser/download, save trigger. */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <dirent.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "board.h"
#include "render.h"
#include "save.h"
#include "uvc_host.h"
#include "net.h"
#include "web_page.h"
#include "driver/jpeg_encode.h"

static const char *TAG = "web";
#include "esp_attr.h"
static WORD_ALIGNED_ATTR uint8_t xbuf[8192];   /* shared by all handlers (one httpd task); DMA-capable for SD reads */
#define CHUNK 8192

static esp_err_t h_root(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, WEB_PAGE, HTTPD_RESP_USE_STRLEN);
}

static void le16(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; }
static void le32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

/* The palette LUT has at most 256 distinct colours (it is pal[window index]): send the frame as an 8-bit indexed BMP. */
static esp_err_t h_live(httpd_req_t *r)
{
    static uint8_t *c2i;                        /* rgb565 -> palette index */
    static uint8_t *idx14;                      /* raw 14 bit -> palette index */
    uint8_t *buf = xbuf;
    if (!c2i) c2i = heap_caps_malloc(65536, MALLOC_CAP_SPIRAM);
    if (!idx14) idx14 = heap_caps_malloc(16384, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!c2i || !idx14) { httpd_resp_send_500(r); return ESP_FAIL; }
    if (!render_snapshot_acquire(1500)) { httpd_resp_set_status(r, "503 Service Unavailable"); httpd_resp_sendstr(r, "no frame"); return ESP_OK; }
    const uint16_t *raw, *lut; int sw, sh;
    render_snapshot_get(&raw, &lut, &sw, &sh);
    const int dec = strstr(r->uri, "half=1") ? 2 : 1;          /* nearest-neighbour decimation */
    const int w = sw / dec, h = sh / dec;
    uint16_t pal[256]; int np = 0;
    memset(c2i, 0xFF, 65536);
    for (int i = 0; i < 16384; i++) {
        uint16_t c = lut[i];
        if (c2i[c] == 0xFF) { if (np < 256) { pal[np] = c; c2i[c] = np++; } else c2i[c] = np - 1; }
        idx14[i] = c2i[c];
    }
    const int stride = (w + 3) & ~3;
    uint8_t hd[54 + 1024] = {0};
    hd[0] = 'B'; hd[1] = 'M';
    le32(hd + 2, sizeof hd + stride * h); le32(hd + 10, sizeof hd); le32(hd + 14, 40);
    le32(hd + 18, w); le32(hd + 22, h); le16(hd + 26, 1); le16(hd + 28, 8); le32(hd + 34, stride * h); le32(hd + 46, 256);
    for (int i = 0; i < np; i++) {
        uint16_t c = pal[i];
        uint8_t R = (c >> 8) & 0xF8, G = (c >> 3) & 0xFC, B = (c << 3) & 0xF8;
        hd[54 + i * 4] = B | (B >> 5); hd[55 + i * 4] = G | (G >> 6); hd[56 + i * 4] = R | (R >> 5);
    }
    httpd_resp_set_type(r, "image/bmp");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    esp_err_t e = httpd_resp_send_chunk(r, (const char *)hd, sizeof hd);
    int fill = 0;
    for (int y = h - 1; y >= 0 && e == ESP_OK; y--) {
        const uint16_t *p = raw + (size_t)(y * dec) * sw;
        uint8_t *o = buf + fill;
        for (int x = 0; x < w; x++) o[x] = idx14[p[x * dec] & 0x3FFF];
        for (int x = w; x < stride; x++) o[x] = 0;
        fill += stride;
        if (fill + stride > CHUNK) { e = httpd_resp_send_chunk(r, (const char *)buf, fill); fill = 0; }
    }
    if (e == ESP_OK && fill) e = httpd_resp_send_chunk(r, (const char *)buf, fill);
    render_snapshot_release();
    if (e == ESP_OK) httpd_resp_send_chunk(r, NULL, 0);
    return e;
}

/* ---- MJPEG live stream: a producer task encodes frames (hardware JPEG) while someone watches; each viewer task sends the newest ---- */
#define NJ 3
#define JOUT (128 * 1024)
static jpeg_encoder_handle_t jenc;
static uint8_t *jout[NJ];
static size_t jin_sz, jout_sz;
static volatile uint32_t jlen[NJ], g_seq;
static volatile int g_cur = -1, g_sending = -1, g_streamers, g_dec = 1;
static volatile float g_sfps, g_encms, g_gapms;

static void jpg_task(void *arg)
{
    int64_t t_fps = esp_timer_get_time(); int n_fps = 0;
    uint32_t last = 0;
    for (;;) {
        render_stream_enable(g_streamers > 0);
        if (!g_streamers) { g_sfps = 0; vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        uint16_t *buf; int w, h, idx; uint32_t seq;
        if (!render_stream_get(&buf, &w, &h, &seq, &idx) || seq == last) { vTaskDelay(1); continue; }
        last = seq;
        int k = 0;
        while (k == g_cur || k == g_sending) k++;
        jpeg_encode_cfg_t cfg = { .height = h, .width = w, .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
                                  .sub_sample = JPEG_DOWN_SAMPLING_YUV420, .image_quality = 75 };
        uint32_t n = 0;
        int64_t te0 = esp_timer_get_time();
        esp_err_t e = jpeg_encoder_process(jenc, &cfg, (const uint8_t *)buf, (uint32_t)w * h * 2, jout[k], jout_sz, &n);
        g_encms = g_encms * 0.9f + 0.1f * (esp_timer_get_time() - te0) / 1000.0f;
        render_stream_release();
        if (e != ESP_OK || !n) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        jlen[k] = n; g_cur = k; g_seq++;
        n_fps++;
        int64_t now = esp_timer_get_time();
        if (now - t_fps > 1000000) { g_sfps = n_fps * 1e6f / (now - t_fps); n_fps = 0; t_fps = now; }
    }
}

static void stream_task(void *arg)
{
    httpd_req_t *r = arg;
    g_streamers++;
    httpd_resp_set_type(r, "multipart/x-mixed-replace;boundary=f");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    uint32_t last = g_seq;
    int64_t wait0 = esp_timer_get_time();
    for (;;) {
        while (g_seq == last) {
            vTaskDelay(1);
            if (esp_timer_get_time() - wait0 > 4000000) goto done;
        }
        wait0 = esp_timer_get_time();
        int k = g_cur; g_sending = k; last = g_seq;
        char hd[96];
        int hl = snprintf(hd, sizeof hd, "\r\n--f\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)jlen[k]);
        if (httpd_resp_send_chunk(r, hd, hl) != ESP_OK || httpd_resp_send_chunk(r, (const char *)jout[k], jlen[k]) != ESP_OK) { g_sending = -1; break; }
        g_sending = -1;
    }
done:
    g_streamers--;
    httpd_resp_send_chunk(r, NULL, 0);
    httpd_req_async_handler_complete(r);
    vTaskDelete(NULL);
}

static esp_err_t h_stream(httpd_req_t *r)
{
    if (g_streamers) { httpd_resp_set_status(r, "503 Service Unavailable"); return httpd_resp_sendstr(r, "stream busy"); }
    httpd_req_t *copy;
    if (httpd_req_async_handler_begin(r, &copy) != ESP_OK) { httpd_resp_send_500(r); return ESP_FAIL; }
    if (xTaskCreate(stream_task, "stream", 4096, copy, 6, NULL) != pdPASS) { httpd_req_async_handler_complete(copy); return ESP_FAIL; }
    return ESP_OK;
}

static bool jpg_init(void)
{
    jpeg_encode_engine_cfg_t ec = { .timeout_ms = 200 };
    if (jpeg_new_encoder_engine(&ec, &jenc) != ESP_OK) return false;
    jpeg_encode_memory_alloc_cfg_t mi = { .buffer_direction = JPEG_ENC_ALLOC_INPUT_BUFFER };
    jpeg_encode_memory_alloc_cfg_t mo = { .buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER };
    uint16_t *sin[3];
    for (int i = 0; i < 3; i++) { sin[i] = jpeg_alloc_encoder_mem(640 * 480 * 2, &mi, &jin_sz); if (!sin[i]) return false; }
    render_stream_set_buffers(sin[0], sin[1], sin[2]);
    for (int i = 0; i < NJ; i++) jout[i] = jpeg_alloc_encoder_mem(JOUT, &mo, &jout_sz);
    for (int i = 0; i < NJ; i++) if (!jout[i]) return false;
    xTaskCreatePinnedToCore(jpg_task, "jpg", 4096, NULL, 6, NULL, 0);
    return true;
}

extern float g_stg[5], g_stg2[2];
static esp_err_t h_info(httpd_req_t *r)
{
    rinfo_t ri; uvc_stats_t st;
    render_get_info(&ri); uvc_get_stats(&st);
    char b[400], d[64];
    uvc_debug(d, sizeof d);
    snprintf(b, sizeof b, "{\"stg\":\"%.0f/%.0f/%.0f/%.0f/%.0f\",\"conv_copy\":\"%.0f/%.0f\",\"rms\":%.1f,\"enc\":%.1f,\"sfps\":%.1f,\"dbg\":\"%s\",\"free\":%u,\"w\":%d,\"h\":%d,\"lo\":%d,\"hi\":%d,\"vmin\":%d,\"vmax\":%d,\"centre\":%d,\"fps\":%.1f}",
             g_stg[0], g_stg[1], g_stg[2], g_stg[3], g_stg[4], g_stg2[0], g_stg2[1], ri.render_ms, g_encms, g_sfps, d, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), ri.w, ri.h, ri.lo, ri.hi, ri.vmin, ri.vmax, ri.centre, st.fps);
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_send(r, b, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_save(httpd_req_t *r)
{
    if (r->method == HTTP_POST) save_request();
    httpd_resp_set_type(r, "text/plain");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, save_status(), HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_files(httpd_req_t *r)
{
    httpd_resp_set_type(r, "application/json");
    if (board_sd_mount() != ESP_OK) return httpd_resp_send(r, "{\"err\":\"no SD card\"}", HTTPD_RESP_USE_STRLEN);
    DIR *d = opendir("/sdcard");
    if (!d) return httpd_resp_send(r, "{\"err\":\"cannot read SD card\"}", HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(r, "{\"files\":[", HTTPD_RESP_USE_STRLEN);
    struct dirent *de; int n = 0;
    while ((de = readdir(d))) {
        char path[300], line[360];
        snprintf(path, sizeof path, "/sdcard/%s", de->d_name);
        struct stat st;
        if (stat(path, &st) != 0 || S_ISDIR(st.st_mode)) continue;
        if (strchr(de->d_name, '"') || strchr(de->d_name, '\\')) continue;
        snprintf(line, sizeof line, "%s{\"n\":\"%s\",\"s\":%ld}", n++ ? "," : "", de->d_name, (long)st.st_size);
        if (httpd_resp_send_chunk(r, line, HTTPD_RESP_USE_STRLEN) != ESP_OK) break;
    }
    closedir(d);
    httpd_resp_send_chunk(r, "]}", HTTPD_RESP_USE_STRLEN);
    return httpd_resp_send_chunk(r, NULL, 0);
}

static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '%' && s[1] && s[2]) { char h[3] = { s[1], s[2], 0 }; *o++ = (char)strtol(h, NULL, 16); s += 2; }
        else *o++ = *s;
    }
    *o = 0;
}

static esp_err_t h_file(httpd_req_t *r)
{
    char name[200];
    strlcpy(name, r->uri + 3, sizeof name);
    bool dl = false;
    char *q = strchr(name, '?');
    if (q) { dl = strstr(q, "dl=1") != NULL; *q = 0; }
    url_decode(name);
    if (!name[0] || strchr(name, '/') || strchr(name, '\\') || strstr(name, "..")) { httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "bad name"); return ESP_OK; }
    if (board_sd_mount() != ESP_OK) { httpd_resp_set_status(r, "503 Service Unavailable"); httpd_resp_sendstr(r, "no SD card"); return ESP_OK; }
    char path[260];
    snprintf(path, sizeof path, "/sdcard/%s", name);
    FILE *f = fopen(path, "rb");
    if (!f) { httpd_resp_send_err(r, HTTPD_404_NOT_FOUND, "not found"); return ESP_OK; }
    const char *ext = strrchr(name, '.');
    const char *type = "application/octet-stream";
    if (ext && !strcasecmp(ext, ".bmp") && !dl) type = "image/bmp";
    else if (ext && (!strcasecmp(ext, ".tif") || !strcasecmp(ext, ".tiff"))) type = "image/tiff";
    httpd_resp_set_type(r, type);
    if (dl) {
        char cd[240];
        snprintf(cd, sizeof cd, "attachment; filename=\"%s\"", name);
        httpd_resp_set_hdr(r, "Content-Disposition", cd);
    }
    uint8_t *buf = xbuf;
    esp_err_t e = ESP_OK;
    size_t n;
    while (e == ESP_OK && (n = fread(buf, 1, CHUNK, f)) > 0) e = httpd_resp_send_chunk(r, (const char *)buf, n);
    if (e == ESP_OK && ferror(f)) ESP_LOGW(TAG, "read error");
    ESP_LOGI(TAG, "file %s: e=%d buf=%p", path, (int)e, buf);
    fclose(f);
    if (e == ESP_OK) httpd_resp_send_chunk(r, NULL, 0);
    return e;
}

/* /api/speed: 1 MB from RAM, to separate network speed from SD speed */
static esp_err_t h_speed(httpd_req_t *r)
{
    httpd_resp_set_type(r, "application/octet-stream");
    bool pz = strstr(r->uri, "pause=1") != NULL;
    if (pz) { g_render_pause = true; vTaskDelay(pdMS_TO_TICKS(100)); }
    for (int i = 0; i < 128; i++) if (httpd_resp_send_chunk(r, (const char *)xbuf, CHUNK) != ESP_OK) { g_render_pause = false; return ESP_FAIL; }
    g_render_pause = false;
    return httpd_resp_send_chunk(r, NULL, 0);
}

/* /api/sd: card bus mode + raw read speed of the biggest file */
static esp_err_t h_sd(httpd_req_t *r)
{
    char info[160], out[300];
    if (board_sd_mount() != ESP_OK) return httpd_resp_send(r, "no SD card", HTTPD_RESP_USE_STRLEN);
    board_sd_info(info, sizeof info);
    long total = 0; int64_t us = 0;
    DIR *d = opendir("/sdcard"); struct dirent *de; char best[300] = ""; long bs = 0;
    while (d && (de = readdir(d))) {
        char p[300]; struct stat st; snprintf(p, sizeof p, "/sdcard/%s", de->d_name);
        if (stat(p, &st) == 0 && !S_ISDIR(st.st_mode) && st.st_size > bs) { bs = st.st_size; strlcpy(best, p, sizeof best); }
    }
    if (d) closedir(d);
    FILE *f = best[0] ? fopen(best, "rb") : NULL;
    if (f) {
        int64_t t0 = esp_timer_get_time();
        size_t n;
        while (total < (2 << 20) && (n = fread(xbuf, 1, sizeof xbuf, f)) > 0) total += n;
        us = esp_timer_get_time() - t0;
        fclose(f);
    }
    snprintf(out, sizeof out, "%s\nread %ld bytes in %lld ms = %.2f MB/s", info, total, (long long)(us / 1000), us ? (double)total / us : 0.0);
    httpd_resp_set_type(r, "text/plain");
    return httpd_resp_send(r, out, HTTPD_RESP_USE_STRLEN);
}

#include "esp_wifi.h"
static esp_err_t h_wifi(httpd_req_t *r)
{
    wifi_ap_record_t ap; char o[260];
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return httpd_resp_send(r, "not connected", HTTPD_RESP_USE_STRLEN);
    wifi_bandwidth_t bw = 0; esp_wifi_get_bandwidth(WIFI_IF_STA, &bw);
    wifi_ps_type_t ps; esp_wifi_get_ps(&ps);
    int8_t txp = 0; esp_wifi_get_max_tx_power(&txp);
    snprintf(o, sizeof o, "rssi %d dBm, ch %d, 11b %d g %d n %d ax %d, bw cfg %d, ps %d, txpower %d (0.25dBm)", ap.rssi, ap.primary,
             ap.phy_11b, ap.phy_11g, ap.phy_11n, ap.phy_11ax, (int)bw, (int)ps, txp);
    return httpd_resp_send(r, o, HTTPD_RESP_USE_STRLEN);
}

/* POST /api/del?f=<name>: delete one file in the SD root (the page asks for confirmation first) */
static esp_err_t h_del(httpd_req_t *r)
{
    char name[200] = "";
    const char *q = strchr(r->uri, '?');
    if (q && strstr(q, "f=")) strlcpy(name, strstr(q, "f=") + 2, sizeof name);
    char *amp = strchr(name, '&'); if (amp) *amp = 0;
    url_decode(name);
    httpd_resp_set_type(r, "text/plain");
    if (!name[0] || strchr(name, '/') || strchr(name, '\\') || strstr(name, "..")) { httpd_resp_set_status(r, "400 Bad Request"); return httpd_resp_sendstr(r, "bad name"); }
    if (board_sd_mount() != ESP_OK) { httpd_resp_set_status(r, "503 Service Unavailable"); return httpd_resp_sendstr(r, "no SD card"); }
    char path[260];
    snprintf(path, sizeof path, "/sdcard/%s", name);
    struct stat st;
    if (stat(path, &st) != 0 || S_ISDIR(st.st_mode)) { httpd_resp_set_status(r, "404 Not Found"); return httpd_resp_sendstr(r, "not found"); }
    if (remove(path) != 0) { httpd_resp_set_status(r, "500 Internal Server Error"); return httpd_resp_sendstr(r, "delete failed"); }
    ESP_LOGI(TAG, "deleted %s", path);
    return httpd_resp_sendstr(r, "deleted");
}

#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
/* No Nagle: the headers and the body go out as separate small writes, and Nagle + the PC's delayed ACK stalls each by ~200 ms */
static esp_err_t on_open(httpd_handle_t h, int fd)
{
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    return ESP_OK;
}

#include "esp_async_memcpy.h"
static SemaphoreHandle_t bsem;
static bool bcb(async_memcpy_handle_t h, async_memcpy_event_t *e, void *a)
{
    BaseType_t hp = pdFALSE; xSemaphoreGiveFromISR(bsem, &hp); return hp == pdTRUE;
}
/* /api/bench: CPU vs GDMA for the render's two PSRAM streams */
static esp_err_t h_bench(httpd_req_t *r)
{
    static async_memcpy_handle_t mc;
    static uint8_t *A, *B;
    static WORD_ALIGNED_ATTR uint8_t stage[8192] __attribute__((aligned(64)));
    char o[600]; int n = 0;
    if (!A) { A = heap_caps_aligned_alloc(64, 640 * 1024, MALLOC_CAP_SPIRAM); B = heap_caps_aligned_alloc(64, 1200 * 1024, MALLOC_CAP_SPIRAM); memset(A, 1, 640 * 1024); memset(B, 2, 1200 * 1024); bsem = xSemaphoreCreateBinary(); }
    if (!mc) {
        async_memcpy_config_t c = ASYNC_MEMCPY_DEFAULT_CONFIG(); c.backlog = 16; c.dma_burst_size = 64;
        esp_err_t e = esp_async_memcpy_install_gdma_axi(&c, &mc);
        if (e != ESP_OK) { n += snprintf(o + n, sizeof o - n, "axi install: %s\n", esp_err_to_name(e)); mc = NULL; }
    }
    int64_t t;
    t = esp_timer_get_time(); for (int i = 0; i < 120; i++) memcpy(stage, A + i * 5120, 5120); int64_t t1 = esp_timer_get_time() - t;
    n += snprintf(o + n, sizeof o - n, "cpu PSRAM->int 614KB: %d ms\n", (int)(t1 / 1000));
    t = esp_timer_get_time(); for (int i = 0; i < 600; i++) memcpy(B + (size_t)i * 2048, stage, 1600); t1 = esp_timer_get_time() - t;
    n += snprintf(o + n, sizeof o - n, "cpu int->PSRAM 600x1600B: %d ms\n", (int)(t1 / 1000));
    if (mc) {
        esp_err_t e = ESP_OK; int ok = 0;
        t = esp_timer_get_time();
        for (int i = 0; i < 120 && e == ESP_OK; i++) { e = esp_async_memcpy(mc, stage, A + i * 5120, 5120, bcb, NULL); if (e == ESP_OK) { xSemaphoreTake(bsem, pdMS_TO_TICKS(100)); ok++; } }
        t1 = esp_timer_get_time() - t;
        n += snprintf(o + n, sizeof o - n, "dma PSRAM->int 614KB: %d ms (%d ok, %s)\n", (int)(t1 / 1000), ok, esp_err_to_name(e));
        e = ESP_OK; ok = 0;
        t = esp_timer_get_time();
        for (int i = 0; i < 600 && e == ESP_OK; i++) { e = esp_async_memcpy(mc, B + (size_t)i * 2048, stage, 1600, bcb, NULL); if (e == ESP_OK) { xSemaphoreTake(bsem, pdMS_TO_TICKS(100)); ok++; } }
        t1 = esp_timer_get_time() - t;
        n += snprintf(o + n, sizeof o - n, "dma int->PSRAM 600x1600B: %d ms (%d ok, %s)\n", (int)(t1 / 1000), ok, esp_err_to_name(e));
    }
    httpd_resp_set_type(r, "text/plain");
    return httpd_resp_send(r, o, HTTPD_RESP_USE_STRLEN);
}

void web_start(void)
{
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.stack_size = 8192;
    c.max_uri_handlers = 16;
    c.max_open_sockets = 6;
    c.lru_purge_enable = true;
    c.uri_match_fn = httpd_uri_match_wildcard;
    c.send_wait_timeout = 10; c.recv_wait_timeout = 10;
    c.core_id = 0;
    c.open_fn = on_open;
    c.task_priority = 12;                      /* above the GUI task (7) */
    httpd_handle_t srv;
    if (httpd_start(&srv, &c) != ESP_OK) { ESP_LOGE(TAG, "httpd start failed"); return; }
    const httpd_uri_t u[] = {
        { .uri = "/",          .method = HTTP_GET,  .handler = h_root },
        { .uri = "/stream.mjpg", .method = HTTP_GET, .handler = h_stream },
        { .uri = "/live.bmp",  .method = HTTP_GET,  .handler = h_live },
        { .uri = "/api/info",  .method = HTTP_GET,  .handler = h_info },
        { .uri = "/api/save",  .method = HTTP_GET,  .handler = h_save },
        { .uri = "/api/save",  .method = HTTP_POST, .handler = h_save },
        { .uri = "/api/files", .method = HTTP_GET,  .handler = h_files },
        { .uri = "/api/speed", .method = HTTP_GET,  .handler = h_speed },
        { .uri = "/api/sd",    .method = HTTP_GET,  .handler = h_sd },
        { .uri = "/api/wifi",  .method = HTTP_GET,  .handler = h_wifi },
        { .uri = "/api/del",   .method = HTTP_POST, .handler = h_del },
        { .uri = "/api/bench", .method = HTTP_GET,  .handler = h_bench },
        { .uri = "/f/*",       .method = HTTP_GET,  .handler = h_file },
    };
    for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) httpd_register_uri_handler(srv, &u[i]);
    if (!jpg_init()) ESP_LOGE(TAG, "jpeg encoder init failed");
    ESP_LOGI(TAG, "web server started");
}

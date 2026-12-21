/*
 * Network cameras: discovery (ONVIF WS-Discovery + RTSP port sweep) and live view.
 * Live view = JPEG snapshots (Hikvision ISAPI first, then common vendor URLs) decoded by the hardware JPEG
 * engine and scaled into the frame buffer. There is no H.264/H.265 decoder on this chip, so RTSP itself is not decoded.
 */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_http_client.h"
#include "driver/jpeg_decode.h"
#include "esp_rom_md5.h"
#include "mbedtls/base64.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "nw.h"
#include "board.h"
#include "det.h"

static const char *TAG = "cam";

static cam_t s_cam[CAM_MAX];
static SemaphoreHandle_t s_mx;

static void cams_save(void)
{
    nvs_handle_t h;
    if (nvs_open("cams", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "list", s_cam, sizeof s_cam);
    nvs_commit(h); nvs_close(h);
}

void cam_init(void)
{
    s_mx = xSemaphoreCreateMutex();
    nvs_handle_t h;
    size_t n = sizeof s_cam;
    bool ok = false;
    if (nvs_open("cams", NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, "list", s_cam, &n) == ESP_OK && n == sizeof s_cam;
        nvs_close(h);
    }
    if (!ok) memset(s_cam, 0, sizeof s_cam);     /* cameras and logins are entered on the CAMS tab */
}

int cam_saved(cam_t *out)
{
    xSemaphoreTake(s_mx, portMAX_DELAY);
    memcpy(out, s_cam, sizeof s_cam);
    xSemaphoreGive(s_mx);
    int n = 0;
    for (int i = 0; i < CAM_MAX; i++) if (out[i].used) n++;
    return n;
}

int cam_add(const char *ip, const char *name)
{
    xSemaphoreTake(s_mx, portMAX_DELAY);
    int slot = -1;
    for (int i = 0; i < CAM_MAX; i++) if (s_cam[i].used && !strcmp(s_cam[i].ip, ip)) { slot = i; break; }
    if (slot < 0) for (int i = 0; i < CAM_MAX; i++) if (!s_cam[i].used) {
        slot = i;
        memset(&s_cam[i], 0, sizeof s_cam[i]);
        s_cam[i].used = true;
        strlcpy(s_cam[i].ip, ip, sizeof s_cam[i].ip);
        strlcpy(s_cam[i].name, name && name[0] ? name : "CAMERA", sizeof s_cam[i].name);
        /* default login: same as the first saved camera */
        for (int k = 0; k < CAM_MAX; k++) if (k != i && s_cam[k].used) {
            strlcpy(s_cam[i].user, s_cam[k].user, sizeof s_cam[i].user);
            strlcpy(s_cam[i].pass, s_cam[k].pass, sizeof s_cam[i].pass);
            break;
        }
        cams_save();
        break;
    }
    xSemaphoreGive(s_mx);
    return slot;
}

void cam_set_cred(int slot, const char *user, const char *pass)
{
    if (slot < 0 || slot >= CAM_MAX) return;
    xSemaphoreTake(s_mx, portMAX_DELAY);
    if (s_cam[slot].used) {
        strlcpy(s_cam[slot].user, user, sizeof s_cam[slot].user);
        strlcpy(s_cam[slot].pass, pass, sizeof s_cam[slot].pass);
        cams_save();
    }
    xSemaphoreGive(s_mx);
}

void cam_remove(int slot)
{
    if (slot < 0 || slot >= CAM_MAX) return;
    xSemaphoreTake(s_mx, portMAX_DELAY);
    memset(&s_cam[slot], 0, sizeof s_cam[slot]);
    cams_save();
    xSemaphoreGive(s_mx);
}

/* ------------------------------------------------------------------ discovery */
#define FOUND_MAX 24
static cam_found_t s_found[FOUND_MAX];
static int s_found_n;
static volatile bool s_scanning;

static cam_found_t *found_get(const char *ip)
{
    for (int i = 0; i < s_found_n; i++) if (!strcmp(s_found[i].ip, ip)) return &s_found[i];
    if (s_found_n >= FOUND_MAX) return NULL;
    cam_found_t *f = &s_found[s_found_n++];
    memset(f, 0, sizeof *f);
    strlcpy(f->ip, ip, sizeof f->ip);
    return f;
}

static const char PROBE[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?><e:Envelope xmlns:e=\"http://www.w3.org/2003/05/soap-envelope\" "
    "xmlns:w=\"http://schemas.xmlsoap.org/ws/2004/08/addressing\" xmlns:d=\"http://schemas.xmlsoap.org/ws/2005/04/discovery\" "
    "xmlns:dn=\"http://www.onvif.org/ver10/network/wsdl\"><e:Header><w:MessageID>uuid:84ede3de-7dec-11d0-c360-f01234567890</w:MessageID>"
    "<w:To e:mustUnderstand=\"true\">urn:schemas-xmlsoap-org:ws:2005:04:discovery</w:To>"
    "<w:Action a:mustUnderstand=\"true\" xmlns:a=\"http://schemas.xmlsoap.org/ws/2004/08/addressing\">"
    "http://schemas.xmlsoap.org/ws/2005/04/discovery/Probe</w:Action></e:Header><e:Body><d:Probe>"
    "<d:Types>dn:NetworkVideoTransmitter</d:Types></d:Probe></e:Body></e:Envelope>";

static void scope_value(const char *xml, const char *key, char *out, size_t n)
{
    const char *p = strstr(xml, key);
    if (!p) return;
    p += strlen(key);
    size_t i = 0;
    while (*p && *p != ' ' && *p != '<' && i + 1 < n) {
        if (*p == '%' && p[1] == '2' && p[2] == '0') { out[i++] = ' '; p += 3; continue; }
        out[i++] = *p++;
    }
    out[i] = 0;
}

static void ws_discovery(void)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return;
    struct timeval tv = { .tv_sec = 0, .tv_usec = 300000 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    struct sockaddr_in dst = { .sin_family = AF_INET, .sin_port = htons(3702) };
    inet_pton(AF_INET, "239.255.255.250", &dst.sin_addr);
    for (int k = 0; k < 2; k++) sendto(s, PROBE, sizeof PROBE - 1, 0, (struct sockaddr *)&dst, sizeof dst);
    char *buf = malloc(4096);
    int64_t end = esp_timer_get_time() + 3500000;
    while (buf && esp_timer_get_time() < end) {
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        int n = recvfrom(s, buf, 4095, 0, (struct sockaddr *)&from, &fl);
        if (n <= 0) continue;
        buf[n] = 0;
        char ip[16];
        inet_ntop(AF_INET, &from.sin_addr, ip, sizeof ip);
        cam_found_t *f = found_get(ip);
        if (!f) continue;
        f->onvif = true;
        char name[20] = "", hw[24] = "";
        scope_value(buf, "onvif://www.onvif.org/name/", name, sizeof name);
        scope_value(buf, "onvif://www.onvif.org/hardware/", hw, sizeof hw);
        snprintf(f->info, sizeof f->info, "ONVIF %s %s", name, hw);
    }
    free(buf);
    close(s);
}

static void port_sweep(void)
{
    esp_netif_t *nif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ii;
    if (!nif || esp_netif_get_ip_info(nif, &ii) != ESP_OK || !ii.ip.addr) return;
    uint32_t base = ntohl(ii.ip.addr & ii.netmask.addr);
    uint32_t mask = ntohl(ii.netmask.addr);
    uint32_t cnt = ~mask;
    if (cnt > 254) cnt = 254;                         /* never sweep more than a /24 */
    enum { BATCH = 40 };
    for (uint32_t start = 1; start <= cnt; start += BATCH) {
        int fds[BATCH]; uint32_t addrs[BATCH]; int nfd = 0;
        fd_set wf; FD_ZERO(&wf);
        int maxfd = -1;
        for (uint32_t h = start; h < start + BATCH && h <= cnt; h++) {
            uint32_t a = base + h;
            if (htonl(a) == ii.ip.addr) continue;
            int s = socket(AF_INET, SOCK_STREAM, 0);
            if (s < 0) break;
            fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
            struct sockaddr_in d = { .sin_family = AF_INET, .sin_port = htons(554), .sin_addr.s_addr = htonl(a) };
            connect(s, (struct sockaddr *)&d, sizeof d);
            fds[nfd] = s; addrs[nfd] = a; nfd++;
            FD_SET(s, &wf);
            if (s > maxfd) maxfd = s;
        }
        struct timeval tv = { .tv_sec = 0, .tv_usec = 900000 };
        if (maxfd >= 0 && select(maxfd + 1, NULL, &wf, NULL, &tv) > 0) {
            for (int i = 0; i < nfd; i++) {
                if (!FD_ISSET(fds[i], &wf)) continue;
                int err = 1; socklen_t el = sizeof err;
                getsockopt(fds[i], SOL_SOCKET, SO_ERROR, &err, &el);
                if (err == 0) {
                    char ip[16];
                    struct in_addr ia = { .s_addr = htonl(addrs[i]) };
                    inet_ntop(AF_INET, &ia, ip, sizeof ip);
                    cam_found_t *f = found_get(ip);
                    if (f) { f->rtsp = true; if (!f->info[0]) strlcpy(f->info, "RTSP port 554 open", sizeof f->info); }
                }
            }
        }
        for (int i = 0; i < nfd; i++) close(fds[i]);
    }
}

static bool V_run_flag(void);
static void scan_task(void *arg)
{
    nw_info_t wi;
    nw_info(&wi);
    if (wi.state == NW_CONNECTED) {
        ws_discovery();
        port_sweep();
    }
    s_scanning = false;
    if (!V_run_flag()) nw_cam_busy(false);
    vTaskDelete(NULL);
}

void cam_scan(void)
{
    if (s_scanning) return;
    s_found_n = 0;
    s_scanning = true;
    nw_cam_busy(true);
    xTaskCreate(scan_task, "camscan", 6144, NULL, 3, NULL);
}
bool cam_scanning(void) { return s_scanning; }
int cam_found(cam_found_t *out, int max)
{
    int n = s_found_n < max ? s_found_n : max;
    memcpy(out, s_found, n * sizeof *out);
    return n;
}

/* ------------------------------------------------------------------ live view */
static const char *const PATHS[] = {
    "/ISAPI/Streaming/channels/101/picture",
    "/ISAPI/Streaming/channels/102/picture",
    "/cgi-bin/snapshot.cgi",
    "/snapshot.jpg",
    "/onvif/snapshot",
    "/image/jpeg.cgi",
};
#define NPATHS ((int)(sizeof PATHS / sizeof PATHS[0]))

typedef struct { uint8_t *buf; size_t cap, len; bool over; char www[300]; } body_t;

static esp_err_t http_ev(esp_http_client_event_t *e)
{
    body_t *b = e->user_data;
    if (e->event_id == HTTP_EVENT_HEADER_SENT || e->event_id == HTTP_EVENT_ON_CONNECTED) b->len = 0, b->over = false;
    if (e->event_id == HTTP_EVENT_ON_HEADER && e->header_key && !strcasecmp(e->header_key, "WWW-Authenticate"))
        strlcpy(b->www, e->header_value, sizeof b->www);
    if (e->event_id == HTTP_EVENT_ON_DATA && e->data_len > 0) {
        if (b->len + e->data_len > b->cap) b->over = true;
        else { memcpy(b->buf + b->len, e->data, e->data_len); b->len += e->data_len; }
    }
    return ESP_OK;
}



/* minimal HTTP/1.0 GET over a plain socket; response lands in b->buf (body only). returns status code or -1 */
static int http_get(const char *ip, const char *path, const char *auth, body_t *b)
{
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return -1;
    struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    struct sockaddr_in d = { .sin_family = AF_INET, .sin_port = htons(80) };
    inet_pton(AF_INET, ip, &d.sin_addr);
    if (connect(s, (struct sockaddr *)&d, sizeof d) != 0) { close(s); return -1; }
    char req[900];
    int n = snprintf(req, sizeof req, "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: zigsocket\r\nAccept: */*\r\n%s%s%s\r\n",
                     path, ip, auth && auth[0] ? "Authorization: " : "", auth && auth[0] ? auth : "", auth && auth[0] ? "\r\n" : "");
    if (send(s, req, n, 0) != n) { close(s); return -1; }
    size_t len = 0;
    while (len < b->cap) {
        int r = recv(s, b->buf + len, b->cap - len, 0);
        if (r <= 0) break;
        len += r;
    }
    close(s);
    b->over = len >= b->cap;
    b->len = 0; b->www[0] = 0;
    if (len < 12) return -1;
    int code = atoi((char *)b->buf + 9);
    uint8_t *he = NULL;
    for (size_t i = 0; i + 3 < len; i++) if (!memcmp(b->buf + i, "\r\n\r\n", 4)) { he = b->buf + i; break; }
    if (!he) return -1;
    *he = 0;                                           /* headers become a C string */
    char *w = strcasestr((char *)b->buf, "\nWWW-Authenticate:");
    if (w) {
        w += 18; while (*w == ' ') w++;
        size_t i = 0;
        while (*w && *w != '\r' && *w != '\n' && i + 1 < sizeof b->www) b->www[i++] = *w++;
        b->www[i] = 0;
    }
    size_t hl = (he + 4) - b->buf;
    b->len = len - hl;
    memmove(b->buf, he + 4, b->len);
    return code;
}

/* ---- HTTP digest/basic login (the IDF client cannot do this camera's digest challenge) ---- */
static void md5_hex(const char *s, char out[33])
{
    md5_context_t ctx;
    uint8_t d[16];
    esp_rom_md5_init(&ctx);
    esp_rom_md5_update(&ctx, (const uint8_t *)s, strlen(s));
    esp_rom_md5_final(d, &ctx);
    for (int i = 0; i < 16; i++) sprintf(out + 2 * i, "%02x", d[i]);
}

static bool chal_get(const char *www, const char *key, char *out, size_t n)
{
    char pat[24];
    snprintf(pat, sizeof pat, "%s=", key);
    const char *p = www;
    while ((p = strstr(p, pat)) != NULL) {
        if (p == www || p[-1] == ' ' || p[-1] == ',') break;
        p++;
    }
    if (!p) return false;
    p += strlen(pat);
    bool q = *p == '"';
    if (q) p++;
    size_t i = 0;
    while (*p && ((q && *p != '"') || (!q && *p != ',' && *p != ' ')) && i + 1 < n) out[i++] = *p++;
    out[i] = 0;
    return true;
}

/* build the Authorization header for the challenge in www; returns false if unsupported */
static bool make_auth(const char *www, const char *user, const char *pass, const char *uri, uint32_t nc, char *out, size_t on)
{
    if (!strncasecmp(www, "Basic", 5)) {
        char cred[80], b64[120]; size_t l = 0;
        snprintf(cred, sizeof cred, "%s:%s", user, pass);
        mbedtls_base64_encode((unsigned char *)b64, sizeof b64, &l, (const unsigned char *)cred, strlen(cred));
        b64[l] = 0;
        snprintf(out, on, "Basic %s", b64);
        return true;
    }
    if (strncasecmp(www, "Digest", 6)) return false;
    char realm[64] = "", nonce[96] = "", opaque[64] = "", qop[32] = "", alg[16] = "";
    chal_get(www, "realm", realm, sizeof realm);
    chal_get(www, "nonce", nonce, sizeof nonce);
    chal_get(www, "opaque", opaque, sizeof opaque);
    chal_get(www, "qop", qop, sizeof qop);
    chal_get(www, "algorithm", alg, sizeof alg);
    if (alg[0] && strcasecmp(alg, "MD5")) return false;
    char tmp[260], ha1[33], ha2[33], rsp[33], cn[17];
    snprintf(tmp, sizeof tmp, "%s:%s:%s", user, realm, pass); md5_hex(tmp, ha1);
    snprintf(tmp, sizeof tmp, "GET:%s", uri); md5_hex(tmp, ha2);
    snprintf(cn, sizeof cn, "%08lx", (unsigned long)esp_random());
    bool useqop = strstr(qop, "auth") != NULL;
    if (useqop) snprintf(tmp, sizeof tmp, "%s:%s:%08lx:%s:auth:%s", ha1, nonce, (unsigned long)nc, cn, ha2);
    else        snprintf(tmp, sizeof tmp, "%s:%s:%s", ha1, nonce, ha2);
    md5_hex(tmp, rsp);
    int n = snprintf(out, on, "Digest username=\"%s\", realm=\"%s\", nonce=\"%s\", uri=\"%s\", algorithm=MD5, response=\"%s\"", user, realm, nonce, uri, rsp);
    if (useqop) n += snprintf(out + n, on - n, ", qop=auth, nc=%08lx, cnonce=\"%s\"", (unsigned long)nc, cn);
    if (opaque[0]) snprintf(out + n, on - n, ", opaque=\"%s\"", opaque);
    return true;
}

#define NSLOT 3
typedef struct { uint8_t *buf; size_t cap, len; SemaphoreHandle_t freeS; } slot_t;
static struct {
    volatile bool run, running;
    int slot, x, y, w, h;
    char status[48];
    float fps;
    SemaphoreHandle_t done;
    cam_t cam;
    int path_i;
    slot_t sl[NSLOT];
    QueueHandle_t q;
    volatile int alive;
    volatile int mode;      /* 0 undecided, 1 MJPEG stream, 2 snapshots */
} V;

static void set_status(const char *s) { strlcpy(V.status, s, sizeof V.status); }

/* one authenticated GET (handles the digest/basic challenge itself). returns HTTP status, -1 on socket error */
static int fetch_auth(const cam_t *c, const char *path, body_t *b, uint32_t *nc)
{
    int code = -1;
    for (int attempt = 0; attempt < 2; attempt++) {
        char hdr[600] = "";
        char keep[300];
        strlcpy(keep, b->www, sizeof keep);
        if (b->www[0] && !make_auth(b->www, c->user, c->pass, path, ++(*nc), hdr, sizeof hdr)) hdr[0] = 0;
        code = http_get(c->ip, path, hdr, b);
        if (code < 0) return -1;
        if (!b->www[0]) strlcpy(b->www, keep, sizeof b->www);
        if (code == 401 && attempt == 0) { *nc = 0; continue; }
        break;
    }
    return code;
}

static bool is_jpeg(const body_t *b) { return !b->over && b->len > 4 && b->buf[0] == 0xFF && b->buf[1] == 0xD8; }

static void fetch_task(void *arg)
{
    int si = (int)(intptr_t)arg;
    slot_t *sl = &V.sl[si];
    body_t b = { .buf = sl->buf, .cap = sl->cap };
    uint32_t nc = 0;
    b.www[0] = 0;
    while (V.run) {
        if (xSemaphoreTake(sl->freeS, pdMS_TO_TICKS(200)) != pdTRUE) continue;
        int code = fetch_auth(&V.cam, PATHS[V.path_i], &b, &nc);
        if (code == 200 && is_jpeg(&b)) {
            sl->len = b.len;
            xQueueSend(V.q, &si, 0);
        } else {
            xSemaphoreGive(sl->freeS);
            set_status(code < 0 ? "NO RESPONSE" : "BAD RESPONSE");
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
    V.alive--;
    vTaskDelete(NULL);
}

static uint16_t *g_xmap; static int g_xmap_n, g_xmap_src;
static void blit_frame(const uint16_t *out, int sw, int sh, int aw)
{
    uint16_t *fb = board_fb();
        int dw, dh, ox, oy;
        if (sw / 2 <= V.w && sh / 2 <= V.h && sw >= 1280) {
            /* exact 2:1 decimation: sequential, no lookup table (1080p -> 960x540) */
            dw = sw / 2; dh = sh / 2;
            ox = V.x + (V.w - dw) / 2; oy = V.y + (V.h - dh) / 2;
            for (int j = 0; j < dh; j++) {
                const uint32_t *s32 = (const uint32_t *)(out + (size_t)(2 * j) * aw);
                uint16_t *drow = fb + (size_t)(oy + j) * LCD_W + ox;
                int i = 0;
                for (; i + 1 < dw; i += 2) {
                    uint32_t a = s32[i], b = s32[i + 1];
                    *(uint32_t *)(drow + i) = (a & 0xFFFF) | (b << 16);
                }
                for (; i < dw; i++) drow[i] = out[(size_t)(2 * j) * aw + 2 * i];
            }
        } else {
            /* the substream is stored squeezed (704x576 / 640x480 for a 16:9 picture): show it at 16:9 */
            int ar_n = sw < 1280 ? 16 : sw, ar_d = sw < 1280 ? 9 : sh;
            dw = V.w; dh = V.w * ar_d / ar_n;
            if (dh > V.h) { dh = V.h; dw = V.h * ar_n / ar_d; }
            ox = V.x + (V.w - dw) / 2; oy = V.y + (V.h - dh) / 2;
            if (g_xmap_n != dw || g_xmap_src != sw) {
                free(g_xmap);
                g_xmap = malloc(dw * sizeof *g_xmap);
                if (!g_xmap) return;
                for (int i = 0; i < dw; i++) g_xmap[i] = (uint32_t)i * sw / dw;
                g_xmap_n = dw; g_xmap_src = sw;
            }
            for (int j = 0; j < dh; j++) {
                const uint16_t *srow = out + (size_t)((uint32_t)j * sh / dh) * aw;
                uint16_t *drow = fb + (size_t)(oy + j) * LCD_W + ox;
                for (int i = 0; i < dw; i++) drow[i] = srow[g_xmap[i]];
            }
        }
    det_overlay(fb, LCD_W, ox, oy, dw, dh);
    board_lcd_flush(oy, oy + dh);
}

typedef struct { int k, sw, sh, aw; } frm_t;
static uint16_t *s_out[2];
static SemaphoreHandle_t s_outfree[2];
static QueueHandle_t s_sq;
static volatile int s_scale_alive;
static int64_t s_t_prev;
static int s_flip;

static void scale_task(void *arg)
{
    while (V.run || uxQueueMessagesWaiting(s_sq)) {
        frm_t f;
        if (xQueueReceive(s_sq, &f, pdMS_TO_TICKS(200)) != pdTRUE) continue;
        int64_t t1 = esp_timer_get_time();
        if (V.run) blit_frame(s_out[f.k], f.sw, f.sh, f.aw);
        xSemaphoreGive(s_outfree[f.k]);
        int64_t t = esp_timer_get_time();
        float inst = 1e6f / (float)(t - s_t_prev);
        V.fps = V.fps == 0 ? inst : V.fps * 0.85f + inst * 0.15f;
        s_t_prev = t;
        static int cnt;
        if ((++cnt % 30) == 0) ESP_LOGI(TAG, "scale %d ms, %.1f fps", (int)((t - t1) / 1000), V.fps);
        char m[48];
        snprintf(m, sizeof m, "LIVE %dx%d", f.sw, f.sh);
        set_status(m);
    }
    s_scale_alive = 0;
    vTaskDelete(NULL);
}


/* ---- MJPEG stream (multipart/x-mixed-replace) ---- */
static const char STREAM_PATH[] = "/ISAPI/Streaming/channels/102/httpPreview";

/* returns socket fd with the response header consumed (leftover body bytes in acc[0..*have)), or -code / -1 */
static int open_stream(const cam_t *c, uint8_t *acc, size_t accn, size_t *have)
{
    char www[300] = "";
    uint32_t nc = 0;
    for (int attempt = 0; attempt < 2; attempt++) {
        int s = socket(AF_INET, SOCK_STREAM, 0);
        if (s < 0) return -1;
        struct timeval tv = { .tv_sec = 4, .tv_usec = 0 };
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        struct sockaddr_in d = { .sin_family = AF_INET, .sin_port = htons(80) };
        inet_pton(AF_INET, c->ip, &d.sin_addr);
        if (connect(s, (struct sockaddr *)&d, sizeof d) != 0) { close(s); return -1; }
        char hdr[600] = "", req[1000];
        if (www[0] && !make_auth(www, c->user, c->pass, STREAM_PATH, ++nc, hdr, sizeof hdr)) hdr[0] = 0;
        int n = snprintf(req, sizeof req, "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: zigsocket\r\n%s%s%s\r\n", STREAM_PATH, c->ip,
                         hdr[0] ? "Authorization: " : "", hdr, hdr[0] ? "\r\n" : "");
        if (send(s, req, n, 0) != n) { close(s); return -1; }
        size_t len = 0; uint8_t *he = NULL;
        while (len < accn - 1) {
            int r = recv(s, acc + len, accn - 1 - len, 0);
            if (r <= 0) break;
            len += r;
            acc[len] = 0;
            for (size_t i = 0; i + 3 < len; i++) if (!memcmp(acc + i, "\r\n\r\n", 4)) { he = acc + i; break; }
            if (he) break;
        }
        if (!he || len < 12) { close(s); return -1; }
        int code = atoi((char *)acc + 9);
        if (code == 401 && attempt == 0) {
            char *w = strcasestr((char *)acc, "\nWWW-Authenticate:");
            if (w) {
                w += 18; while (*w == ' ') w++;
                size_t i = 0;
                while (*w && *w != '\r' && *w != '\n' && i + 1 < sizeof www) www[i++] = *w++;
                www[i] = 0;
            }
            close(s);
            if (www[0]) continue;
            return -401;
        }
        if (code != 200) { close(s); return -code; }
        size_t hl = (he + 4) - acc;
        *have = len - hl;
        memmove(acc, he + 4, *have);
        return s;
    }
    return -401;
}

static void stream_task(void *arg)
{
    const size_t ACC = 512 * 1024;
    uint8_t *acc = heap_caps_malloc(ACC, MALLOC_CAP_SPIRAM);
    int fails = 0;
    while (V.run && acc) {
        size_t have = 0;
        int fd = open_stream(&V.cam, acc, ACC, &have);
        if (fd < 0) {
            ESP_LOGW(TAG, "stream open failed: %d", fd);
            if (V.mode == 0 && ++fails >= 3) { V.mode = 2; break; }       /* not an MJPEG camera: use snapshots */
            set_status(fd == -401 ? "LOGIN FAILED (401)" : "CAMERA BUSY/NOT REACHABLE");
            vTaskDelay(pdMS_TO_TICKS(700));
            continue;
        }
        V.mode = 1;
        while (V.run) {
            /* parse as many complete frames as we have */
            bool progress = true;
            while (progress) {
                progress = false;
                acc[have] = 0;
                char *cl = strcasestr((char *)acc, "Content-Length:");
                if (!cl) { if (have > 4096) have = 0; break; }
                long n = strtol(cl + 15, NULL, 10);
                char *ds = strstr(cl, "\r\n\r\n");
                if (!ds) break;
                size_t p = (uint8_t *)ds + 4 - acc;
                if (n <= 0 || (size_t)n > ACC - p - 16) { have = 0; break; }
                if (have < p + (size_t)n) break;
                if (acc[p] == 0xFF && acc[p + 1] == 0xD8) {
                    for (int k = 0; k < NSLOT; k++) {
                        if (xSemaphoreTake(V.sl[k].freeS, 0) == pdTRUE) {
                            memcpy(V.sl[k].buf, acc + p, n);
                            V.sl[k].len = n;
                            xQueueSend(V.q, &k, 0);
                            break;
                        }                                         /* all busy: drop this frame */
                    }
                }
                memmove(acc, acc + p + n, have - p - n);
                have -= p + n;
                progress = true;
            }
            int r = recv(fd, acc + have, ACC - 1 - have, 0);
            if (r <= 0) break;
            have += r;
        }
        close(fd);
        if (V.run) { set_status("RECONNECTING..."); vTaskDelay(pdMS_TO_TICKS(500)); }
    }
    free(acc);
    V.alive--;
    vTaskDelete(NULL);
}

static void view_task(void *arg)
{
    xSemaphoreTake(s_mx, portMAX_DELAY); V.cam = s_cam[V.slot]; xSemaphoreGive(s_mx);
    const cam_t *c = &V.cam;

    jpeg_decoder_handle_t eng = NULL;
    jpeg_decode_engine_cfg_t ec = { .timeout_ms = 5000 };
    uint16_t *out = NULL; size_t out_cap = 0; int out_w = 0, out_h = 0;
    bool locked = false;
    V.alive = 0;
    V.q = xQueueCreate(NSLOT, sizeof(int));
    s_sq = xQueueCreate(1, sizeof(frm_t));
    for (int q = 0; q < 2; q++) { s_outfree[q] = xSemaphoreCreateBinary(); xSemaphoreGive(s_outfree[q]); s_out[q] = NULL; }
    s_flip = 0; s_t_prev = esp_timer_get_time(); g_xmap = NULL; g_xmap_n = g_xmap_src = 0;

    jpeg_decode_memory_alloc_cfg_t imc = { .buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER };
    for (int i = 0; i < NSLOT; i++) {
        V.sl[i].buf = jpeg_alloc_decoder_mem(1536 * 1024, &imc, &V.sl[i].cap);
        V.sl[i].freeS = xSemaphoreCreateBinary();
        xSemaphoreGive(V.sl[i].freeS);
        if (!V.sl[i].buf) { set_status("NO MEMORY"); goto end; }
    }
    for (int i = 0; i < 60 && det_busy(); i++) vTaskDelay(pdMS_TO_TICKS(50));   /* a thumbnail decode is finishing */
    if (jpeg_new_decoder_engine(&ec, &eng) != ESP_OK) { set_status("NO JPEG ENGINE"); goto end; }
    set_status("CONNECTING...");

    /* MJPEG stream first (camera substream set to MJPEG); snapshots as fallback */
    V.mode = 0;
    V.alive++;
    xTaskCreate(stream_task, "camstream", 6144, NULL, 4, NULL);
    while (V.run && V.mode == 0) vTaskDelay(pdMS_TO_TICKS(50));
    if (V.mode == 2) {
        V.alive--;                                       /* stream task has exited */
        set_status("NO MJPEG - USING SNAPSHOTS");
        {
            body_t pb = { .buf = V.sl[0].buf, .cap = V.sl[0].cap };
            uint32_t nc = 0; pb.www[0] = 0;
            V.path_i = 0;
            while (V.run && !locked) {
                int code = fetch_auth(c, PATHS[V.path_i], &pb, &nc);
                ESP_LOGI(TAG, "probe %s%s -> %d len=%d", c->ip, PATHS[V.path_i], code, (int)pb.len);
                if (code == 200 && is_jpeg(&pb)) { locked = true; break; }
                char msg[48];
                if (code == 401) snprintf(msg, sizeof msg, "LOGIN FAILED (401)");
                else if (code < 0) snprintf(msg, sizeof msg, "CAMERA NOT REACHABLE");
                else snprintf(msg, sizeof msg, "NO SNAPSHOT AT %s (%d)", PATHS[V.path_i], code);
                set_status(msg);
                V.path_i = (V.path_i + 1) % NPATHS;
                pb.www[0] = 0; nc = 0;
                vTaskDelay(pdMS_TO_TICKS(V.path_i == 0 ? 1500 : 150));
            }
        }
        if (!locked) goto end;
        for (int i = 0; i < NSLOT; i++) {
            V.alive++;
            xTaskCreate(fetch_task, "camfetch", 6144, (void *)(intptr_t)i, 4, NULL);
        }
    }
    s_scale_alive = 1;
    xTaskCreate(scale_task, "camscale", 4096, NULL, 4, NULL);
    while (V.run) {
        int si;
        if (xQueueReceive(V.q, &si, pdMS_TO_TICKS(300)) != pdTRUE) continue;
        slot_t *sl = &V.sl[si];
        jpeg_decode_picture_info_t info;
        if (jpeg_decoder_get_info(sl->buf, sl->len, &info) != ESP_OK) { set_status("JPEG HEADER ERROR"); xSemaphoreGive(sl->freeS); continue; }
        int sw = info.width, sh = info.height;
        int aw = (sw + 15) & ~15, ah = (sh + 15) & ~15;
        if (!s_out[0] || out_w != aw || out_h != ah) {
            for (int q = 0; q < 2; q++) {
                xSemaphoreTake(s_outfree[q], portMAX_DELAY);
                if (s_out[q]) free(s_out[q]);
                jpeg_decode_memory_alloc_cfg_t omc = { .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER };
                s_out[q] = jpeg_alloc_decoder_mem((size_t)aw * ah * 2, &omc, &out_cap);
                xSemaphoreGive(s_outfree[q]);
                if (!s_out[q]) { set_status("NO MEMORY FOR FRAME"); xSemaphoreGive(sl->freeS); goto end; }
            }
            out_w = aw; out_h = ah;
        }
        int ok = s_flip; s_flip ^= 1;
        xSemaphoreTake(s_outfree[ok], portMAX_DELAY);      /* wait until the scaler is done with this buffer */
        out = s_out[ok];
        jpeg_decode_cfg_t dc = { .output_format = JPEG_DECODE_OUT_FORMAT_RGB565, .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,
                                 .conv_std = JPEG_YUV_RGB_CONV_STD_BT601 };
        uint32_t osz = 0;
        esp_err_t de = jpeg_decoder_process(eng, &dc, sl->buf, sl->len, (uint8_t *)out, out_cap, &osz);
        xSemaphoreGive(sl->freeS);                       /* input no longer needed: let the fetcher reuse it */
        if (de != ESP_OK) { set_status("JPEG DECODE ERROR (progressive?)"); xSemaphoreGive(s_outfree[ok]); continue; }

        frm_t f = { ok, sw, sh, aw };
        xQueueSend(s_sq, &f, portMAX_DELAY);
    }
end:
    V.run = false;
    while (V.alive > 0) vTaskDelay(pdMS_TO_TICKS(50));   /* fetchers use the buffers */
    while (s_scale_alive) vTaskDelay(pdMS_TO_TICKS(20));
    if (eng) jpeg_del_decoder_engine(eng);
    free(g_xmap); g_xmap = NULL;
    for (int q = 0; q < 2; q++) { if (s_out[q]) free(s_out[q]); s_out[q] = NULL; if (s_outfree[q]) vSemaphoreDelete(s_outfree[q]); }
    if (s_sq) { vQueueDelete(s_sq); s_sq = NULL; }
    for (int i = 0; i < NSLOT; i++) { if (V.sl[i].buf) free(V.sl[i].buf); V.sl[i].buf = NULL; if (V.sl[i].freeS) vSemaphoreDelete(V.sl[i].freeS); V.sl[i].freeS = NULL; }
    if (V.q) { vQueueDelete(V.q); V.q = NULL; }
    V.running = false;
    if (!s_scanning) nw_cam_busy(false);
    xSemaphoreGive(V.done);
    vTaskDelete(NULL);
}

static bool V_run_flag(void) { return V.running; }

void cam_view_start(int slot, int x, int y, int w, int h)
{
    if (V.running) return;
    nw_cam_busy(true);
    if (!V.done) V.done = xSemaphoreCreateBinary();
    V.slot = slot; V.x = x; V.y = y; V.w = w; V.h = h; V.fps = 0;
    V.run = true; V.running = true;
    set_status("STARTING...");
    xTaskCreate(view_task, "camview", 12288, NULL, 4, NULL);
}

void cam_view_stop(void)
{
    if (!V.running) return;
    V.run = false;
    xSemaphoreTake(V.done, pdMS_TO_TICKS(15000));
}

void cam_view_status(char *buf, int n, float *fps)
{
    strlcpy(buf, V.status, n);
    *fps = V.fps;
}

bool cam_view_active(void) { return V.running; }

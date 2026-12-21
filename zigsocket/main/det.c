/* Camera AI detection client.
 *
 * The camera pushes detections over a WebSocket (port 7681, /ISAPI/Event/notification/subscribeEventCap).
 * Login is the Hikvision session login: salted SHA-256 chain -> sessionID -> sent as cookie + URL parameter.
 * Events arrive as JSON text frames; the thumbnail images (binary frames) are skipped. */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "mbedtls/base64.h"
#include "psa/crypto.h"
#include "lwip/sockets.h"
#include "driver/jpeg_decode.h"
#include "logo_table.h"
#include "nw.h"
#include "det.h"

static const char *TAG = "det";
#define RXMAX (24 * 1024)
#define RING 8

static struct {
    SemaphoreHandle_t mx;
    det_t ring[RING];
    int n;
    char status[40];
    volatile bool want, running;
    int slot;
    cam_t cam;
} D;

/* pictures we still expect (pId from the event text) and the finished thumbnails */
typedef struct { char pid[40]; int id, kind; } wait_t;
static wait_t WAIT[16];
static int wait_next;
typedef struct { int id, kind, w, h; uint16_t *px; } th_t;
static th_t TH[16];
static int th_next;
static volatile bool s_decoding;
bool det_busy(void) { return s_decoding; }

static void want_pic(const char *pid, int id, int kind)
{
    if (!pid[0]) return;
    WAIT[wait_next] = (wait_t){ .id = id, .kind = kind };
    strlcpy(WAIT[wait_next].pid, pid, sizeof WAIT[0].pid);
    wait_next = (wait_next + 1) % 16;
}

const uint16_t *det_thumb(int id, int kind, int *w, int *h)
{
    for (int i = 0; i < 16; i++)
        if (TH[i].px && TH[i].id == id && TH[i].kind == kind) { *w = TH[i].w; *h = TH[i].h; return TH[i].px; }
    return NULL;
}

static void set_status(const char *s)
{
    xSemaphoreTake(D.mx, portMAX_DELAY);
    strlcpy(D.status, s, sizeof D.status);
    xSemaphoreGive(D.mx);
}

/* ------------------------------------------------------------------ tiny HTTP / crypto helpers */
static int tcp_conn(const char *ip, int port, int rcv_ms)
{
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return -1;
    struct timeval tv = { .tv_sec = rcv_ms / 1000, .tv_usec = (rcv_ms % 1000) * 1000 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    struct sockaddr_in d = { .sin_family = AF_INET, .sin_port = htons(port) };
    inet_pton(AF_INET, ip, &d.sin_addr);
    if (connect(s, (struct sockaddr *)&d, sizeof d) != 0) { close(s); return -1; }
    return s;
}

/* HTTP/1.0 request; the body of the reply is left in resp (NUL terminated). Returns the status code or -1. */
static int http_req(const char *ip, const char *method, const char *path, const char *cookie, const char *body, char *resp, size_t cap)
{
    int s = tcp_conn(ip, 80, 4000);
    if (s < 0) return -1;
    char req[600];
    int n = snprintf(req, sizeof req, "%s %s HTTP/1.0\r\nHost: %s\r\n", method, path, ip);
    if (cookie) n += snprintf(req + n, sizeof req - n, "Cookie: WebSession=%s\r\n", cookie);
    if (body) n += snprintf(req + n, sizeof req - n, "Content-Type: application/xml\r\nContent-Length: %d\r\n", (int)strlen(body));
    n += snprintf(req + n, sizeof req - n, "\r\n");
    if (send(s, req, n, 0) != n || (body && send(s, body, strlen(body), 0) != (int)strlen(body))) { close(s); return -1; }
    size_t len = 0;
    while (len < cap - 1) {
        int r = recv(s, resp + len, cap - 1 - len, 0);
        if (r <= 0) break;
        len += r;
    }
    close(s);
    resp[len] = 0;
    if (len < 12) return -1;
    int code = atoi(resp + 9);
    char *b = strstr(resp, "\r\n\r\n");
    if (b) { b += 4; memmove(resp, b, strlen(b) + 1); } else resp[0] = 0;
    return code;
}

static bool xml_tag(const char *s, const char *tag, char *out, size_t n)
{
    char open[40];
    snprintf(open, sizeof open, "<%s>", tag);
    const char *p = strstr(s, open);
    if (!p) return false;
    p += strlen(open);
    const char *e = strchr(p, '<');
    if (!e) return false;
    size_t l = e - p;
    if (l >= n) l = n - 1;
    memcpy(out, p, l);
    out[l] = 0;
    return true;
}

static void sha_hex(const char *in, size_t n, char out[65])
{
    uint8_t h[32];
    size_t ol = 0;
    psa_hash_compute(PSA_ALG_SHA_256, (const uint8_t *)in, n, h, sizeof h, &ol);
    for (int i = 0; i < 32; i++) sprintf(out + 2 * i, "%02x", h[i]);
}

static bool session_login(char *sid, size_t sn)
{
    char r[1536], path[96];
    snprintf(path, sizeof path, "/ISAPI/Security/sessionLogin/capabilities?username=%s", D.cam.user);
    int code = http_req(D.cam.ip, "GET", path, NULL, NULL, r, sizeof r);
    if (code < 0) { set_status("CAMERA NOT REACHABLE"); return false; }
    char csid[80], ch[48], salt[80], it[8];
    if (code != 200 || !xml_tag(r, "sessionID", csid, sizeof csid) || !xml_tag(r, "challenge", ch, sizeof ch) ||
        !xml_tag(r, "iterations", it, sizeof it) || !xml_tag(r, "salt", salt, sizeof salt)) {
        set_status("NO SESSION LOGIN ON CAMERA");
        return false;
    }
    char buf[300], p[65], t[65];
    snprintf(buf, sizeof buf, "%s%s%s", D.cam.user, salt, D.cam.pass);
    sha_hex(buf, strlen(buf), p);
    snprintf(buf, sizeof buf, "%s%s", p, ch);
    sha_hex(buf, strlen(buf), p);
    for (int i = 2; i < atoi(it); i++) { sha_hex(p, 64, t); memcpy(p, t, 65); }
    char body[500];
    snprintf(body, sizeof body,
             "<SessionLogin><userName>%s</userName><password>%s</password><sessionID>%s</sessionID>"
             "<isSessionIDValidLongTerm>false</isSessionIDValidLongTerm><sessionIDVersion>2</sessionIDVersion></SessionLogin>",
             D.cam.user, p, csid);
    snprintf(path, sizeof path, "/ISAPI/Security/sessionLogin?timeStamp=%lld", (long long)(esp_timer_get_time() / 1000));
    code = http_req(D.cam.ip, "POST", path, NULL, body, r, sizeof r);
    char st[8];
    if (code != 200 || !xml_tag(r, "statusValue", st, sizeof st) || strcmp(st, "200") || !xml_tag(r, "sessionID", sid, sn)) {
        set_status("LOGIN FAILED");
        return false;
    }
    return true;
}

/* ------------------------------------------------------------------ WebSocket client */
static int rd_exact(int fd, uint8_t *b, size_t n, bool allow_idle)
{
    size_t got = 0;
    int idle = 0;
    while (got < n) {
        int r = recv(fd, b + got, n - got, 0);
        if (r > 0) { got += r; idle = 0; continue; }
        if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (got == 0 && allow_idle) return 0;
            if (!D.want || ++idle > 8) return -1;
            continue;
        }
        return -1;
    }
    return 1;
}

static bool discard(int fd, uint32_t n)
{
    uint8_t t[512];
    while (n) {
        uint32_t c = n > sizeof t ? sizeof t : n;
        if (rd_exact(fd, t, c, false) != 1) return false;
        n -= c;
    }
    return true;
}

static void ws_send(int fd, int op, const uint8_t *d, size_t n)
{
    uint8_t f[600];
    if (n > 480) return;
    uint32_t m = esp_random();
    uint8_t mk[4] = { m, m >> 8, m >> 16, m >> 24 };
    size_t o = 0;
    f[o++] = 0x80 | op;
    if (n < 126) f[o++] = 0x80 | n; else { f[o++] = 0x80 | 126; f[o++] = n >> 8; f[o++] = n & 255; }
    memcpy(f + o, mk, 4); o += 4;
    for (size_t i = 0; i < n; i++) f[o + i] = d[i] ^ mk[i & 3];
    send(fd, f, o + n, 0);
}

/* ------------------------------------------------------------------ JSON picking (no parser needed: the format is flat) */
static const char *skipws(const char *p) { while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++; return p; }

static void copyval(const char *v, char *out, size_t n)
{
    size_t i = 0;
    if (*v == '"') { v++; while (*v && *v != '"' && i + 1 < n) out[i++] = *v++; }
    else while (*v && *v != ',' && *v != '}' && *v != ' ' && *v != '\t' && *v != '\n' && *v != '\r' && i + 1 < n) out[i++] = *v++;
    out[i] = 0;
}

static bool jget(const char *s, const char *e, const char *key, char *out, size_t n)
{
    char pat[40];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char *p = s;
    while ((p = strstr(p, pat)) && p < e) {
        p += strlen(pat);
        p = skipws(p);
        if (*p != ':') continue;
        copyval(skipws(p + 1), out, n);
        return true;
    }
    return false;
}

static bool prop(const char *s, const char *e, const char *key, char *out, size_t n)
{
    const char *p = s;
    size_t kl = strlen(key);
    while ((p = strstr(p, "\"description\"")) && p < e) {
        p += 13;
        p = skipws(p);
        if (*p != ':') continue;
        p = skipws(p + 1);
        if (*p != '"') continue;
        p++;
        if (!strncmp(p, key, kl) && p[kl] == '"') {
            const char *v = strstr(p, "\"value\"");
            if (!v || v >= e) return false;
            v = skipws(v + 7);
            if (*v != ':') return false;
            copyval(skipws(v + 1), out, n);
            return true;
        }
    }
    return false;
}

static bool rect(const char *s, const char *e, float *x, float *y, float *w, float *h)
{
    const char *r = strstr(s, "\"Rect\"");
    if (!r || r >= e) return false;
    char v[16];
    const char *re = r + 260 < e ? r + 260 : e;
    if (!jget(r, re, "x", v, sizeof v)) return false; *x = atof(v);
    if (!jget(r, re, "y", v, sizeof v)) return false; *y = atof(v);
    if (!jget(r, re, "width", v, sizeof v)) return false; *w = atof(v);
    if (!jget(r, re, "height", v, sizeof v)) return false; *h = atof(v);
    return true;
}

static const char *const SECS[] = { "\"Human\"", "\"Face\"", "\"Vehicle\"", "\"NonMotor\"", "\"NonMotorVehicle\"", "\"uid\"" };

/* end of the section that starts at 'start' = nearest following section marker (or end of target block) */
static const char *sec_end(const char *start, const char *blk_end)
{
    const char *e = blk_end;
    for (unsigned i = 0; i < sizeof SECS / sizeof *SECS; i++) {
        const char *p = strstr(start + 1, SECS[i]);
        if (p && p < e) e = p;
    }
    return e;
}

static void one_target(const char *s, const char *e, const char *dt)
{
    det_t t;
    memset(&t, 0, sizeof t);
    char v[16];
    if (jget(s, e, "targetID", v, sizeof v)) t.id = atoi(v);
    else t.id = (int)(esp_timer_get_time() / 1000) & 0x7fffffff;
    t.t_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (dt && strlen(dt) >= 19) { memcpy(t.clock, dt + 11, 8); t.clock[8] = 0; }

    const char *h = strstr(s, "\"Human\"");
    if (h && h < e) {
        const char *he = sec_end(h, e);
        t.has_human = rect(h, he, &t.hx, &t.hy, &t.hw, &t.hh);
        prop(h, he, "gender", t.h_gender, sizeof t.h_gender);
        prop(h, he, "jacketColor", t.h_jacket, sizeof t.h_jacket);
        prop(h, he, "trousersColor", t.h_trousers, sizeof t.h_trousers);
        prop(h, he, "jacketType", t.h_jtype, sizeof t.h_jtype);
        prop(h, he, "trousersType", t.h_ttype, sizeof t.h_ttype);
        prop(h, he, "bag", t.h_bag, sizeof t.h_bag);
        prop(h, he, "things", t.h_things, sizeof t.h_things);
        prop(h, he, "hat", t.h_hat, sizeof t.h_hat);
        prop(h, he, "glass", t.h_glass, sizeof t.h_glass);
        prop(h, he, "mask", t.h_mask, sizeof t.h_mask);
        prop(h, he, "hairStyle", t.h_hair, sizeof t.h_hair);
        prop(h, he, "direction", t.h_dir, sizeof t.h_dir);
        prop(h, he, "score", t.h_score, sizeof t.h_score);
        char pid[40] = "";
        jget(h, he, "pId1", pid, sizeof pid);
    }
    const char *f = strstr(s, "\"Face\"");
    if (f && f < e) {
        const char *fe = sec_end(f, e);
        t.has_face = rect(f, fe, &t.fx, &t.fy, &t.fw, &t.fh);
        prop(f, fe, "age", t.f_age, sizeof t.f_age);
        prop(f, fe, "ageGroup", t.f_agegrp, sizeof t.f_agegrp);
        prop(f, fe, "gender", t.f_gender, sizeof t.f_gender);
        prop(f, fe, "glass", t.f_glass, sizeof t.f_glass);
        prop(f, fe, "mask", t.f_mask, sizeof t.f_mask);
        prop(f, fe, "hat", t.f_hat, sizeof t.f_hat);
        prop(f, fe, "beard", t.f_beard, sizeof t.f_beard);
        prop(f, fe, "race", t.f_race, sizeof t.f_race);
        prop(f, fe, "faceExpression", t.f_expr, sizeof t.f_expr);
        char pid[40] = "";
        jget(f, fe, "pId1", pid, sizeof pid);
        want_pic(pid, t.id, 0);
    }
    const char *o = strstr(s, "\"Vehicle\"");
    const char *kind = "CAR";
    if (!o || o >= e) { o = strstr(s, "\"NonMotor\""); kind = "BIKE"; }
    if (!o || o >= e) { o = strstr(s, "\"NonMotorVehicle\""); kind = "BIKE"; }
    if (o && o < e) {
        const char *oe = sec_end(o, e);
        rect(o, oe, &t.ox, &t.oy, &t.ow, &t.oh);
        t.has_other = true;                                   /* the picture/plate matter even without a box */
        strlcpy(t.o_kind, kind, sizeof t.o_kind);
        char pid[40] = "";
        jget(o, oe, "pId1", pid, sizeof pid);
        want_pic(pid, t.id, 2);
        const char *p = o;
        while ((p = strstr(p, "\"description\"")) && p < oe) {
            char k[24] = "", val[24] = "";
            const char *q = skipws(p + 13);
            if (*q == ':') copyval(skipws(q + 1), k, sizeof k);
            const char *vp = strstr(p, "\"value\"");
            if (vp && vp < oe) { vp = skipws(vp + 7); if (*vp == ':') copyval(skipws(vp + 1), val, sizeof val); }
            ESP_LOGI(TAG, "  %s prop %s = %s", kind, k, val);
            if (!strcmp(k, "plateNo")) strlcpy(t.v_plate, val, sizeof t.v_plate);
            else if (strstr(k, "Logo") && !strstr(k, "ub")) {
                int code = atoi(val);
                for (unsigned i = 0; i < sizeof LOGO / sizeof *LOGO; i++) if (LOGO[i].c == code) { strlcpy(t.v_brand, LOGO[i].n, sizeof t.v_brand); break; }
                if (!t.v_brand[0] && code) snprintf(t.v_brand, sizeof t.v_brand, "BRAND %d", code);
            } else if ((strstr(k, "olor")) && !strstr(k, "acket") && !strstr(k, "rousers")) strlcpy(t.v_color, val, sizeof t.v_color);
            else if (strstr(k, "ype") && !strstr(k, "acket") && !strstr(k, "rousers") && !strstr(k, "late")) strlcpy(t.v_type, val, sizeof t.v_type);
            p += 13;
        }
    }
    if (!t.has_human && !t.has_face && !t.has_other) return;

    xSemaphoreTake(D.mx, portMAX_DELAY);
    int idx = -1;
    for (int i = 0; i < D.n; i++) if (D.ring[i].id == t.id) { idx = i; break; }
    if (idx < 0) {
        if (D.n < RING) D.n++;
        memmove(&D.ring[1], &D.ring[0], (D.n - 1) * sizeof D.ring[0]);
        idx = 0;
    } else if (idx > 0) {
        det_t keep = D.ring[idx];       /* refreshed target moves to the front */
        memmove(&D.ring[1], &D.ring[0], idx * sizeof D.ring[0]);
        (void)keep;
        idx = 0;
    }
    D.ring[idx] = t;
    xSemaphoreGive(D.mx);
    ESP_LOGI(TAG, "target %d human=%d face=%d other=%d %s %s", t.id, t.has_human, t.has_face, t.has_other, t.h_gender, t.f_age);
}

static void handle_event(const char *s)
{
    const char *end = s + strlen(s);
    char dt[40] = "";
    jget(s, end, "dateTime", dt, sizeof dt);
    const char *cr = strstr(s, "\"CaptureResult\"");
    if (!cr) { ESP_LOGW(TAG, "mixedTarget event without CaptureResult: %.300s", s); return; }
    if (strstr(s, "\"Vehicle\"") || strstr(s, "\"NonMotor")) ESP_LOGI(TAG, "vehicle event: %.2400s", s);
    const char *p = strstr(cr, "\"targetID\"");
    if (!p) { one_target(cr, end, dt); return; }
    while (p) {
        const char *nx = strstr(p + 10, "\"targetID\"");
        one_target(p, nx ? nx : end, dt);
        p = nx;
    }
}

/* ------------------------------------------------------------------ picture assembly + decode */
#define ASM_MAX (400 * 1024)
static uint8_t *s_asm;
static size_t s_asm_cap, s_asm_len, s_asm_total;
static char s_asm_pid[40];

static void put_thumb(int id, int kind, uint16_t *px, int w, int h)
{
    xSemaphoreTake(D.mx, portMAX_DELAY);
    int slot = -1;
    for (int i = 0; i < 16; i++) if (TH[i].px && TH[i].id == id && TH[i].kind == kind) slot = i;
    if (slot < 0) { slot = th_next; th_next = (th_next + 1) % 16; }
    uint16_t *old = TH[slot].px;
    TH[slot] = (th_t){ id, kind, w, h, px };

    xSemaphoreGive(D.mx);
    if (old) { vTaskDelay(pdMS_TO_TICKS(400)); free(old); }
}

static void decode_thumb(int id, int kind, const uint8_t *jpg, size_t n)
{
    if (cam_view_active()) return;                       /* the live view owns the JPEG engine */
    jpeg_decode_picture_info_t info;
    if (jpeg_decoder_get_info(jpg, n, &info) != ESP_OK) return;
    int sw = info.width, sh = info.height;
    int aw = (sw + 15) & ~15, ah = (sh + 15) & ~15;
    if ((size_t)aw * ah > 1500000) return;
    s_decoding = true;
    jpeg_decoder_handle_t eng = NULL;
    jpeg_decode_engine_cfg_t ec = { .timeout_ms = 3000 };
    size_t cap = 0;
    jpeg_decode_memory_alloc_cfg_t omc = { .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER };
    uint16_t *out = jpeg_alloc_decoder_mem((size_t)aw * ah * 2, &omc, &cap);
    if (out && jpeg_new_decoder_engine(&ec, &eng) == ESP_OK) {
        jpeg_decode_cfg_t dc = { .output_format = JPEG_DECODE_OUT_FORMAT_RGB565, .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,
                                 .conv_std = JPEG_YUV_RGB_CONV_STD_BT601 };
        uint32_t osz = 0;
        if (jpeg_decoder_process(eng, &dc, jpg, n, (uint8_t *)out, cap, &osz) == ESP_OK) {
            int mw = 221, mh = 140;
            int tw = sw, th = sh;
            if (tw * mh > th * mw) { th = th * mw / tw; tw = mw; } else { tw = tw * mh / th; th = mh; }
            if (tw < 1) tw = 1;
            if (th < 1) th = 1;
            uint16_t *px = heap_caps_malloc((size_t)tw * th * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (px) {
                for (int y = 0; y < th; y++) {
                    const uint16_t *srow = out + (size_t)((uint32_t)y * sh / th) * aw;
                    for (int x = 0; x < tw; x++) px[(size_t)y * tw + x] = srow[(uint32_t)x * sw / tw];
                }
                put_thumb(id, kind, px, tw, th);
            }
        } else ESP_LOGW(TAG, "thumb decode failed %dx%d", sw, sh);
    }
    if (eng) jpeg_del_decoder_engine(eng);
    if (out) free(out);
    s_decoding = false;
}

/* one binary frame: 52-byte header (HEAD, lengths, 32-byte picture id, fin flag, data type), then a chunk of the JPEG */
static bool binary_frame(int fd, uint32_t ln)
{
    uint8_t hd[52];
    if (ln < sizeof hd || !s_asm) return discard(fd, ln);
    if (rd_exact(fd, hd, sizeof hd, false) != 1) return false;
    uint32_t hl = hd[4] | (hd[5] << 8) | (hd[6] << 16) | ((uint32_t)hd[7] << 24);
    uint32_t total = hd[8] | (hd[9] << 8) | (hd[10] << 16) | ((uint32_t)hd[11] << 24);
    uint32_t single = hd[12] | (hd[13] << 8) | (hd[14] << 16) | ((uint32_t)hd[15] << 24);
    uint32_t rest = ln - sizeof hd;
    if (memcmp(hd, "HEAD", 4) || hl < sizeof hd) return discard(fd, rest);
    if (hl > sizeof hd) { if (hl - sizeof hd > rest) return discard(fd, rest); if (!discard(fd, hl - sizeof hd)) return false; rest -= hl - sizeof hd; }
    char pid[33];
    memcpy(pid, hd + 16, 32);
    pid[32] = 0;
    int wi = -1;
    for (int i = 0; i < 16; i++) if (WAIT[i].pid[0] && !strcmp(WAIT[i].pid, pid)) { wi = i; break; }
    if (wi < 0 || total > s_asm_cap || single > rest) return discard(fd, rest);
    if (strcmp(pid, s_asm_pid)) { strlcpy(s_asm_pid, pid, sizeof s_asm_pid); s_asm_len = 0; s_asm_total = total; }
    if (s_asm_len + single > s_asm_cap) { s_asm_pid[0] = 0; return discard(fd, rest); }
    if (single && rd_exact(fd, s_asm + s_asm_len, single, false) != 1) return false;
    s_asm_len += single;
    if (rest > single && !discard(fd, rest - single)) return false;
    if (hd[48] && s_asm_len == s_asm_total && hd[49] == 0) {
        int id = WAIT[wi].id, kind = WAIT[wi].kind;
        WAIT[wi].pid[0] = 0;
        s_asm_pid[0] = 0;
        decode_thumb(id, kind, s_asm, s_asm_len);
    }
    return true;
}

/* ------------------------------------------------------------------ task */
static void det_task(void *arg)
{
    psa_crypto_init();
    uint8_t *rx = heap_caps_malloc(RXMAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    jpeg_decode_memory_alloc_cfg_t imc = { .buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER };
    s_asm = jpeg_alloc_decoder_mem(ASM_MAX, &imc, &s_asm_cap);
    s_asm_pid[0] = 0;
    memset(WAIT, 0, sizeof WAIT);
    while (D.want && rx) {
        set_status("LOGGING IN...");
        char sid[100];
        if (!session_login(sid, sizeof sid)) { for (int i = 0; i < 30 && D.want; i++) vTaskDelay(pdMS_TO_TICKS(100)); continue; }

        set_status("CONNECTING...");
        int fd = tcp_conn(D.cam.ip, 7681, 1000);
        if (fd < 0) { set_status("EVENT PORT CLOSED"); for (int i = 0; i < 30 && D.want; i++) vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        uint8_t k16[16]; char key[32]; size_t kl = 0;
        esp_fill_random(k16, sizeof k16);
        mbedtls_base64_encode((unsigned char *)key, sizeof key, &kl, k16, sizeof k16);
        key[kl] = 0;
        char req[700];
        int n = snprintf(req, sizeof req,
                         "GET /ISAPI/Event/notification/subscribeEventCap?sessionID=%s HTTP/1.1\r\nHost: %s:7681\r\n"
                         "Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n"
                         "Cookie: WebSession=%s\r\n\r\n", sid, D.cam.ip, key, sid);
        bool ok = send(fd, req, n, 0) == n;
        char hdr[300];
        size_t hl = 0;
        while (ok && hl < sizeof hdr - 1) {      /* read byte-wise up to the blank line so no frame bytes are lost */
            if (recv(fd, hdr + hl, 1, 0) != 1) { ok = false; break; }
            hl++;
            if (hl >= 4 && !memcmp(hdr + hl - 4, "\r\n\r\n", 4)) break;
        }
        hdr[hl] = 0;
        if (!ok || strncmp(hdr, "HTTP/1.1 101", 12)) { close(fd); set_status("WEBSOCKET REFUSED"); for (int i = 0; i < 30 && D.want; i++) vTaskDelay(pdMS_TO_TICKS(100)); continue; }

        bool subscribed = false;
        int64_t last_hb = esp_timer_get_time();
        set_status("WAITING FOR SUBSCRIPTION");
        while (D.want) {
            uint8_t h[10];
            int r = rd_exact(fd, h, 2, true);
            if (r < 0) break;
            if (r == 0) {
                if (esp_timer_get_time() - last_hb > 20000000) {          /* keep the login session alive */
                    char tmp[300];
                    http_req(D.cam.ip, "GET", "/ISAPI/Security/sessionHeartbeat", sid, NULL, tmp, sizeof tmp);
                    last_hb = esp_timer_get_time();
                }
                continue;
            }
            int op = h[0] & 15;
            uint32_t ln = h[1] & 127;
            if (ln == 126) { if (rd_exact(fd, h, 2, false) != 1) break; ln = (h[0] << 8) | h[1]; }
            else if (ln == 127) { uint8_t b8[8]; if (rd_exact(fd, b8, 8, false) != 1) break; ln = ((uint32_t)b8[4] << 24) | (b8[5] << 16) | (b8[6] << 8) | b8[7]; }
            if (op == 8) break;
            if (op == 9 && ln <= 125) {
                uint8_t pl[125];
                if (ln && rd_exact(fd, pl, ln, false) != 1) break;
                ws_send(fd, 10, pl, ln);
                continue;
            }
            if (op == 1 && ln <= RXMAX - 1) {
                if (rd_exact(fd, rx, ln, false) != 1) break;
                rx[ln] = 0;
                const char *t = (const char *)rx;
                if (!subscribed && strstr(t, "SubscribeEventCap")) {
                    static const char SUB[] =
                        "<WSM_Request><id>zigsocket-0001</id><URI>POST /ISAPI/Event/notification/subscribeEvent</URI><body>"
                        "<SubscribeEvent version='2.0' xmlns='http://www.isapi.org/ver20/XMLSchema'><eventMode>all</eventMode>"
                        "<channelMode>all</channelMode></SubscribeEvent></body></WSM_Request>";
                    ws_send(fd, 1, (const uint8_t *)SUB, sizeof SUB - 1);
                    subscribed = true;
                    set_status("LIVE - WAITING FOR PEOPLE");
                } else if (strstr(t, "\"mixedTargetDetection\"")) {
                    handle_event(t);
                    set_status("LIVE");
                } else if (strstr(t, "CaptureResult")) {
                    ESP_LOGI(TAG, "other capture event: %.500s", t);
                } else if (strstr(t, "badAuthorization")) {
                    set_status("LOGIN REFUSED"); break;
                }
                continue;
            }
            if (op == 2) { if (!binary_frame(fd, ln)) break; continue; }   /* cropped pictures */
            if (!discard(fd, ln)) break;
        }
        close(fd);
        if (D.want) { set_status("RECONNECTING..."); vTaskDelay(pdMS_TO_TICKS(1500)); }
    }
    free(rx);
    if (s_asm) { free(s_asm); s_asm = NULL; }
    D.running = false;
    vTaskDelete(NULL);
}

void det_start(int slot)
{
    if (!D.mx) D.mx = xSemaphoreCreateMutex();
    if (D.running && D.want && D.slot == slot) return;
    det_stop();
    cam_t all[CAM_MAX];
    cam_saved(all);
    if (slot < 0 || slot >= CAM_MAX || !all[slot].used) { set_status("NO CAMERA SAVED"); return; }
    D.cam = all[slot];
    D.slot = slot;
    D.n = 0;
    D.want = true;
    D.running = true;
    set_status("STARTING...");
    xTaskCreate(det_task, "det", 10240, NULL, 4, NULL);
}

void det_stop(void)
{
    D.want = false;
    for (int i = 0; i < 100 && D.running; i++) vTaskDelay(pdMS_TO_TICKS(50));
}

int det_get(det_t *out, int max, char *status, int status_n)
{
    if (!D.mx) { if (status) status[0] = 0; return 0; }
    xSemaphoreTake(D.mx, portMAX_DELAY);
    int n = D.n < max ? D.n : max;
    memcpy(out, D.ring, n * sizeof *out);
    if (status) strlcpy(status, D.status, status_n);
    xSemaphoreGive(D.mx);
    return n;
}

/* ------------------------------------------------------------------ overlay on the live picture */
static void box(uint16_t *fb, int stride, int x0, int y0, int x1, int y1, int minx, int miny, int maxx, int maxy, uint16_t c)
{
    if (x0 < minx) x0 = minx;
    if (y0 < miny) y0 = miny;
    if (x1 > maxx - 1) x1 = maxx - 1;
    if (y1 > maxy - 1) y1 = maxy - 1;
    if (x1 - x0 < 3 || y1 - y0 < 3) return;
    for (int t = 0; t < 3; t++) {
        for (int x = x0; x <= x1; x++) { fb[(size_t)(y0 + t) * stride + x] = c; fb[(size_t)(y1 - t) * stride + x] = c; }
        for (int y = y0; y <= y1; y++) { fb[(size_t)y * stride + x0 + t] = c; fb[(size_t)y * stride + x1 - t] = c; }
    }
}

void det_overlay(uint16_t *fb, int stride, int ox, int oy, int dw, int dh)
{
    if (!D.mx || !D.running) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    xSemaphoreTake(D.mx, portMAX_DELAY);
    for (int i = 0; i < D.n; i++) {
        const det_t *d = &D.ring[i];
        if (now - d->t_ms > 3000) continue;
        if (d->has_human) box(fb, stride, ox + d->hx * dw, oy + d->hy * dh, ox + (d->hx + d->hw) * dw, oy + (d->hy + d->hh) * dh, ox, oy, ox + dw, oy + dh, 0x07E0);
        if (d->has_face) box(fb, stride, ox + d->fx * dw, oy + d->fy * dh, ox + (d->fx + d->fw) * dw, oy + (d->fy + d->fh) * dh, ox, oy, ox + dw, oy + dh, 0xFFE0);
        if (d->has_other && d->ow > 0) box(fb, stride, ox + d->ox * dw, oy + d->oy * dh, ox + (d->ox + d->ow) * dw, oy + (d->oy + d->oh) * dh, ox, oy, ox + dw, oy + dh, 0x07FF);
    }
    xSemaphoreGive(D.mx);
}

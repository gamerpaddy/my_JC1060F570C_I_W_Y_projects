/*
 * FRITZ!OS login (login_sid.lua, version 2: two rounds of PBKDF2-SHA256) and the capture stream that the box's own
 * capture page offers (cgi-bin/capture_notimeout). The stream is a pcap file that never ends.
 */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "net.h"
#include "cap.h"
#include "fritz.h"

static const char *TAG = "fritz";
#define IFACE   "1-lan"
#define SNAP    "96"                        /* headers only: keeps the stream small */
#define RXBUF   8192

static SemaphoreHandle_t lock;
static char s_pass[64], s_host[40];
static fz_status_t s_st;
static bool s_on;
static volatile uint32_t s_gen;             /* bumps when the settings change: drop the stream and log in again */

static void set_state(fz_state_t s, const char *msg)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    s_st.state = s;
    strlcpy(s_st.msg, msg, sizeof s_st.msg);
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", msg);
}

void fritz_status(fz_status_t *st)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    *st = s_st;
    strlcpy(st->host, s_host, sizeof st->host);
    st->has_pass = s_pass[0];
    st->on = s_on;
    xSemaphoreGive(lock);
}

static void store(const char *key, const char *val)
{
    nvs_handle_t h;
    if (nvs_open("netmap", NVS_READWRITE, &h) != ESP_OK) return;
    if (val[0]) nvs_set_str(h, key, val); else nvs_erase_key(h, key);
    nvs_commit(h);
    nvs_close(h);
}

void fritz_set_password(const char *p)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(s_pass, p, sizeof s_pass);
    s_gen++;
    xSemaphoreGive(lock);
    store("fzpass", p);
}

void fritz_enable(bool on)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    s_on = on;
    s_gen++;
    xSemaphoreGive(lock);
    store("fzon", on ? "1" : "");
}

void fritz_set_host(const char *h)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(s_host, h, sizeof s_host);
    s_gen++;
    xSemaphoreGive(lock);
    store("fzhost", h);
}

/* ---- minimal HTTP client with chunked decoding ---- */
typedef struct {
    int fd, status;
    bool chunked;
    size_t left;                    /* bytes left in the current chunk */
    uint8_t *buf;
    int pos, len;
    uint32_t gen;
} http_t;

static int raw_byte(http_t *h)
{
    while (h->pos >= h->len) {
        if (h->gen != s_gen) return -1;
        int r = recv(h->fd, h->buf, RXBUF, 0);
        if (r > 0) { h->pos = 0; h->len = r; break; }
        if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) continue;          /* quiet network: keep waiting */
        return -1;
    }
    return h->buf[h->pos++];
}

static bool raw_line(http_t *h, char *out, int cap)
{
    int n = 0, c;
    while ((c = raw_byte(h)) >= 0 && c != '\n')
        if (c != '\r' && n < cap - 1) out[n++] = c;
    out[n] = 0;
    return c >= 0;
}

/* exactly n body bytes (dst may be NULL to skip them); false at the end of the stream */
static bool body_read(http_t *h, void *dst, size_t n)
{
    uint8_t *d = dst;
    while (n) {
        if (h->chunked && !h->left) {
            char l[24];
            if (!raw_line(h, l, sizeof l)) return false;
            if (!l[0] && !raw_line(h, l, sizeof l)) return false;           /* the CRLF behind the previous chunk */
            h->left = strtoul(l, NULL, 16);
            if (!h->left) return false;
        }
        if (h->pos >= h->len) {
            if (raw_byte(h) < 0) return false;
            h->pos--;
        }
        size_t k = h->len - h->pos;
        if (k > n) k = n;
        if (h->chunked && k > h->left) k = h->left;
        if (d) { memcpy(d, h->buf + h->pos, k); d += k; }
        h->pos += k;
        n -= k;
        if (h->chunked) h->left -= k;
    }
    return true;
}

static bool http_open(http_t *h, const char *host, const char *path, const char *post)
{
    char name[40], port[8] = "80";
    strlcpy(name, host, sizeof name);
    char *c = strchr(name, ':');
    if (c) { *c = 0; strlcpy(port, c + 1, sizeof port); }
    struct addrinfo hint = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM }, *ai = NULL;
    if (getaddrinfo(name, port, &hint, &ai) || !ai) return false;
    h->fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct timeval tv = { .tv_sec = 2 };
    setsockopt(h->fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    setsockopt(h->fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    bool ok = h->fd >= 0 && connect(h->fd, ai->ai_addr, ai->ai_addrlen) == 0;
    freeaddrinfo(ai);
    char req[512];
    int n;
    if (post)
        n = snprintf(req, sizeof req, "POST %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\nContent-Type: application/x-www-form-urlencoded\r\n"
                     "Content-Length: %d\r\n\r\n%s", path, name, (int)strlen(post), post);
    else
        n = snprintf(req, sizeof req, "GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", path, name);
    ok = ok && n < (int)sizeof req && send(h->fd, req, n, 0) == n;
    h->pos = h->len = 0;
    h->left = 0;
    h->chunked = false;
    h->status = 0;
    char l[160];
    ok = ok && raw_line(h, l, sizeof l) && strlen(l) > 12;
    if (ok) h->status = atoi(l + 9);
    while (ok && raw_line(h, l, sizeof l) && l[0]) {
        for (char *p = l; *p; p++) *p = tolower((unsigned char)*p);
        if (strstr(l, "transfer-encoding:") && strstr(l, "chunked")) h->chunked = true;
    }
    return ok;
}

static void http_close(http_t *h)
{
    if (h->fd >= 0) close(h->fd);
    h->fd = -1;
}

/* whole (small) reply as a string */
static bool http_text(http_t *h, const char *host, const char *path, const char *post, char *out, int cap)
{
    bool ok = http_open(h, host, path, post);
    int n = 0;
    while (ok && n < cap - 1 && body_read(h, out + n, 1)) n++;
    out[n] = 0;
    http_close(h);
    return ok && h->status == 200;
}

/* ---- login ---- */
static bool tag(const char *xml, const char *name, char *out, int cap)
{
    char open[24];
    snprintf(open, sizeof open, "<%s>", name);
    const char *a = strstr(xml, open);
    if (!a) return false;
    a += strlen(open);
    const char *e = strchr(a, '<');
    if (!e || e - a >= cap) return false;
    memcpy(out, a, e - a);
    out[e - a] = 0;
    return true;
}

static int unhex(const char *s, uint8_t *out, int max)
{
    int n = 0;
    while (s[0] && s[1] && n < max) {
        unsigned v;
        if (sscanf(s, "%2x", &v) != 1) break;
        out[n++] = v;
        s += 2;
    }
    return n;
}

/*
 * Own SHA-256 for this: the two rounds are 66000 iterations, and going through the crypto API for each of them
 * takes many seconds. Here an iteration is just two compressions from precomputed HMAC states.
 */
#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void sha_block(uint32_t h[8], const uint32_t in[16])
{
    static const uint32_t K[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2 };
    uint32_t w[16], a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], k = h[7];
    memcpy(w, in, sizeof w);
    for (int i = 0; i < 64; i++) {
        if (i >= 16) {
            uint32_t x = w[(i + 1) & 15], y = w[(i + 14) & 15];
            w[i & 15] += (ROR(x, 7) ^ ROR(x, 18) ^ (x >> 3)) + w[(i + 9) & 15] + (ROR(y, 17) ^ ROR(y, 19) ^ (y >> 10));
        }
        uint32_t t1 = k + (ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i & 15];
        uint32_t t2 = (ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        k = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += k;
}

/* PBKDF2-HMAC-SHA256, one output block; password up to 64 bytes, salt up to 40 */
static bool pbkdf2(const uint8_t *pw, int pwlen, const uint8_t *salt, int saltlen, int iter, uint8_t out[32])
{
    static const uint32_t IV[8] = { 0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19 };
    if (pwlen > 64 || saltlen > 40 || iter < 1) return false;
    uint32_t in[8], on[8], u[8], sum[8], w[16];
    for (int pass = 0; pass < 2; pass++) {
        uint8_t k[64];
        memset(k, pass ? 0x5C : 0x36, 64);
        for (int i = 0; i < pwlen; i++) k[i] ^= pw[i];
        for (int i = 0; i < 16; i++) w[i] = (uint32_t)k[4*i] << 24 | k[4*i+1] << 16 | k[4*i+2] << 8 | k[4*i+3];
        memcpy(pass ? on : in, IV, sizeof IV);
        sha_block(pass ? on : in, w);
    }
    uint8_t m[64] = { 0 };                                  /* salt | block number 1 | padding */
    memcpy(m, salt, saltlen);
    m[saltlen + 3] = 1;
    m[saltlen + 4] = 0x80;
    uint32_t bits = (64 + saltlen + 4) * 8;
    m[62] = bits >> 8; m[63] = bits;
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)m[4*i] << 24 | m[4*i+1] << 16 | m[4*i+2] << 8 | m[4*i+3];
    for (int n = 0; n < iter; n++) {
        memcpy(u, in, sizeof u);
        sha_block(u, w);
        uint32_t o[16] = { 0 };
        memcpy(o, u, 32);
        o[8] = 0x80000000; o[15] = (64 + 32) * 8;
        memcpy(u, on, sizeof u);
        sha_block(u, o);
        if (!n) memcpy(sum, u, sizeof sum);
        else for (int i = 0; i < 8; i++) sum[i] ^= u[i];
        memset(w, 0, sizeof w);                             /* further rounds hash the previous result */
        memcpy(w, u, 32);
        w[8] = 0x80000000; w[15] = (64 + 32) * 8;
        if (!(n & 4095)) vTaskDelay(1);
    }
    for (int i = 0; i < 32; i++) out[i] = sum[i / 4] >> (24 - 8 * (i & 3));
    return true;
}

static void url_encode(const char *s, char *out, int cap)
{
    int n = 0;
    for (; *s && n < cap - 4; s++) {
        unsigned char c = *s;
        if (isalnum(c) || c == '-' || c == '.' || c == '_') out[n++] = c;
        else n += snprintf(out + n, 4, "%%%02X", c);
    }
    out[n] = 0;
}

/* 1 = logged in, 0 = wrong password, -1 = no usable answer */
static int login(http_t *h, const char *host, const char *pass, char sid[20], int *wait_s)
{
    static char xml[2048];
    char chal[160], user[64] = "", val[24];
    *wait_s = 5;
    if (!http_text(h, host, "/login_sid.lua?version=2", NULL, xml, sizeof xml) || !tag(xml, "Challenge", chal, sizeof chal)) return -1;

    char *part[5] = { 0 }, *save = NULL;
    int n = 0;
    for (char *p = strtok_r(chal, "$", &save); p && n < 5; p = strtok_r(NULL, "$", &save)) part[n++] = p;
    if (n != 5 || strcmp(part[0], "2")) return -1;

    /* the user that logged in last is the one the box preselects */
    const char *u = strstr(xml, "<User last=\"1\"");
    if (!u) u = strstr(xml, "<User>");
    if (!u) u = strstr(xml, "<User ");
    if (u) {
        const char *a = strchr(u, '>'), *e = a ? strchr(a + 1, '<') : NULL;
        if (a && e && e - a - 1 < (int)sizeof user) { memcpy(user, a + 1, e - a - 1); user[e - a - 1] = 0; }
    }

    uint8_t s1[32], s2[32], h1[32], h2[32];
    int n1 = unhex(part[2], s1, sizeof s1), n2 = unhex(part[4], s2, sizeof s2);
    if (!pbkdf2((const uint8_t *)pass, strlen(pass), s1, n1, atoi(part[1]), h1) || !pbkdf2(h1, 32, s2, n2, atoi(part[3]), h2)) return -1;

    static char body[320], enc[200];
    url_encode(user, enc, sizeof enc);
    int m = snprintf(body, sizeof body, "username=%s&response=%s%%24", enc, part[4]);
    for (int i = 0; i < 32 && m < (int)sizeof body - 3; i++) m += snprintf(body + m, 3, "%02x", h2[i]);
    if (!http_text(h, host, "/login_sid.lua?version=2", body, xml, sizeof xml) || !tag(xml, "SID", sid, 20)) return -1;
    if (tag(xml, "BlockTime", val, sizeof val) && atoi(val) > *wait_s) *wait_s = atoi(val);
    return strcmp(sid, "0000000000000000") ? 1 : 0;
}

/* ---- the stream ---- */
static uint32_t rd32(const uint8_t *p, bool swap)
{
    uint32_t v;
    memcpy(&v, p, 4);
    return swap ? __builtin_bswap32(v) : v;
}

static void stop_capture(http_t *h, const char *host, const char *sid)
{
    char path[200], txt[64];
    snprintf(path, sizeof path, "/cgi-bin/capture_notimeout?sid=%s&capture=Stop&ifaceorminor=" IFACE, sid);
    http_text(h, host, path, NULL, txt, sizeof txt);
}

static void stream(http_t *h, const char *host, const char *sid)
{
    char path[200];
    stop_capture(h, host, sid);             /* one left running by an earlier connection has to end first */
    snprintf(path, sizeof path, "/cgi-bin/capture_notimeout?sid=%s&capture=Start&snaplen=" SNAP "&ifaceorminor=" IFACE, sid);
    uint8_t gh[24];
    if (!http_open(h, host, path, NULL) || h->status != 200 || !body_read(h, gh, sizeof gh)) {
        char m[96];
        snprintf(m, sizeof m, "Capture did not start (HTTP %d)", h->status);
        set_state(FZ_ERROR, m);
        return;
    }
    uint32_t magic = rd32(gh, false);
    bool swap = magic == 0xD4C3B2A1 || magic == 0x34CDB2A1 || magic == 0x4D3CB2A1;
    if (swap) magic = __builtin_bswap32(magic);
    bool modified = magic == 0xA1B2CD34;                        /* FRITZ!Box: 8 extra bytes per record */
    if ((!modified && magic != 0xA1B2C3D4 && magic != 0xA1B23C4D) || rd32(gh + 20, swap) != 1) {
        set_state(FZ_ERROR, "Capture stream has an unknown format");
        return;
    }
    set_state(FZ_LIVE, "Live capture from the router");
    cap_router_live(true);

    static uint8_t pkt[128];
    int rh_len = modified ? 24 : 16;
    uint32_t count = 0;
    for (;;) {
        uint8_t rh[24];
        if (!body_read(h, rh, rh_len)) break;
        uint32_t caplen = rd32(rh + 8, swap), origlen = rd32(rh + 12, swap);
        if (caplen > 65535) break;
        uint32_t take = caplen < sizeof pkt ? caplen : sizeof pkt;
        if (!body_read(h, pkt, take) || !body_read(h, NULL, caplen - take)) break;
        cap_frame(pkt, take, origlen, true);
        if (!(++count & 511)) vTaskDelay(1);                    /* never starve the idle task */
    }
    cap_router_live(false);
    http_close(h);
    if (h->gen == s_gen) set_state(FZ_ERROR, "Capture stream ended - reconnecting");
}

static void fritz_task(void *arg)
{
    http_t h = { .fd = -1, .buf = heap_caps_malloc(RXBUF, MALLOC_CAP_SPIRAM) };
    bool stop_due = true;                   /* the box may still be capturing from before a restart */
    for (;;) {
        char pass[64], host[40], sid[20];
        uint32_t gen = s_gen;
        xSemaphoreTake(lock, portMAX_DELAY);
        strlcpy(pass, s_pass, sizeof pass);
        strlcpy(host, s_host, sizeof host);
        bool on = s_on;
        xSemaphoreGive(lock);
        int wait = 5;
        esp_netif_t *n = net_netif();
        esp_netif_ip_info_t ip;
        if (!pass[0]) set_state(FZ_NOPASS, "No router password yet");
        else if (!n || esp_netif_get_ip_info(n, &ip) != ESP_OK) { set_state(FZ_WAITNET, "Waiting for the network"); wait = 2; }
        else if (!on && !stop_due) { set_state(FZ_OFF, "Capture is off"); wait = 3600; }
        else {
            if (!host[0]) snprintf(host, sizeof host, IPSTR, IP2STR(&ip.gw));
            h.gen = gen;
            set_state(FZ_LOGIN, on ? "Logging in to the router..." : "Stopping the capture...");
            int64_t t0 = esp_timer_get_time();
            int r = login(&h, host, pass, sid, &wait);
            ESP_LOGI(TAG, "login result %d after %d ms", r, (int)((esp_timer_get_time() - t0) / 1000));
            if (r > 0 && on) { stop_due = true; stream(&h, host, sid); wait = 3; }
            else if (r > 0) { stop_capture(&h, host, sid); stop_due = false; wait = 0; }
            else if (r == 0) { set_state(FZ_BADPASS, "The router rejected the password"); wait = 3600; }
            else set_state(FZ_ERROR, "No FRITZ!Box login page at this address");
            http_close(&h);
        }
        for (int i = 0; i < wait * 10 && gen == s_gen; i++) vTaskDelay(pdMS_TO_TICKS(100));
        if (!pass[0]) while (gen == s_gen) vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void fritz_start(void)
{
    lock = xSemaphoreCreateMutex();
    nvs_handle_t h;
    if (nvs_open("netmap", NVS_READONLY, &h) == ESP_OK) {
        size_t a = sizeof s_pass, b = sizeof s_host;
        if (nvs_get_str(h, "fzpass", s_pass, &a) != ESP_OK) s_pass[0] = 0;
        if (nvs_get_str(h, "fzhost", s_host, &b) != ESP_OK) s_host[0] = 0;
        char v[4];
        size_t c = sizeof v;
        s_on = nvs_get_str(h, "fzon", v, &c) == ESP_OK;
        nvs_close(h);
    }
    xTaskCreatePinnedToCore(fritz_task, "fritz", 6144, NULL, 5, NULL, 0);
}

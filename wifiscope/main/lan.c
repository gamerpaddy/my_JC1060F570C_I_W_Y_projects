#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <fcntl.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_netif.h"
#include "esp_netif_net_stack.h"
#include "lwip/sockets.h"
#include "lwip/etharp.h"
#include "lwip/netif.h"
#include "net/if.h"
#include "radio.h"
#include "oui.h"
#include "lan.h"

const char *const KIND_NAME[K_COUNT] = { "Device", "Router", "This board", "Phone / tablet", "Computer", "TV / media", "Speaker",
                                         "Printer", "Camera", "Smart home", "Network gear", "Console" };
const port_t PORTS[] = { { 21, "FTP" }, { 22, "SSH" }, { 23, "Telnet" }, { 53, "DNS" }, { 80, "Web" }, { 139, "NetBIOS" }, { 443, "HTTPS" },
                         { 445, "File share" }, { 515, "LPD print" }, { 554, "Video stream" }, { 631, "IPP print" }, { 1883, "MQTT" },
                         { 3389, "Remote desktop" }, { 5000, "Web app" }, { 5900, "VNC" }, { 8008, "Cast" }, { 8080, "Web 8080" },
                         { 8443, "HTTPS 8443" }, { 9100, "Printer" }, { 62078, "Apple sync" } };
const int NPORTS = sizeof PORTS / sizeof PORTS[0];

static EXT_RAM_BSS_ATTR host_t s_dev[MAXDEV];
static lan_info_t s_info = { .gw_rtt = -1, .inet_rtt = -1, .sweep = 100 };
static SemaphoreHandle_t s_lock;
static uint8_t s_mymac[6];
static volatile int s_port_req = -1;
static volatile bool s_rescan;

#define LOCK()   xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_lock)

static bool local_ip(uint32_t ip) { return ip && s_info.up && (ip & s_info.mask) == (s_info.ip & s_info.mask) && (ip | s_info.mask) != 0xFFFFFFFF; }

static void guess_kind(host_t *d)
{
    if (d->ip == s_info.gw) { d->kind = K_ROUTER; return; }
    if (d->ip == s_info.ip) { d->kind = K_SELF; return; }
    char s[80];
    snprintf(s, sizeof s, "%s %s", d->name, oui_vendor(d->mac));
    for (char *c = s; *c; c++) *c = tolower((unsigned char)*c);
    static const struct { const char *word; uint8_t kind; } W[] = {
        { "iphone", K_PHONE }, { "ipad", K_PHONE }, { "android", K_PHONE }, { "galaxy", K_PHONE }, { "pixel", K_PHONE }, { "redmi", K_PHONE },
        { "handy", K_PHONE }, { "phone", K_PHONE }, { "oneplus", K_PHONE }, { "watch", K_PHONE },
        { "bambu", K_PRINTER }, { "prusa", K_PRINTER }, { "lampe", K_IOT }, { "licht", K_IOT }, { "lamp", K_IOT }, { "light", K_IOT },
        { "schalter", K_IOT }, { "steckdose", K_IOT },
        { "repeater", K_NETWORK }, { "avm", K_NETWORK }, { "ubiquiti", K_NETWORK }, { "tp-link", K_NETWORK }, { "netgear", K_NETWORK }, { "switch", K_NETWORK },
        { "playstation", K_GAME }, { "xbox", K_GAME }, { "nintendo", K_GAME },
        { "printer", K_PRINTER }, { "drucker", K_PRINTER }, { "canon", K_PRINTER }, { "epson", K_PRINTER }, { "brother", K_PRINTER },
        { "cam", K_CAMERA }, { "hikvision", K_CAMERA }, { "dahua", K_CAMERA }, { "reolink", K_CAMERA },
        { "tv", K_TV }, { "chromecast", K_TV }, { "roku", K_TV }, { "firestick", K_TV }, { "shield", K_TV },
        { "sonos", K_AUDIO }, { "echo", K_AUDIO }, { "alexa", K_AUDIO }, { "speaker", K_AUDIO },
        { "espressif", K_IOT }, { "esp32", K_IOT }, { "esp-", K_IOT }, { "shelly", K_IOT }, { "tuya", K_IOT }, { "tasmota", K_IOT }, { "plug", K_IOT },
        { "desktop", K_COMPUTER }, { "laptop", K_COMPUTER }, { "-pc", K_COMPUTER }, { "pc-", K_COMPUTER }, { "macbook", K_COMPUTER }, { "imac", K_COMPUTER },
        { "raspberry", K_COMPUTER }, { "intel", K_COMPUTER }, { "micro-star", K_COMPUTER }, { "asustek", K_COMPUTER }, { "dell", K_COMPUTER },
        { "lenovo", K_COMPUTER }, { "giga-byte", K_COMPUTER }, { "asrock", K_COMPUTER },
        { "samsung", K_PHONE }, { "apple", K_PHONE }, { "xiaomi", K_PHONE }, { "private address", K_PHONE },
    };
    for (size_t i = 0; i < sizeof W / sizeof W[0]; i++)
        if (strstr(s, W[i].word)) { d->kind = W[i].kind; return; }
    #define HAS(p) (port_bit(p) >= 0 && (d->ports >> port_bit(p) & 1))
    int port_bit(int p) { for (int i = 0; i < NPORTS; i++) if (PORTS[i].port == p) return i; return -1; }
    d->kind = HAS(9100) || HAS(631) || HAS(515) ? K_PRINTER : HAS(554) ? K_CAMERA : HAS(445) || HAS(3389) || HAS(22) ? K_COMPUTER
            : HAS(62078) ? K_PHONE : HAS(8008) ? K_TV : K_UNKNOWN;
    #undef HAS
}

/* find or add (locked) */
static host_t *dev_for(uint32_t ip, const uint8_t *mac)
{
    host_t *free_ = NULL;
    for (int i = 0; i < MAXDEV; i++) {
        if (s_dev[i].used && s_dev[i].ip == ip) { if (mac) memcpy(s_dev[i].mac, mac, 6); return &s_dev[i]; }
        if (!s_dev[i].used && !free_) free_ = &s_dev[i];
    }
    if (!free_ || !mac) return NULL;
    memset(free_, 0, sizeof *free_);
    free_->used = true;
    free_->ip = ip;
    free_->rtt = -1;
    memcpy(free_->mac, mac, 6);
    free_->first_seen = esp_timer_get_time();
    guess_kind(free_);
    return free_;
}

static void set_name(host_t *d, const char *name, int len)
{
    char b[40];
    int n = 0;
    for (int i = 0; i < len && name[i] && n < (int)sizeof b - 1; i++) if ((unsigned char)name[i] >= 32 && (unsigned char)name[i] < 127) b[n++] = name[i];
    while (n && (b[n - 1] == ' ' || b[n - 1] == '.')) n--;
    b[n] = 0;
    char *dot = strchr(b, '.');                          /* "name.domain": the name is enough */
    if (dot) *dot = 0;
    if (!b[0]) return;
    strlcpy(d->name, b, sizeof d->name);
    guess_kind(d);
}

void lan_frame(const uint8_t *f, int len)
{
    if (!s_info.up || len < 34) return;
    const uint8_t *src = f + 6;
    if (src[0] & 1 || !memcmp(src, s_mymac, 6)) return;
    int type = f[12] << 8 | f[13];
    uint32_t ip = 0;
    const uint8_t *mac = src;
    if (type == 0x0806 && len >= 42) { memcpy(&ip, f + 28, 4); mac = f + 22; }
    else if (type == 0x0800) memcpy(&ip, f + 26, 4);
    else return;
    int ihl = type == 0x0800 ? (f[14] & 15) * 4 : 0;
    const uint8_t *udp = f + 14 + ihl;
    bool is_udp = type == 0x0800 && f[23] == 17 && len >= 14 + ihl + 8;
    /* a phone asking for an address already says its name */
    bool dhcp = is_udp && udp[0] == 0 && udp[1] == 68;
    if (!local_ip(ip) && !dhcp) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2)) != pdTRUE) return;
    if (dhcp) {
        const uint8_t *bootp = udp + 8, *o = bootp + 240, *end = f + len;
        uint32_t want = 0;
        const char *host = NULL;
        int hlen = 0;
        while (o + 2 <= end && o[0] != 255) {
            if (o[0] == 0) { o++; continue; }
            if (o + 2 + o[1] > end) break;
            if (o[0] == 12) { host = (const char *)o + 2; hlen = o[1]; }
            if (o[0] == 50 && o[1] == 4) memcpy(&want, o + 2, 4);
            o += 2 + o[1];
        }
        if (!want && local_ip(ip)) want = ip;
        if (local_ip(want) && host) { host_t *d = dev_for(want, mac); if (d) set_name(d, host, hlen); }
    } else {
        host_t *d = dev_for(ip, mac);
        if (d) { d->last_seen = esp_timer_get_time(); d->frames++; }
    }
    UNLOCK();
}

void lan_snapshot(host_t *out, lan_info_t *info)
{
    LOCK();
    memcpy(out, s_dev, sizeof s_dev);
    *info = s_info;
    UNLOCK();
}

void lan_check_ports(int slot) { if (slot >= 0 && slot < MAXDEV) { LOCK(); if (s_dev[slot].used) s_dev[slot].scan = 1; UNLOCK(); s_port_req = slot; } }
void lan_rescan(void) { s_rescan = true; }

/* ---- sweep ---- */
typedef struct { esp_netif_t *n; uint32_t ip; } arp_req_t;
static esp_err_t arp_send(void *ctx)
{
    arp_req_t *r = ctx;
    struct netif *lw = esp_netif_get_netif_impl(r->n);
    if (!lw) return ESP_FAIL;
    ip4_addr_t a = { .addr = r->ip };
    etharp_request(lw, &a);
    return ESP_OK;
}

/* ---- sockets bound to the link being looked at ---- */
static void bind_if(int fd, esp_netif_t *n)
{
    struct ifreq r = { 0 };
    if (esp_netif_get_netif_impl_name(n, r.ifr_name) == ESP_OK) setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, &r, sizeof r);
}

static int sock(esp_netif_t *n, int type, int proto, int timeout_ms)
{
    int fd = socket(AF_INET, type, proto);
    if (fd < 0) return fd;
    struct timeval tv = { .tv_sec = 0, .tv_usec = timeout_ms * 1000 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    bind_if(fd, n);
    return fd;
}

static void send_to(int fd, uint32_t ip, int port, const void *p, int n)
{
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = ip };
    sendto(fd, p, n, 0, (struct sockaddr *)&a, sizeof a);
}

/* ---- ping ---- */
#define INET_SLOT MAXDEV
static uint16_t cksum(const uint8_t *p, int n)
{
    uint32_t s = 0;
    for (int i = 0; i + 1 < n; i += 2) s += p[i] << 8 | p[i + 1];
    while (s >> 16) s = (s & 0xFFFF) + (s >> 16);
    return ~s;
}

static void ping_round(esp_netif_t *n)
{
    int fd = sock(n, SOCK_RAW, IPPROTO_ICMP, 20);
    if (fd < 0) return;
    static int64_t sent[MAXDEV + 1];
    static int rtt[MAXDEV + 1];
    static uint32_t to[MAXDEV + 1];
    static uint16_t round;
    round++;
    uint32_t inet = esp_ip4addr_aton("1.1.1.1");
    for (int i = 0; i <= MAXDEV; i++) {
        rtt[i] = -1;
        sent[i] = 0;
        LOCK();
        to[i] = i == INET_SLOT ? inet : s_dev[i].used && s_dev[i].ip != s_info.ip ? s_dev[i].ip : 0;
        UNLOCK();
    }
    int next = 0;
    int64_t end = 0;
    for (;;) {
        while (next <= MAXDEV && !to[next]) next++;
        if (next <= MAXDEV) {
            uint8_t p[16] = { 8, 0, 0, 0, 0x57, 0x53, round, next, 'w', 'i', 'f', 'i', 's', 'c', 'o', 'p' };
            uint16_t c = cksum(p, sizeof p);
            p[2] = c >> 8; p[3] = c;
            sent[next] = esp_timer_get_time();
            send_to(fd, to[next], 0, p, sizeof p);
            next++;
            end = esp_timer_get_time() + 900000;
        } else if (!end || esp_timer_get_time() > end) break;
        uint8_t r[96];
        int got;
        while ((got = recv(fd, r, sizeof r, next <= MAXDEV ? MSG_DONTWAIT : 0)) > 0) {
            int h = (r[0] & 15) * 4;
            if (got < h + 8 || r[h] != 0 || r[h + 4] != 0x57 || r[h + 5] != 0x53 || r[h + 6] != (uint8_t)round) continue;
            int i = r[h + 7];
            if (i <= MAXDEV && sent[i] && rtt[i] < 0) rtt[i] = (int)((esp_timer_get_time() - sent[i] + 500) / 1000);
        }
        if (next <= MAXDEV) vTaskDelay(pdMS_TO_TICKS(8));
    }
    close(fd);
    LOCK();
    for (int i = 0; i < MAXDEV; i++) {
        host_t *d = &s_dev[i];
        if (!d->used || !to[i] || d->ip != to[i]) continue;
        d->rtt = rtt[i];
        d->hist[d->ihist] = rtt[i];
        d->ihist = (d->ihist + 1) % RTT_HIST;
        if (d->nhist < RTT_HIST) d->nhist++;
        if (rtt[i] >= 0) { d->replies++; d->last_seen = esp_timer_get_time(); }
        if (d->ip == s_info.gw) s_info.gw_rtt = rtt[i];
    }
    s_info.inet_rtt = rtt[INET_SLOT];
    UNLOCK();
}

/* ---- names: the network's DNS, the device's own mDNS responder, NetBIOS ---- */
static int ptr_query(uint8_t *q, uint16_t id, uint32_t ip)
{
    const uint8_t *b = (const uint8_t *)&ip;
    memset(q, 0, 12);
    q[0] = id >> 8; q[1] = id; q[2] = 1; q[5] = 1;
    int n = 12;
    for (int i = 3; i >= 0; i--) { int l = sprintf((char *)q + n + 1, "%u", b[i]); q[n] = l; n += l + 1; }
    memcpy(q + n, "\x07in-addr\x04" "arpa\0\0\x0c\0\x01", 18);
    return n + 18;
}

/* a domain name at offset i (with compression) as text; returns the offset behind it, -1 on nonsense */
static int dns_name(const uint8_t *m, int len, int i, char *out, int cap)
{
    int n = 0, after = -1, hops = 0;
    while (i < len) {
        int l = m[i];
        if (!l) { i++; break; }
        if ((l & 0xC0) == 0xC0) {
            if (i + 1 >= len || ++hops > 8) return -1;
            if (after < 0) after = i + 2;
            i = (l & 0x3F) << 8 | m[i + 1];
            continue;
        }
        if (i + 1 + l > len) return -1;
        if (out && n + l + 1 < cap) { if (n) out[n++] = '.'; memcpy(out + n, m + i + 1, l); n += l; }
        i += l + 1;
    }
    if (out) out[n] = 0;
    return after >= 0 ? after : i;
}

static void names_round(esp_netif_t *n)
{
    int fd = sock(n, SOCK_DGRAM, IPPROTO_UDP, 50);
    if (fd < 0) return;
    uint8_t q[96];
    int asked = 0;
    for (int i = 0; i < MAXDEV && asked < 24; i++) {
        LOCK();
        bool want = s_dev[i].used && !s_dev[i].name[0] && s_dev[i].tries < 3 && s_dev[i].ip != s_info.ip;
        uint32_t ip = s_dev[i].ip, dns = s_info.dns;
        if (want) s_dev[i].tries++;
        UNLOCK();
        if (!want) continue;
        asked++;
        if (dns) send_to(fd, dns, 53, q, ptr_query(q, 0x1000 | i, ip));
        send_to(fd, ip, 5353, q, ptr_query(q, 0x2000 | i, ip));
        static const uint8_t nb[] = { 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 32, 'C','K','A','A','A','A','A','A','A','A','A','A','A','A','A','A',
                                      'A','A','A','A','A','A','A','A','A','A','A','A','A','A','A','A', 0, 0, 0x21, 0, 1 };
        memcpy(q, nb, sizeof nb);
        q[0] = 0x30; q[1] = i;
        send_to(fd, ip, 137, q, sizeof nb);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    static uint8_t r[600];
    int64_t end = esp_timer_get_time() + 1500000;
    while (asked && esp_timer_get_time() < end) {
        int got = recv(fd, r, sizeof r, 0);
        if (got < 12) continue;
        int kind = r[0] >> 4, i = ((r[0] & 15) << 8 | r[1]) & 0xFFF;
        if (i >= MAXDEV || !(r[2] & 0x80)) continue;
        char name[64] = "";
        int qd = r[4] << 8 | r[5], an = r[6] << 8 | r[7], off = 12;
        if (kind == 1 || kind == 2) {
            for (int k = 0; k < qd && off > 0; k++) { off = dns_name(r, got, off, NULL, 0); if (off > 0) off += 4; }
            for (int k = 0; k < an && off > 0 && off < got; k++) {
                off = dns_name(r, got, off, NULL, 0);
                if (off < 0 || off + 10 > got) break;
                int type = r[off] << 8 | r[off + 1], rl = r[off + 8] << 8 | r[off + 9];
                off += 10;
                if (type == 12) { dns_name(r, got, off, name, sizeof name); break; }
                off += rl;
            }
        } else if (kind == 3) {
            off = dns_name(r, got, off, NULL, 0);
            if (off > 0 && off + 11 < got) {
                off += 10;
                int num = r[off++];
                for (int k = 0; k < num && off + 18 <= got; k++, off += 18)
                    if (r[off + 15] == 0 && !(r[off + 16] & 0x80)) { memcpy(name, r + off, 15); name[15] = 0; break; }
            }
        }
        if (!name[0] || strstr(name, "in-addr")) continue;
        LOCK();
        if (s_dev[i].used && !s_dev[i].name[0]) set_name(&s_dev[i], name, strlen(name));
        UNLOCK();
    }
    close(fd);
}

/* ---- services of one device, when asked for ---- */
static void check_ports(esp_netif_t *n, int slot)
{
    LOCK();
    uint32_t ip = s_dev[slot].ip, found = 0;
    UNLOCK();
    for (int base = 0; base < NPORTS; base += 6) {
        int fd[6], maxfd = -1;
        fd_set w;
        FD_ZERO(&w);
        for (int k = 0; k < 6; k++) {
            fd[k] = -1;
            if (base + k >= NPORTS) continue;
            fd[k] = sock(n, SOCK_STREAM, IPPROTO_TCP, 500);
            if (fd[k] < 0) continue;
            fcntl(fd[k], F_SETFL, O_NONBLOCK);
            struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(PORTS[base + k].port), .sin_addr.s_addr = ip };
            if (connect(fd[k], (struct sockaddr *)&a, sizeof a) && errno != EINPROGRESS) { close(fd[k]); fd[k] = -1; continue; }
            FD_SET(fd[k], &w);
            if (fd[k] > maxfd) maxfd = fd[k];
        }
        int64_t end = esp_timer_get_time() + 700000;
        while (maxfd >= 0 && esp_timer_get_time() < end) {
            fd_set ready = w;
            struct timeval tv = { .tv_usec = 100000 };
            if (select(maxfd + 1, NULL, &ready, NULL, &tv) <= 0) continue;
            for (int k = 0; k < 6; k++) {
                if (fd[k] < 0 || !FD_ISSET(fd[k], &ready)) continue;
                int err = 0;
                socklen_t l = sizeof err;
                getsockopt(fd[k], SOL_SOCKET, SO_ERROR, &err, &l);
                if (!err) found |= 1u << (base + k);
                FD_CLR(fd[k], &w);
                close(fd[k]);
                fd[k] = -1;
            }
        }
        for (int k = 0; k < 6; k++) if (fd[k] >= 0) close(fd[k]);
    }
    LOCK();
    if (s_dev[slot].used && s_dev[slot].ip == ip) { s_dev[slot].ports = found; s_dev[slot].scan = 2; guess_kind(&s_dev[slot]); }
    UNLOCK();
}

/* ---- */
static void lan_task(void *arg)
{
    int64_t next_sweep = 0, next_ping = 0, next_names = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_netif_t *n = radio_netif();
        esp_netif_ip_info_t ip = { 0 };
        if (n && (esp_netif_get_ip_info(n, &ip) != ESP_OK || !ip.ip.addr)) n = NULL;
        bool up = n != NULL;
        if (up != s_info.up || (up && (ip.ip.addr != s_info.ip || ip.gw.addr != s_info.gw))) {
            esp_netif_dns_info_t dns = { 0 };
            if (up) esp_netif_get_dns_info(n, ESP_NETIF_DNS_MAIN, &dns);
            LOCK();
            memset(s_dev, 0, sizeof s_dev);
            s_info = (lan_info_t){ .up = up, .ip = ip.ip.addr, .mask = ip.netmask.addr, .gw = ip.gw.addr,
                                   .dns = dns.ip.u_addr.ip4.addr, .gw_rtt = -1, .inet_rtt = -1, .sweep = 100 };
            if (up) {
                esp_netif_get_mac(n, s_mymac);
                host_t *d = dev_for(s_info.ip, s_mymac);
                if (d) { strlcpy(d->name, "This board", sizeof d->name); d->rtt = 0; d->last_seen = d->first_seen; }
            }
            UNLOCK();
            next_sweep = next_ping = next_names = 0;
        }
        if (!up) continue;
        int64_t now = esp_timer_get_time();
        if (s_rescan) { s_rescan = false; next_sweep = 0; LOCK(); for (int i = 0; i < MAXDEV; i++) s_dev[i].tries = 0; UNLOCK(); }
        if (s_port_req >= 0) { int slot = s_port_req; s_port_req = -1; check_ports(n, slot); }
        if (now >= next_sweep) {
            uint32_t mine = lwip_ntohl(ip.ip.addr), mask = lwip_ntohl(ip.netmask.addr);
            if (mask < 0xFFFFFF00) mask = 0xFFFFFF00;               /* big networks: only the own /24 */
            uint32_t first = (mine & mask) + 1, last = (mine | ~mask) - 1;
            for (uint32_t a = first; a <= last; a++) {
                if (a == mine) continue;
                arp_req_t r = { n, lwip_htonl(a) };
                esp_netif_tcpip_exec(arp_send, &r);
                s_info.sweep = (a - first) * 100 / (last - first + 1);
                vTaskDelay(pdMS_TO_TICKS(12));
            }
            vTaskDelay(pdMS_TO_TICKS(300));
            s_info.sweep = 100;
            s_info.sweeps++;
            next_sweep = esp_timer_get_time() + (s_info.sweeps < 3 ? 12000000 : 45000000);
            next_ping = next_names = 0;
            LOCK();
            for (int i = 0; i < MAXDEV; i++)                        /* gone for ten minutes */
                if (s_dev[i].used && s_dev[i].ip != s_info.ip && now - s_dev[i].last_seen > 600000000) s_dev[i].used = false;
            UNLOCK();
        }
        if (esp_timer_get_time() >= next_names) { names_round(n); next_names = esp_timer_get_time() + 10000000; }
        if (esp_timer_get_time() >= next_ping) { ping_round(n); next_ping = esp_timer_get_time() + 3000000; }
    }
}

void lan_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    memset(s_dev, 0, sizeof s_dev);
    xTaskCreatePinnedToCore(lan_task, "lan", 6144, NULL, 3, NULL, 0);
}

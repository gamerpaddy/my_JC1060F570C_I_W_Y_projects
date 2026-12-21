#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "cap.h"

#define NFLOW 256
#define FLOW_PERIOD_US 90000             /* one flow sends at most about 11 animated packets a second */

typedef struct { flow_t f; bool used; int64_t next, seen; } fslot_t;

static host_t *H;
static fslot_t *F;
static SemaphoreHandle_t lock;
static uint32_t self_ip, own_ip[2], gw_ip, netmask;
static uint8_t self_mac[2][6], gw_mac[6];
static int nself;
static bool gw_known, router_live, demo;
static uint32_t type_cnt[T_COUNT], pkt_cnt, byte_cnt, total;
static cap_stats_t st;
static uint16_t gen;

#define LOCK()   xSemaphoreTake(lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(lock)

static uint16_t be16(const uint8_t *p) { return (p[0] << 8) | p[1]; }

static bool ip_local(uint32_t ip)
{
    const uint8_t *b = (const uint8_t *)&ip;
    if (!ip || b[0] == 10 || (b[0] == 172 && (b[1] & 0xF0) == 16) || (b[0] == 192 && b[1] == 168)) return true;
    if ((b[0] == 169 && b[1] == 254) || (b[0] == 100 && (b[1] & 0xC0) == 64)) return true;
    return b[0] >= 224;
}

static void fixed_host(int i, const char *name)
{
    H[i].used = true;
    H[i].gen = ++gen;
    strlcpy(H[i].name, name, sizeof H[i].name);
    H[i].name_rank = 4;
}

void cap_init(void)
{
    lock = xSemaphoreCreateMutex();
    H = heap_caps_calloc(MAXH, sizeof *H, MALLOC_CAP_SPIRAM);
    F = heap_caps_calloc(NFLOW, sizeof *F, MALLOC_CAP_SPIRAM);
    fixed_host(H_ROUTER, "Router");
    fixed_host(H_INTERNET, "Internet");
    fixed_host(H_SELF, "This display");
}

void cap_set_addr(uint32_t ip, uint32_t eth_ip, uint32_t wl_ip, uint32_t gw, uint32_t mask)
{
    LOCK();
    own_ip[0] = eth_ip; own_ip[1] = wl_ip;
    if (gw != gw_ip) gw_known = false;
    self_ip = ip; gw_ip = gw; netmask = mask;
    H[H_SELF].ip = ip;
    H[H_ROUTER].ip = gw;
    H[H_SELF].last_seen = H[H_ROUTER].last_seen = esp_timer_get_time();
    UNLOCK();
}

void cap_set_self_mac(const uint8_t *m)
{
    LOCK();
    for (int i = 0; i < nself; i++) if (!memcmp(self_mac[i], m, 6)) { UNLOCK(); return; }
    if (nself < 2) memcpy(self_mac[nself++], m, 6);
    if (nself == 1) memcpy(H[H_SELF].mac, m, 6);
    UNLOCK();
}

void cap_router_live(bool live) { router_live = live; }

static void drop_host(int i)
{
    memset(&H[i], 0, sizeof H[i]);
    for (int k = 0; k < NFLOW; k++) if (F[k].used && (F[k].f.src == i || F[k].f.dst == i)) F[k].used = false;
}

static int new_host(const uint8_t *mac, int64_t now)
{
    int pick = -1;
    for (int i = 3; i < MAXH; i++) {
        if (!H[i].used) { pick = i; break; }
        if (pick < 0 || H[i].last_seen < H[pick].last_seen) pick = i;
    }
    drop_host(pick);
    H[pick].used = true;
    H[pick].gen = ++gen;
    H[pick].last_seen = now;
    memcpy(H[pick].mac, mac, 6);
    return pick;
}

/* host slot for a MAC address; creates it when unknown */
static int host_of(const uint8_t *mac, int64_t now)
{
    for (int i = 0; i < nself; i++) if (!memcmp(mac, self_mac[i], 6)) return H_SELF;
    /* the router's radios and switch use neighbouring addresses */
    if (gw_known && (mac[0] & ~2) == (gw_mac[0] & ~2) && !memcmp(mac + 1, gw_mac + 1, 4) && abs(mac[5] - gw_mac[5]) <= 7) return H_ROUTER;
    for (int i = 3; i < MAXH; i++) if (H[i].used && !memcmp(H[i].mac, mac, 6)) return i;
    return new_host(mac, now);
}

static void learn_gateway(const uint8_t *mac)
{
    if (gw_known && !memcmp(gw_mac, mac, 6)) return;
    memcpy(gw_mac, mac, 6);
    gw_known = true;
    memcpy(H[H_ROUTER].mac, mac, 6);
    for (int i = 3; i < MAXH; i++) if (H[i].used && !memcmp(H[i].mac, mac, 6)) drop_host(i);
}

static void count(int src, int dst, int type, int bytes, int64_t now)
{
    H[src].last_seen = now;
    H[src].tx_acc += bytes;
    H[src].last_type = type;
    if (H[src].type_acc[type] < 65000) H[src].type_acc[type]++;
    if (dst != H_BCAST) {
        H[dst].rx_acc += bytes;
        H[dst].last_type = type;
        if (H[dst].type_acc[type] < 65000) H[dst].type_acc[type]++;
        if (dst == H_ROUTER || dst == H_INTERNET) H[dst].last_seen = now;
    }
    type_cnt[type]++;
    pkt_cnt++;
    byte_cnt += bytes;
    total++;

    int h = (src * 131 + dst * 17 + type) & (NFLOW - 1), victim = h;
    for (int n = 0; n < 8; n++) {
        fslot_t *s = &F[(h + n) & (NFLOW - 1)];
        if (s->used && s->f.src == src && s->f.dst == dst && s->f.type == type) {
            if (s->f.pkts < 65000) s->f.pkts++;
            s->f.bytes += bytes;
            s->seen = now;
            return;
        }
        if (!s->used) { victim = (h + n) & (NFLOW - 1); break; }
        if (s->seen < F[victim].seen) victim = (h + n) & (NFLOW - 1);
    }
    F[victim] = (fslot_t){ .f = { src, dst, type, 1, bytes }, .used = true, .seen = now };
}

static void name_from(int i, const char *n, int len, int rank)
{
    if (i < 3 || rank < H[i].name_rank || len <= 0) return;
    int k = 0;
    for (int j = 0; j < len && k < (int)sizeof H[i].name - 1; j++)
        if ((unsigned char)n[j] >= 32 && (unsigned char)n[j] < 127) H[i].name[k++] = n[j];
    H[i].name[k] = 0;
    H[i].name_rank = k ? rank : 0;
}

/* host name option of a DHCP request */
static void parse_dhcp(const uint8_t *p, int n, int64_t now)
{
    if (n < 244 || p[0] != 1 || p[236] != 99 || p[237] != 130) return;
    int i = host_of(p + 28, now);
    for (int o = 240; o + 2 <= n && p[o] != 255;) {
        if (p[o] == 0) { o++; continue; }
        int len = p[o + 1];
        if (o + 2 + len > n) break;
        if (p[o] == 12) name_from(i, (const char *)p + o + 2, len, 2);
        o += 2 + len;
    }
}

/* skip a DNS name; returns the offset behind it or -1. first: the first label */
static int dns_name(const uint8_t *p, int n, int o, char *first, int cap)
{
    int end = -1, jumps = 0;
    bool got = false;
    while (o < n) {
        int l = p[o];
        if (!l) return end >= 0 ? end : o + 1;
        if ((l & 0xC0) == 0xC0) {
            if (o + 1 >= n || ++jumps > 4) return -1;
            if (end < 0) end = o + 2;
            o = ((l & 0x3F) << 8) | p[o + 1];
            continue;
        }
        if (o + 1 + l > n) return -1;
        if (!got && first) { int k = l < cap - 1 ? l : cap - 1; memcpy(first, p + o + 1, k); first[k] = 0; got = true; }
        o += 1 + l;
    }
    return -1;
}

/* mDNS answers: "<name>.local" A record -> name of the sender */
static void parse_mdns(const uint8_t *p, int n, int src, uint32_t sip)
{
    if (n < 12 || !(p[2] & 0x80) || src < 3 || !sip) return;
    int qd = be16(p + 4), rr = be16(p + 6) + be16(p + 8) + be16(p + 10), o = 12;
    for (int i = 0; i < qd && o >= 0; i++) { o = dns_name(p, n, o, NULL, 0); if (o >= 0) o += 4; }
    for (int i = 0; i < rr && i < 24 && o >= 0; i++) {
        char first[40] = "";
        o = dns_name(p, n, o, first, sizeof first);
        if (o < 0 || o + 10 > n) return;
        int type = be16(p + o), len = be16(p + o + 8);
        o += 10;
        if (o + len > n) return;
        if (type == 1 && len == 4 && !memcmp(p + o, &sip, 4)) { name_from(src, first, strlen(first), 1); return; }
        o += len;
    }
}

static int classify(int proto, int sport, int dport)
{
    int lo = sport < dport ? sport : dport, hi = sport < dport ? dport : sport;
    #define IS(x) (lo == (x) || hi == (x))
    if (proto == 6) {
        if (IS(443)) return T_HTTPS;
        if (IS(80) || IS(8080) || IS(8008)) return T_HTTP;
        if (IS(53) || IS(853)) return T_DNS;
        if (IS(445) || IS(139) || IS(548) || IS(2049) || IS(21) || IS(20)) return T_FILES;
        return T_TCP;
    }
    if (IS(443) || IS(80)) return T_QUIC;
    if (IS(53)) return T_DNS;
    if (IS(5353) || IS(1900) || IS(5355) || IS(137) || IS(138) || IS(3702)) return T_DISC;
    if (IS(67) || IS(68) || IS(546) || IS(547) || IS(123)) return T_CTRL;
    return T_UDP;
    #undef IS
}

void cap_frame(const uint8_t *f, int caplen, int origlen, bool from_router)
{
    if (caplen < 14) return;
    int et = be16(f + 12), o = 14;
    while ((et == 0x8100 || et == 0x88A8) && caplen >= o + 4) { et = be16(f + o + 2); o += 4; }

    const uint8_t *dmac = f, *smac = f + 6;
    if (smac[0] & 1) return;
    uint32_t sip = 0, dip = 0;
    int type = T_OTHER, proto = -1, sport = 0, dport = 0, l4 = 0;
    bool v4 = false, v6_from_outside = false, v6_to_outside = false;

    if (et == 0x0800 && caplen >= o + 20) {
        int ihl = (f[o] & 0x0F) * 4;
        if (ihl < 20 || caplen < o + ihl) return;
        v4 = true;
        proto = f[o + 9];
        memcpy(&sip, f + o + 12, 4);
        memcpy(&dip, f + o + 16, 4);
        l4 = o + ihl;
        if (be16(f + o + 6) & 0x1FFF) proto = proto == 6 ? -6 : proto == 17 ? -17 : proto;   /* later fragment */
    } else if (et == 0x86DD && caplen >= o + 40) {
        proto = f[o + 6];
        /* global addresses outside the LAN prefix cannot be told apart reliably: global = 2000::/3 */
        v6_from_outside = (f[o + 8] & 0xE0) == 0x20;
        v6_to_outside = (f[o + 24] & 0xE0) == 0x20;
        l4 = o + 40;
        if (proto == 0 && caplen >= l4 + 8) { proto = f[l4]; l4 += 8 + f[l4 + 1] * 8; }
    } else if (et == 0x0806) type = T_ARP;
    else if (et == 0x88CC) type = T_DISC;
    else if (et == 0x88E1 || et == 0x8912 || et == 0x893A || et < 0x600) type = T_CTRL;

    if (proto == 6 || proto == 17) {
        if (caplen >= l4 + 4) { sport = be16(f + l4); dport = be16(f + l4 + 2); }
        type = classify(proto, sport, dport);
    } else if (proto == 1 || proto == 2 || proto == 58) type = T_CTRL;
    else if (proto == -6) type = T_TCP;
    else if (proto == -17) type = T_UDP;

    LOCK();
    int64_t now = esp_timer_get_time();
    /* the capture stream itself would show up in the capture: leave it out */
    bool mine_s = sip && (sip == own_ip[0] || sip == own_ip[1]), mine_d = dip && (dip == own_ip[0] || dip == own_ip[1]);
    if (v4 && proto == 6 && ((mine_s && dip == gw_ip && dport == 80) || (mine_d && sip == gw_ip && sport == 80))) {
        UNLOCK();
        return;
    }
    if (et == 0x0806 && caplen >= o + 28) {
        uint32_t spa;
        memcpy(&spa, f + o + 14, 4);
        if (spa && spa == gw_ip) learn_gateway(f + o + 8);
    }

    bool from_gw = gw_known && !memcmp(smac, gw_mac, 6), to_gw = gw_known && !memcmp(dmac, gw_mac, 6);
    int src, dst;
    if (from_gw && ((v4 && !ip_local(sip)) || v6_from_outside)) src = H_INTERNET;
    else src = host_of(smac, now);
    if (dmac[0] & 1) dst = H_BCAST;
    else if (to_gw && ((v4 && !ip_local(dip)) || v6_to_outside)) dst = H_INTERNET;
    else dst = host_of(dmac, now);

    /* addresses of local hosts */
    if (src >= 3) {
        uint32_t ip = 0;
        if (v4 && ip_local(sip) && (sip & netmask) == (gw_ip & netmask)) ip = sip;
        else if (et == 0x0806 && caplen >= o + 28) memcpy(&ip, f + o + 14, 4);
        if (ip && ip != gw_ip) H[src].ip = ip;
    }
    if (proto == 17 && caplen > l4 + 8) {
        if (dport == 67) parse_dhcp(f + l4 + 8, caplen - l4 - 8, now);
        else if (sport == 5353 && v4) parse_mdns(f + l4 + 8, caplen - l4 - 8, src, sip);
    }

    if (from_router || !router_live) {
        if (src != dst && !demo) count(src, dst, type, origlen, now);
    } else if (src < MAXH) {
        H[src].last_seen = now;
    }
    UNLOCK();
}

int cap_drain(flow_t *out, int max, int64_t now)
{
    int n = 0;
    static int start;
    LOCK();
    for (int k = 0; k < NFLOW && n < max; k++) {
        fslot_t *s = &F[(start + k) & (NFLOW - 1)];
        if (!s->used || !s->f.pkts || now < s->next) continue;
        out[n++] = s->f;
        s->f.pkts = 0;
        s->f.bytes = 0;
        s->next = now + FLOW_PERIOD_US;
    }
    start = (start + 37) & (NFLOW - 1);
    UNLOCK();
    return n;
}

void cap_hosts(host_t *out)
{
    LOCK();
    memcpy(out, H, MAXH * sizeof *H);
    UNLOCK();
}

void cap_stats(cap_stats_t *s)
{
    LOCK();
    *s = st;
    UNLOCK();
}

void cap_tick(void)
{
    static int64_t last;
    int64_t now = esp_timer_get_time();
    if (!last) { last = now; return; }
    float dt = (now - last) / 1e6f;
    if (dt < 0.2f) return;
    last = now;
    LOCK();
    st.pps = pkt_cnt / dt;
    st.bps = byte_cnt / dt;
    pkt_cnt = byte_cnt = 0;
    for (int t = 0; t < T_COUNT; t++) { st.type_pps[t] = st.type_pps[t] * 0.4f + type_cnt[t] / dt * 0.6f; type_cnt[t] = 0; }
    int n = 0;
    for (int i = 0; i < MAXH; i++) {
        if (!H[i].used) continue;
        if (i != H_INTERNET) n++;
        H[i].tx_bps = H[i].tx_acc / dt;
        H[i].rx_bps = H[i].rx_acc / dt;
        H[i].tx_acc = H[i].rx_acc = 0;
        for (int t = 0; t < T_COUNT; t++) {
            H[i].type_pps[t] = H[i].type_pps[t] * 0.6f + H[i].type_acc[t] / dt * 0.4f;
            H[i].type_acc[t] = 0;
        }
    }
    st.hosts = n;
    st.total = total;
    UNLOCK();
}

void cap_set_name(uint32_t ip, const char *name, int rank)
{
    LOCK();
    for (int i = 3; i < MAXH; i++)
        if (H[i].used && H[i].ip == ip) name_from(i, name, strlen(name), rank);
    UNLOCK();
}

int cap_unnamed(uint32_t *ips, int max)
{
    int n = 0;
    LOCK();
    for (int i = 3; i < MAXH && n < max; i++)
        if (H[i].used && H[i].ip && H[i].name_rank < 3) ips[n++] = H[i].ip;
    UNLOCK();
    return n;
}

/* ---- demo ---- */
static const char *const DEMO_NAMES[] = { "laptop", "phone-anna", "tv-wohnzimmer", "nas", "printer", "desktop", "tablet",
    "speaker-kitchen", "camera-door", "thermostat", "console", "phone-ben", "vacuum", "plug-office", "watch", "pi-hole" };
#define NDEMO 16

void cap_demo(bool on)
{
    LOCK();
    int64_t now = esp_timer_get_time();
    if (on && !demo) {
        for (int i = 0; i < NDEMO; i++) {
            uint8_t mac[6] = { 0x02, 0xDE, 0x30, 0, 0, (uint8_t)i };
            int h = new_host(mac, now);
            strlcpy(H[h].name, DEMO_NAMES[i], sizeof H[h].name);
            H[h].name_rank = 4;
            H[h].ip = 0x0200000A + ((uint32_t)i << 24);
        }
    } else if (!on) {
        for (int i = 3; i < MAXH; i++) if (H[i].used && H[i].mac[0] == 0x02 && H[i].mac[1] == 0xDE) drop_host(i);
    }
    demo = on;
    UNLOCK();
}

void cap_demo_step(int level)
{
    if (!demo) return;
    LOCK();
    int64_t now = esp_timer_get_time();
    int ids[MAXH], n = 0;
    for (int i = 3; i < MAXH; i++) if (H[i].used && H[i].mac[0] == 0x02 && H[i].mac[1] == 0xDE) ids[n++] = i;
    for (int k = 0; k < 60 && n; k++) {
        int a = ids[esp_random() % n], r = esp_random() % 100, type = esp_random() % T_COUNT;
        int src = a, dst = r < 60 ? H_INTERNET : r < 75 ? H_ROUTER : r < 85 ? H_BCAST : ids[esp_random() % n];
        if (dst != H_BCAST && (esp_random() & 1)) { src = dst; dst = a; }
        if (dst == H_BCAST) type = (esp_random() & 1) ? T_ARP : T_DISC;
        if (src != dst) count(src, dst, type, 60 + esp_random() % 1400, now);
    }
    if (level > 1 && n >= 6) {                                    /* three big transfers: about 2 MB/s each */
        for (int k = 0; k < 80; k++) {
            count(H_INTERNET, ids[0], T_HTTPS, 1400, now);
            count(H_INTERNET, ids[2], T_QUIC, 1400, now);
            count(ids[3], ids[5], T_FILES, 1400, now);
        }
    }
    UNLOCK();
}

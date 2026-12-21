#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_netif.h"
#include "esp_netif_net_stack.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "lwip/etharp.h"
#include "lwip/tcpip.h"
#include "net.h"
#include "cap.h"
#include "disc.h"

typedef struct { struct netif *nif; uint32_t ip; } arp_t;

static void do_arp(void *arg)
{
    arp_t *a = arg;
    ip4_addr_t ip = { .addr = a->ip };
    if (netif_is_up(a->nif) && netif_is_link_up(a->nif)) etharp_request(a->nif, &ip);
}

/* reverse lookup at the router: FRITZ!Box answers with the device name ("phone.fritz.box") */
static bool ptr_query(int s, uint32_t server, uint32_t ip, char *out, int cap)
{
    uint8_t q[64], r[300];
    const uint8_t *b = (const uint8_t *)&ip;
    uint16_t id = esp_random();
    memset(q, 0, 12);
    q[0] = id >> 8; q[1] = id; q[2] = 1; q[5] = 1;
    int n = 12;
    for (int i = 3; i >= 0; i--) {
        char part[4];
        int l = snprintf(part, sizeof part, "%u", b[i]);
        q[n++] = l; memcpy(q + n, part, l); n += l;
    }
    memcpy(q + n, "\7in-addr\4arpa\0\0\x0c\0\1", 18);
    n += 18;
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(53), .sin_addr.s_addr = server };
    if (sendto(s, q, n, 0, (struct sockaddr *)&sa, sizeof sa) != n) return false;
    for (int tries = 0; tries < 3; tries++) {
        int len = recv(s, r, sizeof r, 0);
        if (len < n) return false;
        if (r[0] != q[0] || r[1] != q[1]) continue;
        if ((r[3] & 0x0F) || !r[7]) return false;
        int o = n;                                              /* the question is echoed back unchanged */
        while (o < len && r[o] && (r[o] & 0xC0) != 0xC0) o += r[o] + 1;
        o += (o < len && r[o]) ? 2 : 1;
        if (o + 10 >= len || r[o + 1] != 12) return false;
        o += 10;
        int l = r[o];
        if (!l || (l & 0xC0) || o + 1 + l > len) return false;
        if (l > cap - 1) l = cap - 1;
        memcpy(out, r + o + 1, l);
        out[l] = 0;
        return true;
    }
    return false;
}

static void disc_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct timeval tv = { .tv_usec = 600000 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    int64_t next_sweep = 0, next_names = 0;
    int host = 0;
    static arp_t a;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(25));
        esp_netif_t *n = net_netif();
        esp_netif_ip_info_t ip;
        if (!n || esp_netif_get_ip_info(n, &ip) != ESP_OK) { next_sweep = 0; host = 0; continue; }
        int64_t now = esp_timer_get_time();
        if (!host && now >= next_sweep) { host = 1; next_sweep = now + 30000000; }
        if (host) {                                             /* one ARP request per round: a calm sweep of the /24 */
            a.nif = esp_netif_get_netif_impl(n);
            a.ip = (ip.ip.addr & htonl(0xFFFFFF00)) | htonl(host);
            if (a.ip != ip.ip.addr) tcpip_callback(do_arp, &a);
            if (++host > 254) { host = 0; next_names = now + 1000000; }
        }
        if (now >= next_names && ip.gw.addr) {
            next_names = now + 5000000;
            uint32_t ips[12];
            static uint32_t skip;                               /* rotate so hosts without a name don't block others */
            uint32_t all[MAXH];
            int k = cap_unnamed(all, MAXH), m = 0;
            for (; m < 12 && m < k; m++) ips[m] = all[(skip + m) % k];
            skip += m;
            for (int i = 0; i < m; i++) {
                char name[28];
                if (ptr_query(s, ip.gw.addr, ips[i], name, sizeof name)) cap_set_name(ips[i], name, 3);
            }
        }
    }
}

void disc_start(void) { xTaskCreatePinnedToCore(disc_task, "disc", 4096, NULL, 3, NULL, 0); }

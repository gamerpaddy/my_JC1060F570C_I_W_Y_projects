/* Packet classification and the table of hosts seen on the network. Thread safe. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { T_HTTPS, T_QUIC, T_HTTP, T_DNS, T_DISC, T_ARP, T_CTRL, T_FILES, T_TCP, T_UDP, T_OTHER, T_COUNT };

#define MAXH       56
#define H_ROUTER   0
#define H_INTERNET 1
#define H_SELF     2
#define H_BCAST    255

typedef struct {
    bool used;
    uint8_t mac[6];
    uint32_t ip;                    /* IPv4, network byte order, 0 = unknown */
    char name[28];
    uint8_t name_rank;              /* 3 router DNS, 2 DHCP, 1 mDNS */
    uint8_t last_type;
    uint16_t gen;                   /* changes when the slot gets a new owner */
    int64_t last_seen;              /* us */
    uint32_t tx_acc, rx_acc;
    float tx_bps, rx_bps;
    float type_pps[T_COUNT];
    uint16_t type_acc[T_COUNT];
} host_t;

typedef struct { uint8_t src, dst, type; uint16_t pkts; uint32_t bytes; } flow_t;

typedef struct {
    float pps, bps;
    float type_pps[T_COUNT];
    int hosts;
    uint32_t total;                 /* packets counted since start */
} cap_stats_t;

void cap_init(void);
void cap_set_addr(uint32_t self_ip, uint32_t eth_ip, uint32_t wifi_ip, uint32_t gw_ip, uint32_t mask);
void cap_set_self_mac(const uint8_t *mac);
/* one Ethernet frame; caplen bytes are present of origlen on the wire. from_router: from the FRITZ!Box capture */
void cap_frame(const uint8_t *f, int caplen, int origlen, bool from_router);
void cap_router_live(bool live);                 /* while true, only router frames are counted (no double counting) */
int  cap_drain(flow_t *out, int max, int64_t now);
void cap_hosts(host_t *out);                     /* copies MAXH entries */
void cap_stats(cap_stats_t *s);
void cap_tick(void);                             /* about once a second: rates */
void cap_set_name(uint32_t ip, const char *name, int rank);
int  cap_unnamed(uint32_t *ips, int max);        /* hosts with an IP but no router name */
void cap_demo(bool on);                          /* synthetic hosts and traffic, for testing */
void cap_demo_step(int level);                   /* 1 light, 2 with heavy transfers */

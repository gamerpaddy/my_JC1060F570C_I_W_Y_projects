/* The devices on the joined network: ARP sweep, ping, names, open services. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define MAXDEV   64
#define RTT_HIST 48

enum { K_UNKNOWN, K_ROUTER, K_SELF, K_PHONE, K_COMPUTER, K_TV, K_AUDIO, K_PRINTER, K_CAMERA, K_IOT, K_NETWORK, K_GAME, K_COUNT };
extern const char *const KIND_NAME[K_COUNT];

typedef struct {
    bool used;
    uint32_t ip;                        /* network byte order */
    uint8_t mac[6];
    char name[40];
    uint8_t kind, tries;
    int16_t rtt;                        /* ms, -1 = does not answer pings */
    int16_t hist[RTT_HIST];
    uint8_t nhist, ihist;
    uint32_t replies, frames;           /* count up: used to animate */
    int64_t first_seen, last_seen;
    uint32_t ports;                     /* bit per entry of PORTS */
    uint8_t scan;                       /* 0 not checked, 1 checking, 2 done */
} host_t;

typedef struct {
    bool up;
    uint32_t ip, mask, gw, dns;
    int gw_rtt, inet_rtt;               /* ms, -1 = no answer */
    int sweep;                          /* percent of the current sweep, 100 = idle */
    uint32_t sweeps;
} lan_info_t;

typedef struct { uint16_t port; const char *name; } port_t;
extern const port_t PORTS[];
extern const int NPORTS;

void lan_start(void);
void lan_snapshot(host_t *out, lan_info_t *info);       /* all MAXDEV slots */
void lan_frame(const uint8_t *f, int len);         /* every frame the board receives */
void lan_check_ports(int slot);
void lan_rescan(void);

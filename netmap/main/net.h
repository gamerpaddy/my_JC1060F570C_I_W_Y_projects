/* Ethernet + Wi-Fi connection manager (several saved networks, retained in NVS); feeds every frame to cap.c. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_netif.h"

#define NET_SAVED  6
#define NET_SCAN   8

typedef enum { WL_IDLE, WL_CONNECTING, WL_CONNECTED, WL_FAILED } wl_state_t;

typedef struct {
    bool eth_link;
    char eth_ip[16];
    wl_state_t wl;
    char ssid[33];              /* network connected to / being tried */
    char wl_ip[16];
    int rssi;
    bool scanning;
    char msg[96];               /* result of the last Wi-Fi action */
    bool msg_bad;
} net_status_t;

typedef struct { char ssid[33]; int8_t rssi; bool open, saved; } net_ap_t;

void     net_start(void);
void     net_ethernet(bool on);                          /* debug: behave as if the cable were pulled */
uint32_t net_version(void);                             /* bumps whenever something in net_status_t changes */
void     net_status(net_status_t *st);
void     net_scan(void);                                /* asynchronous */
int      net_scan_results(net_ap_t *out, int max);
void     net_connect(const char *ssid, const char *pass);   /* asynchronous; saved when it succeeds */
void     net_connect_saved(int i);
void     net_forget(int i);
int      net_saved(char ssids[NET_SAVED][33]);
void     net_hold(bool hold);                           /* pause auto-connect while the user is picking a network */
esp_netif_t *net_netif(void);                           /* the interface in use (cable first), NULL = offline */

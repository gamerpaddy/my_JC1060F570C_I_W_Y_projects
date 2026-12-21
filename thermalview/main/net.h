/* Wi-Fi station (credentials in NVS namespace "wifi", same as the screenstream project) + HTTP server. */
#pragma once
#include <stdbool.h>

typedef struct { char ssid[33]; int rssi; bool open; } net_ap_t;

void        net_init(void);
const char *net_ip(void);                 /* "" while not connected */
const char *net_saved_ssid(void);
int         net_version(void);            /* increments on every connectivity change */
int         net_scan(net_ap_t *out, int max);          /* blocking; drops the current connection */
bool        net_connect(const char *ssid, const char *pass);   /* blocking (<= 15 s); saves the credentials on success */
void        net_resume(void);             /* reconnect with the saved credentials */
void        net_forget(void);
void        web_start(void);              /* HTTP server (net.c calls it once Wi-Fi is up) */

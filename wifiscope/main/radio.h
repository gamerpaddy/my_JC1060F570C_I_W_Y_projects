/* The radio: listens to beacons on all 2.4 GHz channels and joins networks. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_netif.h"

#define MAXAP   96
#define NCH     13
#define AP_HIST 60

enum { SEC_OPEN, SEC_OWE, SEC_WEP, SEC_WPA, SEC_WPA2, SEC_WPA23, SEC_WPA3, SEC_EAP, SEC_UNKNOWN, SEC_COUNT };
extern const char *const SEC_NAME[SEC_COUNT];

typedef struct {
    bool used, wps, pmf_cap, pmf_req, ccmp, tkip, gcmp, beacon_seen;
    uint8_t bssid[6];
    char ssid[33];
    uint8_t chan, sec;
    int8_t above;                   /* 40 MHz: secondary channel above (+1) / below (-1) */
    uint16_t width;                 /* MHz */
    int8_t rssi, rssi_max, rssi_min;
    float level;                    /* smoothed rssi */
    uint8_t gen;                    /* Wi-Fi 4/5/6/7, 0 = older or not known */
    uint8_t streams;
    uint16_t max_rate;              /* Mbit/s */
    int16_t stations;               /* advertised by the access point, -1 = not advertised */
    int8_t busy;                    /* advertised channel use in %, -1 = not advertised */
    uint8_t heard;                  /* client radios overheard */
    char country[3];
    char model[28];                 /* from WPS */
    uint16_t beacon_int;
    uint64_t uptime_us;
    uint32_t beacons;
    int64_t first_seen, last_seen;
    int8_t hist[AP_HIST];
    uint8_t nhist, ihist;
} ap_t;

typedef enum { LINK_IDLE, LINK_CONNECTING, LINK_CONNECTED, LINK_FAILED } link_state_t;

typedef struct {
    link_state_t state;
    char ssid[33];
    char msg[80];
    uint8_t bssid[6];
    int rssi, chan;
} link_t;

typedef struct {
    float fps[NCH + 1];             /* frames per second heard on each channel */
    int hop;                        /* channel listened to right now */
    uint32_t sweeps, frames;
    bool paused;
} air_t;

void radio_start(void);
void radio_snapshot(ap_t *out);                         /* all MAXAP slots */
void radio_air(air_t *out);
void radio_link(link_t *out);
void radio_connect(const char *ssid, const char *pass);
void radio_disconnect(void);
bool radio_saved_pass(const char *ssid, char pass[65]);
void radio_pause(bool on);
esp_netif_t *radio_netif(void);                         /* the joined network, NULL = none */

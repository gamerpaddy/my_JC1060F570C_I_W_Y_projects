#pragma once
#include <stdbool.h>
#include <stdint.h>

#define ZB_MAX_DEV 8

typedef enum { ZB_DEV_FREE = 0, ZB_DEV_SETUP, ZB_DEV_READY } zb_dev_state_t;

typedef struct {
    zb_dev_state_t state;
    uint8_t  ieee[8];          /* little-endian as used by the stack */
    uint16_t short_addr;
    uint8_t  ep;
    char     name[20];
    /* live values */
    bool     online;
    bool     on;
    bool     have_on, have_pwr;
    float    watts;            /* ActivePower, W */
    float    va;               /* the "RMSCurrent" field of this plug: reports VA */
    float    volts;            /* RMSVoltage, V (0 if the plug does not report it) */
} zb_dev_t;

typedef enum { ZB_NET_STARTING = 0, ZB_NET_FORMING, ZB_NET_UP, ZB_NET_ERROR } zb_net_t;

typedef struct {
    zb_net_t net;
    int      channel;
    uint16_t pan;
    int      pair_left_s;      /* >0 while the network is open for new devices */
    int      dev_count;
} zb_status_t;

void zb_start(void);                       /* load saved devices, start the Zigbee coordinator task */
void zb_get_status(zb_status_t *st);
bool zb_get_dev(int slot, zb_dev_t *out);  /* false if slot is free */
void zb_pair(bool open);                   /* open / close the network for new devices (multiple allowed) */
void zb_set_on(int slot, int on);          /* 0 off, 1 on, 2 toggle */
void zb_remove(int slot);                  /* make the plug leave + forget it */
void zb_factory_reset(void);               /* forget the network and every device, restart */
void zb_radio_wifi_first(bool wifi_first); /* coexistence: true = Zigbee yields the radio to Wi-Fi */

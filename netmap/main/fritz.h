/* FRITZ!Box live packet capture: log in, stream the pcap of the LAN bridge and feed it to cap.c. */
#pragma once
#include <stdbool.h>

typedef enum { FZ_NOPASS, FZ_WAITNET, FZ_LOGIN, FZ_OFF, FZ_LIVE, FZ_BADPASS, FZ_ERROR } fz_state_t;
typedef struct {
    fz_state_t state;
    char msg[96];
    char host[40];                  /* "" = the default gateway */
    bool has_pass;
    bool on;                        /* the user wants the capture running */
} fz_status_t;

void fritz_start(void);
void fritz_status(fz_status_t *st);
/* A running capture switches off the box's hardware acceleration, so it is off until asked for. Saved in NVS. */
void fritz_enable(bool on);
void fritz_set_password(const char *pass);          /* saved in NVS; "" forgets it */
void fritz_set_host(const char *host);              /* "host[:port]", "" = default gateway (used for testing) */

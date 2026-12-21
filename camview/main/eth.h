#pragma once
#include <stdbool.h>
#include "esp_err.h"
esp_err_t eth_start(void);        /* IP101 over RMII, DHCP (same wiring/recipe as hwtest + lanspeed) */
bool eth_link(void);
const char *eth_ip(void);         /* "" until DHCP finished */
const char *eth_speed(void);      /* "100M full" etc. */

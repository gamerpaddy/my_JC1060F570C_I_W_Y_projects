#pragma once
#include <stdint.h>

/* short vendor name of a MAC address; "Private address" for randomised ones, "" if unknown */
const char *oui_vendor(const uint8_t mac[6]);

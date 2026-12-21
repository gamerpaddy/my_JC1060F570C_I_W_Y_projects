/* What the user decided about devices, kept in NVS by MAC address: own names, hidden ones. UI task only. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "cap.h"

#define PREF_MAX 64
typedef struct { uint8_t mac[6]; uint8_t hidden, custom; char name[28]; } pref_t;

void prefs_load(void);
void prefs_key(const host_t *h, int i, uint8_t mac[6]);
void prefs_rename(const uint8_t mac[6], const char *name);             /* "" = back to the automatic name */
void prefs_hide(const uint8_t mac[6], const char *label);
void prefs_unhide(const uint8_t mac[6]);
void prefs_unhide_all(void);
int  prefs_hidden(const pref_t **out, int max);
void prefs_apply(host_t *h, bool drop_hidden);                         /* h: MAXH entries from cap_hosts() */

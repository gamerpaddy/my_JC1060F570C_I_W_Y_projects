#pragma once
/*
 * Wi-Fi is normally set up on the board itself (touch "Wi-Fi setup" on the waiting screen); credentials are kept in flash.
 * These optional compile-time values are only used when nothing has been saved. Leave WIFI_SSID "" to disable.
 */
#define WIFI_SSID     ""
#define WIFI_PASSWORD ""

#define STREAM_TCP_PORT   5000   /* PC connects here and pushes JPEG frames */
#define STREAM_DISC_PORT  5001   /* UDP discovery: PC broadcasts "SCREENSTREAM?" */
#define BACKLIGHT_PCT     90

/* Save the current frame to the SD card: raw 16-bit TIFF (exact counts) + false-colour BMP (what you see, native size). */
#pragma once
#include <stddef.h>
void save_init(void);
void save_request(void);                          /* async; poll save_status() */
const char *save_status(void);                    /* short human readable result of the last/ongoing save */

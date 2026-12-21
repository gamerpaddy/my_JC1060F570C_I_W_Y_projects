#include <stddef.h>
#include "oui.h"

extern const uint8_t oui_start[] asm("_binary_oui_bin_start");

static const char *find(uint32_t key)
{
    const uint8_t *b = oui_start;
    uint32_t n = b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
    const uint8_t *rows = b + 8, *names = rows + n * 6;
    int lo = 0, hi = (int)n - 1;
    while (lo <= hi) {
        int m = (lo + hi) / 2;
        const uint8_t *r = rows + m * 6;
        uint32_t k = (uint32_t)r[0] << 16 | r[1] << 8 | r[2];
        if (k == key) return (const char *)names + (r[3] | r[4] << 8 | (uint32_t)r[5] << 16);
        if (k < key) lo = m + 1; else hi = m - 1;
    }
    return NULL;
}

const char *oui_vendor(const uint8_t mac[6])
{
    uint32_t key = (uint32_t)mac[0] << 16 | mac[1] << 8 | mac[2];
    const char *v = find(key);
    if (v) return v;
    if (mac[0] & 2) {                                   /* locally administered */
        v = find(key & ~0x020000u);                     /* access points derive extra BSSIDs from their own address */
        return v ? v : "Private address";
    }
    return "";
}

#include <string.h>
#include "nvs.h"
#include "prefs.h"

static pref_t s_p[PREF_MAX];
static int s_n;

void prefs_load(void)
{
    nvs_handle_t h;
    size_t len = sizeof s_p;
    if (nvs_open("netmap", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_blob(h, "devs", s_p, &len) == ESP_OK && len % sizeof s_p[0] == 0) s_n = len / sizeof s_p[0];
    nvs_close(h);
}

static void store(void)
{
    nvs_handle_t h;
    if (nvs_open("netmap", NVS_READWRITE, &h) != ESP_OK) return;
    if (s_n) nvs_set_blob(h, "devs", s_p, s_n * sizeof s_p[0]);
    else nvs_erase_key(h, "devs");
    nvs_commit(h);
    nvs_close(h);
}

static int find(const uint8_t mac[6])
{
    for (int i = 0; i < s_n; i++)
        if (!memcmp(s_p[i].mac, mac, 6)) return i;
    return -1;
}

static pref_t *entry(const uint8_t mac[6])
{
    int i = find(mac);
    if (i >= 0) return &s_p[i];
    if (s_n == PREF_MAX) { memmove(s_p, s_p + 1, (PREF_MAX - 1) * sizeof s_p[0]); s_n--; }
    memset(&s_p[s_n], 0, sizeof s_p[0]);
    memcpy(s_p[s_n].mac, mac, 6);
    return &s_p[s_n++];
}

static void prune(void)
{
    int k = 0;
    for (int i = 0; i < s_n; i++)
        if (s_p[i].hidden || s_p[i].custom) s_p[k++] = s_p[i];
    s_n = k;
}

void prefs_key(const host_t *h, int i, uint8_t mac[6])
{
    static const uint8_t internet[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0x01 };
    memcpy(mac, i == H_INTERNET ? internet : h->mac, 6);
}

void prefs_rename(const uint8_t mac[6], const char *name)
{
    pref_t *p = entry(mac);
    p->custom = name[0] != 0;
    if (p->custom) strlcpy(p->name, name, sizeof p->name);
    prune();
    store();
}

void prefs_hide(const uint8_t mac[6], const char *label)
{
    pref_t *p = entry(mac);
    p->hidden = 1;
    if (!p->custom) strlcpy(p->name, label, sizeof p->name);
    store();
}

void prefs_unhide(const uint8_t mac[6])
{
    int i = find(mac);
    if (i >= 0) s_p[i].hidden = 0;
    prune();
    store();
}

void prefs_unhide_all(void)
{
    for (int i = 0; i < s_n; i++) s_p[i].hidden = 0;
    prune();
    store();
}

int prefs_hidden(const pref_t **out, int max)
{
    int n = 0;
    for (int i = 0; i < s_n && n < max; i++)
        if (s_p[i].hidden) out[n++] = &s_p[i];
    return n;
}

void prefs_apply(host_t *h, bool drop_hidden)
{
    if (!s_n) return;
    for (int i = 0; i < MAXH; i++) {
        if (!h[i].used) continue;
        uint8_t mac[6];
        prefs_key(&h[i], i, mac);
        int k = find(mac);
        if (k < 0) continue;
        if (s_p[k].custom) strlcpy(h[i].name, s_p[k].name, sizeof h[i].name);
        if (s_p[k].hidden && drop_hidden && i != H_ROUTER) h[i].used = false;
    }
}

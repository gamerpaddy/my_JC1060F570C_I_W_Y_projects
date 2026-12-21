/* Parser for the PC's snapshot text: one record per line, fields separated by TAB, first field = record type. */
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "data.h"

static pcdata_t *g_cur, *g_new;
static SemaphoreHandle_t g_lock;
static volatile uint32_t g_ver;
static uint32_t g_last_ev;
static volatile bool g_fresh = true;

void data_init(void)
{
    g_cur = heap_caps_calloc(1, sizeof *g_cur, MALLOC_CAP_SPIRAM);
    g_new = heap_caps_calloc(1, sizeof *g_new, MALLOC_CAP_SPIRAM);
    g_lock = xSemaphoreCreateMutex();
    assert(g_cur && g_new && g_lock);
}

void data_new_connection(void) { g_fresh = true; }

uint32_t data_version(void) { return g_ver; }

void data_get(pcdata_t *out)
{
    xSemaphoreTake(g_lock, portMAX_DELAY);
    memcpy(out, g_cur, sizeof *out);
    xSemaphoreGive(g_lock);
}

#define S(dst, i) strlcpy((dst), (i) < n ? f[i] : "", sizeof(dst))
#define I(i)      ((i) < n ? atoi(f[i]) : 0)
#define F(i)      ((i) < n ? strtof(f[i], NULL) : 0.0f)

static void record(pcdata_t *d, char **f, int n)
{
    switch (f[0][0]) {
    case 'F':                                       /* the slow lists follow: replace them */
        d->has_gpu = false;
        d->nvol = d->ndisk = d->nnic = d->nmon = d->ntc = d->ntm = d->nusb = d->nev = 0;
        d->slow_seq++;
        break;
    case 'r':
        for (int i = 0; i < d->ndisk; i++)
            if (d->disk[i].num == I(1)) { d->disk[i].rd = F(2); d->disk[i].wr = F(3); d->disk[i].active = I(4); }
        break;
    case 'n':
        if (I(1) < d->nnic) { d->nic[I(1)].up = F(2); d->nic[I(1)].down = F(3); }
        break;
    case 'H':
        S(d->host, 1); S(d->os, 2); d->uptime = I(3); d->procs = I(4); d->nthreads = I(5);
        S(d->clock, 6); S(d->date, 7); d->battery = n > 8 ? I(8) : -1;
        break;
    case 'S':
        S(d->cpu_name, 1); S(d->board, 2); S(d->gpu_name, 3); S(d->driver, 4); S(d->bios, 5);
        break;
    case 'C':
        d->cpu_load = I(1); d->cpu_mhz = I(2); d->base_mhz = I(3); d->cores = I(4); d->threads = I(5);
        d->cpu_temp = I(6); d->cpu_power = I(7);
        break;
    case 'K': {
        d->ncore = 0;
        for (char *p = n > 1 ? f[1] : NULL; p && *p && d->ncore < MAX_CORES; ) {
            d->core[d->ncore++] = (uint8_t)atoi(p);
            p = strchr(p, ',');
            if (p) p++;
        }
        break;
    }
    case 'G':
        d->has_gpu = true;
        d->gpu.load = I(1); d->gpu.temp = I(2); d->gpu.power = I(3); d->gpu.plimit = I(4); d->gpu.mem = I(5);
        d->gpu.memtot = I(6); d->gpu.clk = I(7); d->gpu.mclk = I(8); d->gpu.fan = I(9); d->gpu.enc = I(10); d->gpu.dec = I(11);
        break;
    case 'M':
        d->ram_used = I(1); d->ram_total = I(2); d->swap_used = I(3); d->swap_total = I(4);
        break;
    case 'D':
        if (d->nvol < MAX_VOL) {
            vol_t *v = &d->vol[d->nvol++];
            S(v->letter, 1); S(v->label, 2); v->used = F(3); v->total = F(4); v->removable = I(5);
        }
        break;
    case 'P':
        if (d->ndisk < MAX_DISK) {
            disk_t *p = &d->disk[d->ndisk++];
            p->num = I(1); S(p->model, 2); S(p->type, 3); S(p->health, 4); p->size_gb = I(5); S(p->letters, 6);
            p->rd = p->wr = 0; p->active = 0;
        }
        break;
    case 'N':
        if (d->nnic < MAX_NIC) {
            nic_t *c = &d->nic[d->nnic++];
            S(c->name, 1); S(c->ip, 2); c->speed = I(3); c->up = c->down = 0;
        }
        break;
    case 'V':
        if (d->nmon < MAX_MON) {
            mon_t *m = &d->mon[d->nmon++];
            S(m->res, 2); m->hz = I(3);
        }
        break;
    case 'T': {
        bool mem = n > 1 && f[1][0] == 'm';
        int *cnt = mem ? &d->ntm : &d->ntc;
        if (*cnt < MAX_TOP) {
            proc_t *p = mem ? &d->topm[(*cnt)++] : &d->topc[(*cnt)++];
            S(p->name, 2); p->cpu = F(3); p->mem = I(4); p->count = I(5);
        }
        break;
    }
    case 'U':
        if (d->nusb < MAX_USB) {
            usbdev_t *u = &d->usb[d->nusb++];
            S(u->name, 1); S(u->kind, 2); S(u->ids, 3);
        }
        break;
    case 'E':
        if (d->nev < MAX_EV) {
            usbev_t *e = &d->ev[d->nev++];
            e->kind = n > 1 ? f[1][0] : 'c'; e->id = (uint32_t)I(2); S(e->when, 3); S(e->name, 4); S(e->ids, 5); e->live = I(6);
        }
        break;
    }
}

static void push(float *h, int n, float v)
{
    if (n == HIST) memmove(h, h + 1, (HIST - 1) * sizeof *h);
    h[n == HIST ? HIST - 1 : n] = v;
}

void data_feed(char *text)
{
    pcdata_t *d = g_new;
    memcpy(d, g_cur, sizeof *d);                    /* only this task writes g_cur, reading it unlocked is safe */
    bool slow = text[0] == 'F';

    char *save = NULL;
    for (char *line = strtok_r(text, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
        char *f[14];
        int n = 0;
        f[n++] = line;
        for (char *p = line; *p && n < 14; p++)
            if (*p == '\t') { *p = 0; f[n++] = p + 1; }
        record(d, f, n);
    }

    float rd = 0, wr = 0, up = 0, down = 0;
    for (int i = 0; i < d->ndisk; i++) { rd += d->disk[i].rd; wr += d->disk[i].wr; }
    for (int i = 0; i < d->nnic; i++) { up += d->nic[i].up; down += d->nic[i].down; }
    push(d->h_cpu, d->hn, d->cpu_load);
    push(d->h_gpu, d->hn, d->has_gpu ? d->gpu.load : 0);
    push(d->h_gtemp, d->hn, d->has_gpu ? d->gpu.temp : 0);
    push(d->h_vram, d->hn, d->has_gpu && d->gpu.memtot > 0 ? 100.0f * d->gpu.mem / d->gpu.memtot : 0);
    push(d->h_ram, d->hn, d->ram_total ? 100.0f * d->ram_used / d->ram_total : 0);
    push(d->h_down, d->hn, down);
    push(d->h_up, d->hn, up);
    push(d->h_rd, d->hn, rd);
    push(d->h_wr, d->hn, wr);
    if (d->hn < HIST) d->hn++;

    /* pop-up for devices plugged / unplugged while the PC app is running */
    if (slow) {
    uint32_t top = 0;
    const usbev_t *newest = NULL;
    for (int i = 0; i < d->nev; i++) {
        if (d->ev[i].id > top) top = d->ev[i].id;
        if (d->ev[i].live && d->ev[i].id > g_last_ev && (!newest || d->ev[i].id > newest->id)) newest = &d->ev[i];
    }
    if (newest && !g_fresh) { d->toast = *newest; d->toast_seq++; }
    g_last_ev = top;
    g_fresh = false;
    }

    d->valid = true;
    d->rx_us = esp_timer_get_time();
    xSemaphoreTake(g_lock, portMAX_DELAY);
    memcpy(g_cur, d, sizeof *g_cur);
    g_ver++;
    xSemaphoreGive(g_lock);
}

/* The latest snapshot received from the PC, plus short histories for the graphs. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define HIST      600                   /* at ~33 snapshots/s: the last 18 seconds */
#define MAX_CORES 64
#define MAX_VOL   12
#define MAX_DISK  8
#define MAX_NIC   5
#define MAX_MON   4
#define MAX_TOP   8
#define MAX_USB   40
#define MAX_EV    60

typedef struct { char letter[4], label[28]; float used, total; bool removable; } vol_t;
typedef struct { int num; char model[48], type[24], health[16], letters[16]; int size_gb; float rd, wr; int active; } disk_t;
typedef struct { char name[48], ip[16]; float up, down; int speed; } nic_t;
typedef struct { char res[12]; int hz; } mon_t;
typedef struct { char name[34]; float cpu; int mem, count; } proc_t;
typedef struct { char name[48], kind[16], ids[12]; } usbdev_t;
typedef struct { char kind; uint32_t id; char when[16], name[48], ids[12]; bool live; } usbev_t;

typedef struct {
    bool valid;
    int64_t rx_us;                                  /* when the last snapshot arrived */
    uint32_t slow_seq;                              /* bumps when names, lists etc. were refreshed */

    char host[34], os[64], clock[8], date[12];
    long uptime;
    int procs, nthreads, battery;
    char cpu_name[64], board[64], gpu_name[48], driver[24], bios[48];

    int cpu_load, cpu_mhz, base_mhz, cores, threads, cpu_temp, cpu_power;
    int ncore;
    uint8_t core[MAX_CORES];

    bool has_gpu;
    struct { int load, temp, power, plimit, mem, memtot, clk, mclk, fan, enc, dec; } gpu;

    int ram_used, ram_total, swap_used, swap_total; /* MiB */

    int nvol;  vol_t vol[MAX_VOL];
    int ndisk; disk_t disk[MAX_DISK];
    int nnic;  nic_t nic[MAX_NIC];
    int nmon;  mon_t mon[MAX_MON];
    int ntc;   proc_t topc[MAX_TOP];
    int ntm;   proc_t topm[MAX_TOP];
    int nusb;  usbdev_t usb[MAX_USB];
    int nev;   usbev_t ev[MAX_EV];                  /* newest first */

    int hn;                                         /* samples in the histories (oldest first) */
    float h_cpu[HIST], h_gpu[HIST], h_ram[HIST], h_gtemp[HIST], h_vram[HIST];
    float h_down[HIST], h_up[HIST], h_rd[HIST], h_wr[HIST];

    uint32_t toast_seq;                             /* bumps for every new plug / unplug event */
    usbev_t toast;
} pcdata_t;

void     data_init(void);
void     data_new_connection(void);
void     data_feed(char *text);                     /* one snapshot; the text is modified */
uint32_t data_version(void);
void     data_get(pcdata_t *out);

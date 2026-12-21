#pragma once
#include <stdbool.h>
#include <stdint.h>

/* ---------------- Wi-Fi manager (scan, connect, saved credentials, auto-connect) ---------------- */
typedef struct { char ssid[33]; int8_t rssi; bool secured; uint8_t chan; } nw_ap_t;
typedef enum { NW_IDLE = 0, NW_CONNECTING, NW_CONNECTED, NW_FAILED } nw_state_t;
typedef struct {
    nw_state_t state;
    bool scanning;
    char ssid[33];       /* connected / connecting / saved network */
    char ip[16];
    int  rssi;
    bool saved;
    int  ap_count;
} nw_info_t;

void nw_start(void);
void nw_scan(void);
int  nw_aps(nw_ap_t *out, int max);
void nw_connect(const char *ssid, const char *pass, bool save);
void nw_forget(void);
void nw_cam_busy(bool busy);   /* heavy Wi-Fi traffic ahead: let Wi-Fi take priority over Zigbee */
void nw_info(nw_info_t *i);

/* ---------------- cameras ---------------- */
#define CAM_MAX 8
typedef struct {
    bool used;
    char ip[16];
    char name[24];
    char user[24];
    char pass[40];
} cam_t;
typedef struct { char ip[16]; char info[44]; bool onvif; bool rtsp; } cam_found_t;

void cam_init(void);
int  cam_saved(cam_t *out);                       /* copies CAM_MAX entries, returns count used */
int  cam_add(const char *ip, const char *name);   /* returns slot or -1 */
void cam_set_cred(int slot, const char *user, const char *pass);
void cam_remove(int slot);
void cam_scan(void);                              /* ONVIF WS-Discovery + RTSP/ISAPI port sweep of the local /24 */
bool cam_scanning(void);
int  cam_found(cam_found_t *out, int max);

/* live view: fetches JPEG snapshots (ISAPI etc.), hardware-decodes, scales into the frame buffer rect */
void cam_view_start(int slot, int x, int y, int w, int h);
void cam_view_stop(void);
bool cam_view_active(void);
void cam_view_status(char *buf, int n, float *fps);

/*
 * JC1060F570C (ESP32-S31, 7" 1024x600 RGB) screen receiver.
 *
 * A PC app captures a monitor, downscales it to 1024x600, JPEG-encodes it and pushes the frames over TCP.
 * Here each JPEG is decoded by the hardware JPEG engine straight into one of three LCD frame buffers,
 * which is then flipped onto the panel (triple buffering, zero CPU pixel copies).
 *
 * Wire protocol (TCP port STREAM_TCP_PORT):
 *   PC -> ESP : "SCRN" + u32 LE length + u16 LE y0 + <length> bytes of baseline JPEG, 1024 px wide, drawn at row y0
 *               (y0 multiple of 16, height a multiple of 16, y0 + height <= 608). A frame may cover only part of the screen:
 *               the board keeps every other row of the picture, so the PC can send just the rows that changed.
 *               (length 0 = keep-alive ping, ignored)
 *   ESP -> PC : one byte per frame once it is on screen: 'A' = ok, 'E' = frame rejected / decode error
 *               The PC keeps at most 2 frames in flight, which keeps latency low and the link from queueing up.
 *             also touch state: 'U', count (0..2), u16 LE x1, y1, x2, y2 (10 bytes, panel pixels), sent on every change
 *             (the PC turns that into click / drag / right-click / scroll)
 * UDP discovery (port STREAM_DISC_PORT): PC broadcasts "SCREENSTREAM?", ESP answers "SCREENSTREAM 1024 600 <tcp port>".
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "driver/jpeg_decode.h"
#include "esp_cache.h"
#include "lwip/sockets.h"
#include "stream_config.h"
#include "font9x18.h"

#define LCD_W      1024
#define LCD_H      600
#define DEC_H      608                          /* JPEG engine writes whole 16-row MCU rows */
#define FB_BYTES   ((size_t)LCD_W * DEC_H * 2)
#define NFB        3
#define NBUF       3                            /* JPEG input buffers (receive / decode pipeline) */
#define MAX_FRAME  (384 * 1024)
#define PIN_BL     52
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static const char *TAG = "stream";

/* ============================ display ============================ */
static esp_lcd_panel_handle_t g_panel;
static uint8_t *g_fbp[NFB];        /* frame buffers the panel scans out */
static uint8_t *g_dec;             /* only used when the panel could not take our buffers (copy fallback) */
static size_t g_fb_sz;
static bool g_direct;              /* true: JPEG engine decodes directly into panel frame buffers */
static int g_front;                /* index of the buffer most recently presented */
static volatile uint32_t g_vsync_cnt;
static uint32_t g_vs_last, g_vs_prev;

static bool on_vsync(esp_lcd_panel_handle_t p, const esp_lcd_rgb_panel_event_data_t *e, void *ctx)
{
    g_vsync_cnt++;
    return false;
}

static void bl_set(int pct)
{
    static bool init;
    if (!init) {
        ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_1, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK };
        ledc_timer_config(&t);
        ledc_channel_config_t c = { .gpio_num = PIN_BL, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0 };
        ledc_channel_config(&c);
        init = true;
    }
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, pct * 1023 / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

static void *alloc_fb(size_t *got)
{
    jpeg_decode_memory_alloc_cfg_t mc = { .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER };
    return jpeg_alloc_decoder_mem(FB_BYTES, &mc, got);
}

static esp_err_t lcd_init(void)
{
    esp_lcd_rgb_panel_config_t cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings = {
            .pclk_hz = 34000000, .h_res = LCD_W, .v_res = LCD_H,
            .hsync_pulse_width = 24, .hsync_back_porch = 160, .hsync_front_porch = 136,
            .vsync_pulse_width = 1, .vsync_back_porch = 23, .vsync_front_porch = 11,
            .flags = { .pclk_active_neg = 1 },
        },
        .data_width = 16, .in_color_format = LCD_COLOR_FMT_RGB565, .out_color_format = LCD_COLOR_FMT_RGB565,
        .num_fbs = NFB, .bounce_buffer_size_px = 0,
        .hsync_gpio_num = 44, .vsync_gpio_num = 45, .de_gpio_num = 43, .pclk_gpio_num = 40, .disp_gpio_num = -1,
        .data_gpio_nums = { 36, 37, 38, 39, 46, 7, 35, 48, 49, 50, 51, 4, 5, 0, 1, 6 },
        .flags = { .fb_in_psram = 1 },
    };
    /* preferred: our own decoder-aligned buffers (1024x608) so the JPEG engine can write into them directly */
    void *ufb[NFB] = { 0 };
    bool have = true;
    for (int i = 0; i < NFB; i++) { ufb[i] = alloc_fb(&g_fb_sz); if (!ufb[i]) have = false; }
    esp_err_t e = ESP_FAIL;
    if (have) {
        for (int i = 0; i < NFB; i++) cfg.user_fbs[i] = ufb[i];
        e = esp_lcd_new_rgb_panel(&cfg, &g_panel);
        if (e == ESP_OK) { g_direct = true; for (int i = 0; i < NFB; i++) g_fbp[i] = ufb[i]; }
        else ESP_LOGW(TAG, "panel rejected user frame buffers (%s), using copy fallback", esp_err_to_name(e));
    }
    if (e != ESP_OK) {
        for (int i = 0; i < NFB; i++) { heap_caps_free(ufb[i]); cfg.user_fbs[i] = NULL; }
        e = esp_lcd_new_rgb_panel(&cfg, &g_panel);
        if (e != ESP_OK) return e;
        void *f[NFB] = { 0 };
        esp_lcd_rgb_panel_get_frame_buffer(g_panel, NFB, &f[0], &f[1], &f[2]);
        for (int i = 0; i < NFB; i++) g_fbp[i] = f[i];
        g_dec = alloc_fb(&g_fb_sz);
        if (!g_dec) return ESP_ERR_NO_MEM;
        g_direct = false;
    }
    esp_lcd_rgb_panel_event_callbacks_t cb = { .on_vsync = on_vsync };
    esp_lcd_rgb_panel_register_event_callbacks(g_panel, &cb, NULL);
    esp_lcd_panel_reset(g_panel);
    esp_lcd_panel_init(g_panel);
    for (int i = NFB - 1; i >= 0; i--) {               /* clear all buffers, end up showing buffer 0 */
        memset(g_fbp[i], 0, FB_BYTES);
        esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fbp[i]);
    }
    g_front = 0;
    ESP_LOGI(TAG, "LCD ready: %d frame buffers, %s decode", NFB, g_direct ? "zero-copy" : "copy-fallback");
    return ESP_OK;
}

/* flip the panel to buffer i */
static void present(int i)
{
    g_vs_prev = g_vs_last;
    g_vs_last = g_vsync_cnt;
    esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fbp[i]);
    g_front = i;
}

/* buffer to draw into next; makes sure the panel is no longer scanning it */
static int next_back_buffer(void)
{
    /* With 3 buffers the one we are about to overwrite was taken off the scan-out by the present before last, so one
     * vsync after that present is enough (plus 1 ms for the DMA link switch); waiting for two capped us at the refresh rate. */
    if ((int32_t)(g_vsync_cnt - (g_vs_prev + 1)) < 0) {
        for (int t = 0; t < 200 && (int32_t)(g_vsync_cnt - (g_vs_prev + 1)) < 0; t++) vTaskDelay(1);
        vTaskDelay(1);
    }
    return (g_front + 1) % NFB;
}

static void draw_text(uint16_t *fb, int x, int y, const char *t, uint16_t fg, int sc)
{
    for (; *t; t++, x += FONT_W * sc) {
        int c = (unsigned char)*t; if (c < 32 || c > 126) c = '?';
        const uint16_t *g = &font9x18[(c - 32) * FONT_H];
        for (int r = 0; r < FONT_H; r++) for (int b = 0; b < FONT_W; b++)
            if ((g[r] >> (FONT_W - 1 - b)) & 1)
                for (int dy = 0; dy < sc; dy++) for (int dx = 0; dx < sc; dx++) {
                    int px = x + b * sc + dx, py = y + r * sc + dy;
                    if (px < LCD_W && py < LCD_H) fb[py * LCD_W + px] = fg;
                }
    }
}

/* ============================ network state ============================ */
static volatile bool g_eth_link;
static char g_eth_ip[16], g_wifi_ip[16];
static volatile int g_ui_ver;
static volatile bool g_connected;
static int g_drawn_ver = -1;
static volatile bool g_wifi_auto;        /* reconnect automatically when the AP drops us */
static volatile int g_wifi_fails;        /* disconnect events since the last connect attempt */
static char g_saved_ssid[33], g_saved_pass[65];

static void net_evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) { g_eth_link = true; ESP_LOGI(TAG, "Ethernet link up"); }
        else if (id == ETHERNET_EVENT_DISCONNECTED) { g_eth_link = false; g_eth_ip[0] = 0; ESP_LOGI(TAG, "Ethernet link down (no cable?)"); }
    } else if (base == IP_EVENT) {
        ip_event_got_ip_t *e = data;
        if (id == IP_EVENT_ETH_GOT_IP) { snprintf(g_eth_ip, sizeof g_eth_ip, IPSTR, IP2STR(&e->ip_info.ip)); ESP_LOGI(TAG, "Ethernet IP %s", g_eth_ip); }
        else if (id == IP_EVENT_STA_GOT_IP) { snprintf(g_wifi_ip, sizeof g_wifi_ip, IPSTR, IP2STR(&e->ip_info.ip)); ESP_LOGI(TAG, "Wi-Fi IP %s", g_wifi_ip); }
    } else if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) { if (g_wifi_auto) esp_wifi_connect(); }
        else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            g_wifi_ip[0] = 0; g_wifi_fails++;
            if (g_wifi_auto) esp_wifi_connect();
        }
    }
    g_ui_ver++;
}

static void eth_start(void)
{
    eth_esp32_emac_config_t emac = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac.smi_gpio.mdc_num = 53; emac.smi_gpio.mdio_num = 10;
    emac.interface = EMAC_DATA_INTERFACE_RMII;
    emac.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emac.clock_config.rmii.clock_gpio = 13;
    emac.emac_dataif_gpio.rmii.tx_en_num = 12; emac.emac_dataif_gpio.rmii.txd0_num = 8; emac.emac_dataif_gpio.rmii.txd1_num = 9;
    emac.emac_dataif_gpio.rmii.crs_dv_num = 15; emac.emac_dataif_gpio.rmii.rxd0_num = 19; emac.emac_dataif_gpio.rmii.rxd1_num = 18;
    eth_mac_config_t mc = ETH_MAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac, &mc);
    eth_phy_config_t pc = ETH_PHY_DEFAULT_CONFIG();
    pc.phy_addr = ESP_ETH_PHY_ADDR_AUTO; pc.reset_gpio_num = 17;
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&pc);
    esp_eth_config_t ec = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth = NULL;
    if (!mac || !phy || esp_eth_driver_install(&ec, &eth) != ESP_OK) { ESP_LOGE(TAG, "Ethernet init failed"); return; }
    esp_netif_config_t nc = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *netif = esp_netif_new(&nc);
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, net_evt, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, net_evt, NULL);
    esp_eth_start(eth);
}


/* ---- Wi-Fi credentials (NVS) ---- */
static void creds_load(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) == ESP_OK) {
        size_t n = sizeof g_saved_ssid; if (nvs_get_str(h, "ssid", g_saved_ssid, &n) != ESP_OK) g_saved_ssid[0] = 0;
        n = sizeof g_saved_pass;        if (nvs_get_str(h, "pass", g_saved_pass, &n) != ESP_OK) g_saved_pass[0] = 0;
        nvs_close(h);
    }
    if (!g_saved_ssid[0] && sizeof(WIFI_SSID) > 1) {      /* optional compile-time default */
        strlcpy(g_saved_ssid, WIFI_SSID, sizeof g_saved_ssid);
        strlcpy(g_saved_pass, WIFI_PASSWORD, sizeof g_saved_pass);
    }
}

static void creds_save(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid); nvs_set_str(h, "pass", pass); nvs_commit(h); nvs_close(h);
    }
    strlcpy(g_saved_ssid, ssid, sizeof g_saved_ssid);
    strlcpy(g_saved_pass, pass, sizeof g_saved_pass);
}

static void creds_forget(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_all(h); nvs_commit(h); nvs_close(h); }
    g_saved_ssid[0] = g_saved_pass[0] = 0;
}

static void wifi_apply(const char *ssid, const char *pass)
{
    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, ssid, sizeof wc.sta.ssid);
    strlcpy((char *)wc.sta.password, pass, sizeof wc.sta.password);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
}

/* (re)connect with the saved credentials, if any */
static void wifi_resume(void)
{
    if (!g_saved_ssid[0]) { g_wifi_auto = false; return; }
    wifi_apply(g_saved_ssid, g_saved_pass);
    g_wifi_fails = 0; g_wifi_auto = true;
    esp_wifi_disconnect();
    esp_wifi_connect();
}

static void wifi_start(void)
{
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t c = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&c) != ESP_OK) { ESP_LOGE(TAG, "wifi init failed"); return; }
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, net_evt, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, net_evt, NULL);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_ps(WIFI_PS_NONE);                     /* power save adds tens of ms of latency */
    creds_load();
    if (g_saved_ssid[0]) { wifi_apply(g_saved_ssid, g_saved_pass); g_wifi_auto = true; ESP_LOGI(TAG, "Wi-Fi: using saved network '%s'", g_saved_ssid); }
    else ESP_LOGI(TAG, "Wi-Fi: no saved network (use Wi-Fi setup on the screen)");
    esp_wifi_start();
}

/* ============================ on-screen UI: status screen + Wi-Fi wizard ============================ */
static bool g_dirty[NFB];   /* buffer holds non-black pixels outside the area a stream frame covers */
static uint16_t *g_ui_fb;
static int g_ui_n;

#define C_BG     RGB565(0, 16, 40)
#define C_BAR    RGB565(0, 80, 160)
#define C_BTN    RGB565(30, 70, 130)
#define C_KEY    RGB565(50, 60, 80)
#define C_KEY2   RGB565(80, 90, 120)
#define C_GREEN  RGB565(80, 255, 80)
#define C_YELLOW RGB565(255, 220, 60)
#define C_RED    RGB565(255, 110, 110)
#define C_DIM    RGB565(180, 200, 220)

static void ui_begin(void)
{
    g_ui_n = next_back_buffer();
    g_ui_fb = (uint16_t *)g_fbp[g_ui_n];
    for (int i = 0; i < LCD_W * LCD_H; i++) g_ui_fb[i] = C_BG;
}
static void ui_end(void)
{
    g_dirty[g_ui_n] = true;
    present(g_ui_n);
    g_drawn_ver = g_ui_ver;
}
static void rect(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) g_ui_fb[(y + j) * LCD_W + x + i] = c;
}
static void btn(int x, int y, int w, int h, const char *t, uint16_t bg, uint16_t fg, int sc)
{
    rect(x, y, w, h, bg);
    int tw = strlen(t) * FONT_W * sc;
    draw_text(g_ui_fb, x + (w - tw) / 2, y + (h - FONT_H * sc) / 2, t, fg, sc);
}
static void title_bar(const char *t)
{
    rect(0, 0, LCD_W, 70, C_BAR);
    draw_text(g_ui_fb, 24, 17, t, 0xFFFF, 2);
}
static bool hit(int px, int py, int x, int y, int w, int h) { return px >= x && px < x + w && py >= y && py < y + h; }

typedef enum { UI_STATUS, UI_SCAN, UI_PASS, UI_SSID } ui_mode_t;
typedef struct { char ssid[33]; int rssi; bool open; } ap_t;
static ui_mode_t g_mode = UI_STATUS;
static ap_t g_ap[8];
static int g_nap;
static char g_sel[33], g_pw[65], g_msg[80];
static bool g_msg_bad, g_show;
static int g_layer;                      /* 0 lower, 1 upper, 2 symbols */

/* ---- status screen ---- */
#define SETUP_X 664
#define SETUP_Y 500
#define SETUP_W 340
#define SETUP_H 80

static void draw_waiting(void)
{
    ui_begin();
    title_bar("ESP32-S31 Screen Stream");
    char l[110]; int y = 100;
    snprintf(l, sizeof l, "Ethernet: %s", !g_eth_link ? "no cable" : g_eth_ip[0] ? g_eth_ip : "link up, waiting for DHCP");
    draw_text(g_ui_fb, 40, y, l, g_eth_ip[0] ? C_GREEN : C_YELLOW, 2); y += 46;
    if (g_saved_ssid[0]) snprintf(l, sizeof l, "Wi-Fi %.20s: %s", g_saved_ssid, g_wifi_ip[0] ? g_wifi_ip : "connecting...");
    else snprintf(l, sizeof l, "Wi-Fi: not set up (tap Wi-Fi setup)");
    draw_text(g_ui_fb, 40, y, l, g_wifi_ip[0] ? C_GREEN : C_YELLOW, 2); y += 70;
    draw_text(g_ui_fb, 40, y, g_connected ? "PC connected - waiting for first frame..." : "Waiting for the PC app...", 0xFFFF, 2); y += 56;
    snprintf(l, sizeof l, "TCP port %d   (auto-discovery on UDP %d)", STREAM_TCP_PORT, STREAM_DISC_PORT);
    draw_text(g_ui_fb, 40, y, l, C_DIM, 2); y += 46;
    draw_text(g_ui_fb, 40, y, "On the PC run:  python screen_stream.py", C_DIM, 2);
    if (g_msg[0]) draw_text(g_ui_fb, 40, 520, g_msg, g_msg_bad ? C_RED : C_GREEN, 2);
    btn(SETUP_X, SETUP_Y, SETUP_W, SETUP_H, "Wi-Fi setup", C_BTN, 0xFFFF, 3);
    ui_end();
}

/* ---- network list ---- */
static void draw_scan(void)
{
    ui_begin();
    title_bar("Choose a Wi-Fi network");
    if (g_msg[0]) draw_text(g_ui_fb, 480, 26, g_msg, g_msg_bad ? C_RED : C_GREEN, 1);
    for (int i = 0; i < g_nap; i++) {
        int y = 84 + i * 56;
        rect(12, y, 1000, 52, C_KEY);
        draw_text(g_ui_fb, 28, y + 8, g_ap[i].ssid, 0xFFFF, 2);
        char r[32]; snprintf(r, sizeof r, "%d dBm %s", g_ap[i].rssi, g_ap[i].open ? "open" : "secured");
        draw_text(g_ui_fb, 1000 - (int)strlen(r) * FONT_W * 2, y + 8, r, C_DIM, 2);
    }
    if (!g_nap) draw_text(g_ui_fb, 40, 120, "No networks found. Tap Rescan.", C_YELLOW, 2);
    btn(12, 540, 230, 50, "Rescan", C_BTN, 0xFFFF, 2);
    btn(252, 540, 250, 50, "Hidden net", C_BTN, 0xFFFF, 2);
    if (g_saved_ssid[0]) btn(512, 540, 270, 50, "Forget saved", RGB565(120, 40, 40), 0xFFFF, 2);
    btn(792, 540, 220, 50, "Back", C_BTN, 0xFFFF, 2);
    ui_end();
}

static void do_scan(void)
{
    ui_begin(); title_bar("Scanning for networks...."); ui_end();
    g_wifi_auto = false; esp_wifi_disconnect(); vTaskDelay(pdMS_TO_TICKS(200));
    wifi_ap_record_t recs[20]; uint16_t n = 20;
    g_nap = 0;
    if (esp_wifi_scan_start(NULL, true) == ESP_OK && esp_wifi_scan_get_ap_records(&n, recs) == ESP_OK) {
        for (int i = 0; i < n - 1; i++) for (int j = i + 1; j < n; j++)       /* strongest first */
            if (recs[j].rssi > recs[i].rssi) { wifi_ap_record_t t = recs[i]; recs[i] = recs[j]; recs[j] = t; }
        for (int i = 0; i < n && g_nap < 8; i++) {
            const char *ss = (const char *)recs[i].ssid;
            if (!ss[0]) continue;
            bool dup = false;
            for (int k = 0; k < g_nap; k++) if (!strcmp(g_ap[k].ssid, ss)) dup = true;
            if (dup) continue;
            strlcpy(g_ap[g_nap].ssid, ss, sizeof g_ap[0].ssid);
            g_ap[g_nap].rssi = recs[i].rssi;
            g_ap[g_nap].open = recs[i].authmode == WIFI_AUTH_OPEN;
            g_nap++;
        }
    }
    g_mode = UI_SCAN;
    draw_scan();
}

/* ---- touch keyboard (password / hidden SSID) ---- */
static const char *const KROWS[3][4] = {
    { "1234567890", "qwertyuiop", "asdfghjkl-", "zxcvbnm._," },
    { "1234567890", "QWERTYUIOP", "ASDFGHJKL-", "ZXCVBNM._," },
    { "!@#$%^&*()", "~`=+[]{}|\\", ";:'\"<>/?-_", ").,;:-_/?!" },
};
#define KX0 12
#define KY0 150
#define KPITCH_X 100
#define KPITCH_Y 72

static char *kbd_target(int *maxlen)
{
    if (g_mode == UI_SSID) { *maxlen = 32; return g_sel; }
    *maxlen = 63; return g_pw;
}

static void draw_kbd(void)
{
    int maxlen; char *tgt = kbd_target(&maxlen);
    ui_begin();
    char t[80];
    if (g_mode == UI_SSID) snprintf(t, sizeof t, "Hidden network name");
    else snprintf(t, sizeof t, "Password for %.30s", g_sel);
    title_bar(t);
    rect(12, 80, 690, 60, RGB565(0, 0, 0));
    char shown[66]; int len = strlen(tgt);
    bool plain = g_mode == UI_SSID || g_show;
    for (int i = 0; i < len; i++) shown[i] = plain ? tgt[i] : '*';
    shown[len] = 0;
    const char *vis = len > 36 ? shown + (len - 36) : shown;
    draw_text(g_ui_fb, 22, 93, vis, 0xFFFF, 2);
    int cx = 22 + (int)strlen(vis) * FONT_W * 2;
    rect(cx, 92, 3, 38, C_YELLOW);
    if (g_mode == UI_PASS) btn(712, 80, 90, 60, g_show ? "Hide" : "Show", C_KEY2, 0xFFFF, 2);
    btn(812, 80, 90, 60, "Back", C_KEY2, 0xFFFF, 2);
    btn(912, 80, 100, 60, g_mode == UI_SSID ? "Next" : "OK", RGB565(20, 120, 40), 0xFFFF, 2);
    for (int r = 0; r < 4; r++) for (int c = 0; c < 10; c++) {
        char k[2] = { KROWS[g_layer][r][c], 0 };
        btn(KX0 + c * KPITCH_X, KY0 + r * KPITCH_Y, 96, 66, k, C_KEY, 0xFFFF, 2);
    }
    int y5 = KY0 + 4 * KPITCH_Y;
    btn(12, y5, 196, 66, g_layer == 1 ? "abc" : "ABC", C_KEY2, 0xFFFF, 2);
    btn(212, y5, 196, 66, g_layer == 2 ? "abc" : "#+=", C_KEY2, 0xFFFF, 2);
    btn(412, y5, 396, 66, "space", C_KEY, C_DIM, 2);
    btn(812, y5, 196, 66, "<- del", C_KEY2, 0xFFFF, 2);
    if (g_msg[0]) draw_text(g_ui_fb, 22, 530, g_msg, g_msg_bad ? C_RED : C_GREEN, 2);
    ui_end();
}

static void leave_wizard(void)
{
    g_mode = UI_STATUS;
    wifi_resume();
    g_ui_ver++;
    draw_waiting();
}

static void do_connect(void)
{
    ui_begin();
    title_bar("Connecting...");
    draw_text(g_ui_fb, 40, 120, g_sel, 0xFFFF, 3);
    draw_text(g_ui_fb, 40, 200, "This can take up to 15 seconds", C_DIM, 2);
    ui_end();
    g_wifi_auto = false; esp_wifi_disconnect(); vTaskDelay(pdMS_TO_TICKS(300));
    g_wifi_ip[0] = 0;
    wifi_apply(g_sel, g_pw);
    g_wifi_fails = 0;
    esp_wifi_connect();
    for (int t = 0; t < 150 && !g_wifi_ip[0] && g_wifi_fails < 3; t++) vTaskDelay(pdMS_TO_TICKS(100));
    if (g_wifi_ip[0]) {
        creds_save(g_sel, g_pw);
        snprintf(g_msg, sizeof g_msg, "Saved. Connected to %.24s as %s", g_sel, g_wifi_ip);
        g_msg_bad = false;
        ESP_LOGI(TAG, "Wi-Fi: connected to '%s', credentials saved", g_sel);
        leave_wizard();
    } else {
        esp_wifi_disconnect();
        snprintf(g_msg, sizeof g_msg, "Could not connect - wrong password?");
        g_msg_bad = true;
        ESP_LOGW(TAG, "Wi-Fi: connect to '%s' failed", g_sel);
        g_mode = g_pw[0] || g_mode != UI_SCAN ? UI_PASS : UI_SCAN;
        if (g_mode == UI_PASS) draw_kbd(); else draw_scan();
    }
}

static void tap_kbd(int x, int y)
{
    int maxlen; char *tgt = kbd_target(&maxlen); int len = strlen(tgt);
    if (hit(x, y, 812, 80, 90, 60)) { g_msg[0] = 0; g_mode = UI_SCAN; draw_scan(); return; }
    if (hit(x, y, 912, 80, 100, 60)) {
        g_msg[0] = 0;
        if (g_mode == UI_SSID) { if (g_sel[0]) { g_mode = UI_PASS; g_pw[0] = 0; g_show = false; g_layer = 0; draw_kbd(); } }
        else do_connect();
        return;
    }
    if (g_mode == UI_PASS && hit(x, y, 712, 80, 90, 60)) { g_show = !g_show; draw_kbd(); return; }
    int y5 = KY0 + 4 * KPITCH_Y;
    if (hit(x, y, 12, y5, 196, 66)) { g_layer = g_layer == 1 ? 0 : 1; draw_kbd(); return; }
    if (hit(x, y, 212, y5, 196, 66)) { g_layer = g_layer == 2 ? 0 : 2; draw_kbd(); return; }
    if (hit(x, y, 412, y5, 396, 66)) { if (len < maxlen) { tgt[len] = ' '; tgt[len + 1] = 0; } draw_kbd(); return; }
    if (hit(x, y, 812, y5, 196, 66)) { if (len) tgt[len - 1] = 0; draw_kbd(); return; }
    for (int r = 0; r < 4; r++) for (int c = 0; c < 10; c++)
        if (hit(x, y, KX0 + c * KPITCH_X, KY0 + r * KPITCH_Y, 96, 66)) {
            if (len < maxlen) { tgt[len] = KROWS[g_layer][r][c]; tgt[len + 1] = 0; }
            if (g_layer == 1) g_layer = 0;                  /* one-shot shift */
            g_msg[0] = 0;
            draw_kbd();
            return;
        }
}

/* a finger was lifted at (x,y) while no PC is connected */
static void ui_tap(int x, int y)
{
    switch (g_mode) {
    case UI_STATUS:
        if (hit(x, y, SETUP_X, SETUP_Y, SETUP_W, SETUP_H)) { g_msg[0] = 0; do_scan(); }
        break;
    case UI_SCAN:
        for (int i = 0; i < g_nap; i++) if (hit(x, y, 12, 84 + i * 56, 1000, 52)) {
            strlcpy(g_sel, g_ap[i].ssid, sizeof g_sel); g_pw[0] = 0; g_show = false; g_layer = 0; g_msg[0] = 0;
            if (g_ap[i].open) { g_mode = UI_SCAN; do_connect(); }
            else { g_mode = UI_PASS; draw_kbd(); }
            return;
        }
        if (hit(x, y, 12, 540, 230, 50)) { g_msg[0] = 0; do_scan(); }
        else if (hit(x, y, 252, 540, 250, 50)) { g_sel[0] = 0; g_pw[0] = 0; g_layer = 0; g_msg[0] = 0; g_mode = UI_SSID; draw_kbd(); }
        else if (g_saved_ssid[0] && hit(x, y, 512, 540, 270, 50)) { creds_forget(); snprintf(g_msg, sizeof g_msg, "Saved Wi-Fi removed"); g_msg_bad = false; draw_scan(); }
        else if (hit(x, y, 792, 540, 220, 50)) { g_msg[0] = 0; leave_wizard(); }
        break;
    case UI_PASS:
    case UI_SSID:
        tap_kbd(x, y);
        break;
    }
}

/* ============================ stream receive + decode ============================ */
typedef struct { int idx; uint32_t len; uint32_t session; uint32_t y0; } frame_msg_t;   /* idx -2 = client connected, -1 = disconnected */

static uint8_t *g_in[NBUF];
static QueueHandle_t g_free_q, g_ready_q;
static SemaphoreHandle_t g_fd_lock;
static QueueHandle_t g_tap_q;      /* finger-lift positions while no PC is connected (drives the on-screen UI) */
static volatile int g_cfd = -1;
static volatile uint32_t g_session;
static jpeg_decoder_handle_t g_eng;

static bool recv_all(int fd, uint8_t *p, size_t n)
{
    while (n) {
        int r = recv(fd, p, n, 0);
        if (r <= 0) return false;
        p += r; n -= r;
    }
    return true;
}

static void server_task(void *arg)
{
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(STREAM_TCP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(ls, (struct sockaddr *)&sa, sizeof sa) != 0 || listen(ls, 2) != 0) { ESP_LOGE(TAG, "bind/listen failed"); vTaskDelete(NULL); }
    for (;;) {
        struct sockaddr_in ca; socklen_t cl = sizeof ca;
        int fd = accept(ls, (struct sockaddr *)&ca, &cl);
        if (fd < 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        int idle = 5, intvl = 2, cnt = 3; struct timeval tmo = { .tv_sec = 5 };
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof intvl);
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof cnt);
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tmo, sizeof tmo);
        xSemaphoreTake(g_fd_lock, portMAX_DELAY);
        g_session++; g_cfd = fd;
        xSemaphoreGive(g_fd_lock);
        uint32_t ses = g_session;
        ESP_LOGI(TAG, "PC connected: %s", inet_ntoa(ca.sin_addr));
        frame_msg_t m = { .idx = -2, .session = ses };
        xQueueSend(g_ready_q, &m, portMAX_DELAY);
        for (;;) {
            fd_set rs; FD_ZERO(&rs); FD_SET(fd, &rs); FD_SET(ls, &rs);
            struct timeval tv = { .tv_sec = 1 };
            int sr = select((fd > ls ? fd : ls) + 1, &rs, NULL, NULL, &tv);
            if (sr < 0) break;
            if (sr == 0) continue;
            if (FD_ISSET(ls, &rs)) { ESP_LOGI(TAG, "new client waiting, dropping current one"); break; }
            uint8_t h[10];
            if (!recv_all(fd, h, 10)) break;
            if (memcmp(h, "SCRN", 4)) { ESP_LOGW(TAG, "bad frame header"); break; }
            uint32_t len = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
            if (len == 0) continue;
            if (len > MAX_FRAME) { ESP_LOGW(TAG, "frame too large: %" PRIu32, len); break; }
            int idx;
            while (xQueueReceive(g_free_q, &idx, pdMS_TO_TICKS(1000)) != pdTRUE) { }
            if (!recv_all(fd, g_in[idx], len)) { xQueueSend(g_free_q, &idx, 0); break; }
            m = (frame_msg_t){ .idx = idx, .len = len, .session = ses, .y0 = h[8] | (h[9] << 8) };
            xQueueSend(g_ready_q, &m, portMAX_DELAY);
        }
        xSemaphoreTake(g_fd_lock, portMAX_DELAY);
        close(fd); g_cfd = -1;
        xSemaphoreGive(g_fd_lock);
        ESP_LOGI(TAG, "PC disconnected");
        m = (frame_msg_t){ .idx = -1, .session = ses };
        xQueueSend(g_ready_q, &m, portMAX_DELAY);
    }
}

/* ============================ touch (GT911, polled, 2 points) -> state to the PC ============================ */
static void touch_emit(int n, const int *p)   /* p = x1,y1,x2,y2 */
{
    uint8_t m[10] = { 'U', (uint8_t)n, p[0] & 0xFF, p[0] >> 8, p[1] & 0xFF, p[1] >> 8, p[2] & 0xFF, p[2] >> 8, p[3] & 0xFF, p[3] >> 8 };
    xSemaphoreTake(g_fd_lock, portMAX_DELAY);
    if (g_cfd >= 0) send(g_cfd, m, sizeof m, MSG_DONTWAIT);
    xSemaphoreGive(g_fd_lock);
}

static void touch_task(void *arg)
{
    i2c_master_bus_config_t bc = { .i2c_port = I2C_NUM_0, .sda_io_num = 2, .scl_io_num = 3, .clk_source = I2C_CLK_SRC_DEFAULT,
                                   .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true };
    i2c_master_bus_handle_t bus;
    if (i2c_new_master_bus(&bc, &bus) != ESP_OK) { ESP_LOGE(TAG, "touch: i2c init failed"); vTaskDelete(NULL); }
    uint8_t addr = i2c_master_probe(bus, 0x5D, 50) == ESP_OK ? 0x5D : (i2c_master_probe(bus, 0x14, 50) == ESP_OK ? 0x14 : 0);
    if (!addr) { ESP_LOGE(TAG, "touch: GT911 not found"); vTaskDelete(NULL); }
    i2c_device_config_t dc = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 400000 };
    i2c_master_dev_handle_t dev;
    if (i2c_master_bus_add_device(bus, &dc, &dev) != ESP_OK) vTaskDelete(NULL);
    ESP_LOGI(TAG, "touch: GT911 at 0x%02X", addr);
    int last[5] = { 0 };                    /* n, x1, y1, x2, y2 */
    for (;;) {
        uint8_t reg[2] = { 0x81, 0x4E }, st = 0;
        if (i2c_master_transmit_receive(dev, reg, 2, &st, 1, 100) == ESP_OK && (st & 0x80)) {
            int n = st & 0x0F; if (n > 2) n = 2;
            int cur[5] = { n, 0, 0, 0, 0 };
            if (n > 0) {
                uint8_t r2[2] = { 0x81, 0x4F }, p[16];
                if (i2c_master_transmit_receive(dev, r2, 2, p, 8 * n, 100) == ESP_OK) {
                    for (int i = 0; i < n; i++) {
                        int x = p[i * 8 + 1] | (p[i * 8 + 2] << 8), y = p[i * 8 + 3] | (p[i * 8 + 4] << 8);
                        if (x >= LCD_W) x = LCD_W - 1;
                        if (y >= LCD_H) y = LCD_H - 1;
                        cur[1 + 2 * i] = x; cur[2 + 2 * i] = y;
                    }
                } else cur[0] = last[0];
            }
            if (memcmp(cur, last, sizeof cur)) {
                touch_emit(cur[0], &cur[1]);
                if (cur[0] == 0 && last[0] > 0 && g_tap_q) {         /* finger lifted: tap for the on-screen UI (no PC connected) */
                    xSemaphoreTake(g_fd_lock, portMAX_DELAY);
                    bool nopc = g_cfd < 0;
                    xSemaphoreGive(g_fd_lock);
                    if (nopc) { uint16_t t[2] = { (uint16_t)last[1], (uint16_t)last[2] }; xQueueSend(g_tap_q, t, 0); }
                }
                memcpy(last, cur, sizeof last);
            }
            uint8_t clr[3] = { 0x81, 0x4E, 0 };
            i2c_master_transmit(dev, clr, 3, 100);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static void disc_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(STREAM_DISC_PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(s, (struct sockaddr *)&sa, sizeof sa) != 0) { ESP_LOGE(TAG, "discovery bind failed"); vTaskDelete(NULL); }
    for (;;) {
        char b[64]; struct sockaddr_in from; socklen_t fl = sizeof from;
        int r = recvfrom(s, b, sizeof b - 1, 0, (struct sockaddr *)&from, &fl);
        if (r < 13 || memcmp(b, "SCREENSTREAM?", 13)) continue;
        char reply[48]; int n = snprintf(reply, sizeof reply, "SCREENSTREAM %d %d %d", LCD_W, LCD_H, STREAM_TCP_PORT);
        sendto(s, reply, n, 0, (struct sockaddr *)&from, fl);
    }
}

static int g_dec_err_logged;
/* rows [a,b) of buffer i that do not yet contain the latest picture (because later partial frames went into other buffers) */
static int g_miss_a[NFB], g_miss_b[NFB];
static int g_sess_a, g_sess_b;     /* rows drawn so far this session (outside: black) */

static void miss_add(int i, int a, int b)
{
    if (g_miss_a[i] >= g_miss_b[i]) { g_miss_a[i] = a; g_miss_b[i] = b; return; }
    if (a < g_miss_a[i]) g_miss_a[i] = a;
    if (b > g_miss_b[i]) g_miss_b[i] = b;
}

static bool decode_present(int idx, uint32_t len, uint32_t y0)
{
    jpeg_decode_picture_info_t info;
    if (jpeg_decoder_get_info(g_in[idx], len, &info) != ESP_OK) { ESP_LOGW(TAG, "not a decodable JPEG (%" PRIu32 " bytes)", len); return false; }
    uint32_t h16 = (info.height + 15) & ~15u;
    if (info.width != LCD_W || (y0 & 7) || y0 + h16 > DEC_H) {
        if (g_dec_err_logged++ < 3) ESP_LOGW(TAG, "unsupported frame %ux%u at y0=%u (need %u wide, y0%%8==0, y0+16*ceil(h/16)<=%u)", (unsigned)info.width, (unsigned)info.height, (unsigned)y0, LCD_W, DEC_H);
        return false;
    }
    int n = next_back_buffer();
    if (g_dirty[n]) {                       /* wipe leftovers (waiting screen / other geometry) so the bars are black */
        memset(g_fbp[n], 0, FB_BYTES);
        esp_cache_msync(g_fbp[n], FB_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
        g_dirty[n] = false;
        g_miss_a[n] = g_sess_a; g_miss_b[n] = g_sess_b;     /* black outside what the stream has drawn so far */
    }
    int b0 = y0, b1 = y0 + h16;             /* rows this frame will overwrite */
    /* bring the rest of this buffer up to date from the buffer currently on screen */
    if (g_miss_a[n] < g_miss_b[n] && n != g_front) {
        int a = g_miss_a[n], b = g_miss_b[n];
        int e1 = b < b0 ? b : b0;                        /* [a, min(b,b0)) lies above the band */
        if (e1 > a) memcpy(g_fbp[n] + (size_t)a * LCD_W * 2, g_fbp[g_front] + (size_t)a * LCD_W * 2, (size_t)(e1 - a) * LCD_W * 2);
        int s1 = a > b1 ? a : b1;                        /* [max(a,b1), b) lies below the band */
        if (b > s1) memcpy(g_fbp[n] + (size_t)s1 * LCD_W * 2, g_fbp[g_front] + (size_t)s1 * LCD_W * 2, (size_t)(b - s1) * LCD_W * 2);
    }
    size_t off = (size_t)y0 * LCD_W * 2;
    uint8_t *out = (g_direct ? g_fbp[n] : g_dec) + off;
    jpeg_decode_cfg_t dc = { .output_format = JPEG_DECODE_OUT_FORMAT_RGB565, .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR, .conv_std = JPEG_YUV_RGB_CONV_STD_BT601 };
    uint32_t osz = 0;
    /* output size exactly = the band, so the decoder's cache invalidate does not touch the rows copied above */
    esp_err_t e = jpeg_decoder_process(g_eng, &dc, g_in[idx], len, out, (size_t)h16 * LCD_W * 2, &osz);
    if (e != ESP_OK) { if (g_dec_err_logged++ < 5) ESP_LOGW(TAG, "decode failed: %s", esp_err_to_name(e)); return false; }
    if (!g_direct) {
        int rows = h16; if (y0 + rows > LCD_H) rows = LCD_H - y0;
        memcpy(g_fbp[n] + off, g_dec + off, (size_t)rows * LCD_W * 2);
    }
    g_miss_a[n] = g_miss_b[n] = 0;
    for (int i = 0; i < NFB; i++) if (i != n) miss_add(i, b0, b1);
    if (g_sess_a >= g_sess_b) { g_sess_a = b0; g_sess_b = b1; }
    else { if (b0 < g_sess_a) g_sess_a = b0; if (b1 > g_sess_b) g_sess_b = b1; }
    present(n);
    return true;
}

static void disp_task(void *arg)
{
    bool streaming = false;
    uint32_t frames = 0, bytes = 0, errs = 0; int64_t t0 = esp_timer_get_time(); int64_t dec_us = 0;
    for (;;) {
        frame_msg_t m;
        if (xQueueReceive(g_ready_q, &m, pdMS_TO_TICKS(30)) != pdTRUE) {
            uint16_t tp[2];
            while (xQueueReceive(g_tap_q, tp, 0) == pdTRUE) if (!streaming) ui_tap(tp[0], tp[1]);
            if (!streaming && g_mode == UI_STATUS && g_ui_ver != g_drawn_ver) draw_waiting();
            continue;
        }
        if (m.idx == -2) { g_connected = true; streaming = false; frames = bytes = errs = 0; t0 = esp_timer_get_time(); dec_us = 0; for (int i = 0; i < NFB; i++) g_dirty[i] = true; g_sess_a = g_sess_b = 0; if (g_mode != UI_STATUS) { g_mode = UI_STATUS; wifi_resume(); } draw_waiting(); continue; }
        if (m.idx == -1) { if (m.session == g_session) { g_connected = false; streaming = false; draw_waiting(); } continue; }
        if (m.session != g_session) { xQueueSend(g_free_q, &m.idx, 0); continue; }
        int64_t a = esp_timer_get_time();
        bool ok = decode_present(m.idx, m.len, m.y0);
        dec_us += esp_timer_get_time() - a;
        xQueueSend(g_free_q, &m.idx, 0);
        if (ok) { streaming = true; frames++; bytes += m.len; } else errs++;
        uint8_t ack = ok ? 'A' : 'E';
        xSemaphoreTake(g_fd_lock, portMAX_DELAY);
        if (g_cfd >= 0 && m.session == g_session) send(g_cfd, &ack, 1, MSG_DONTWAIT);
        xSemaphoreGive(g_fd_lock);
        int64_t now = esp_timer_get_time();
        if (now - t0 >= 2000000) {
            double s = (now - t0) / 1e6;
            printf("[stream] %.1f fps  %.0f KB/s  decode+flip avg %.1f ms  errors %" PRIu32 "\n", frames / s, bytes / 1024.0 / s, frames ? dec_us / 1000.0 / (frames + errs) : 0.0, errs);
            frames = bytes = errs = 0; dec_us = 0; t0 = now;
        }
    }
}

void app_main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("\n=== screenstream receiver ===\n");
    nvs_flash_init();
    esp_err_t e = lcd_init();
    if (e != ESP_OK) { printf("LCD init failed: %s\n", esp_err_to_name(e)); return; }
    bl_set(BACKLIGHT_PCT);

    jpeg_decode_engine_cfg_t ec = { .timeout_ms = 1000 };
    if (jpeg_new_decoder_engine(&ec, &g_eng) != ESP_OK) { printf("JPEG engine init failed\n"); return; }
    g_free_q = xQueueCreate(NBUF, sizeof(int));
    g_ready_q = xQueueCreate(NBUF + 4, sizeof(frame_msg_t));
    g_fd_lock = xSemaphoreCreateMutex();
    g_tap_q = xQueueCreate(8, 2 * sizeof(uint16_t));
    for (int i = 0; i < NBUF; i++) {
        size_t al; jpeg_decode_memory_alloc_cfg_t mc = { .buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER };
        g_in[i] = jpeg_alloc_decoder_mem(MAX_FRAME, &mc, &al);
        if (!g_in[i]) { printf("no memory for input buffers\n"); return; }
        xQueueSend(g_free_q, &i, 0);
    }

    esp_netif_init();
    esp_event_loop_create_default();
    eth_start();
    wifi_start();

    draw_waiting();
    xTaskCreate(disp_task, "disp", 12288, NULL, 6, NULL);
    xTaskCreate(server_task, "srv", 6144, NULL, 5, NULL);
    xTaskCreate(touch_task, "touch", 4096, NULL, 5, NULL);
    xTaskCreate(disc_task, "disc", 4096, NULL, 4, NULL);
    printf("ready: tcp %d, udp discovery %d\n", STREAM_TCP_PORT, STREAM_DISC_PORT);
}

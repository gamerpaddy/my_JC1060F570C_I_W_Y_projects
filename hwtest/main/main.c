/*
 * JC1060F570C_I_W_Y (ESP32-S31 N16R16, 7" 1024x600 RGB) hardware test console.
 * Text interface over the USB-Serial/JTAG port. Type "help".
 * Output lines: [PASS] [FAIL] [SKIP] [INFO] <test>: <detail>
 */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include <dirent.h>
#include <sys/stat.h>
#include <ctype.h>
#include "freertos/semphr.h"
#include "driver/jpeg_decode.h"
#include "miniz.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_cdc_acm.h"
#include "font9x18.h"

/* ---------------- board pins (from schematic / vendor board config) ---------------- */
#define PIN_I2C_SDA   2
#define PIN_I2C_SCL   3
#define PIN_I2S_WS    47
#define PIN_I2S_BCLK  54
#define PIN_I2S_MCLK  55      /* wired to codec but unused (codec clocks from SCLK) */
#define PIN_I2S_DOUT  56
#define PIN_I2S_DIN   16
#define PIN_PA        42
#define PIN_BL        52
#define PIN_TOUCH_RST 60      /* strap pin; INT of GT911 is grounded on board, not routed */
#define PIN_BOOT      61
#define PIN_VBAT_ADC  57
#define PIN_UART1_TX  14
#define PIN_UART1_RX  11
#define PIN_UART0_TX  58
#define PIN_UART0_RX  59
#define LCD_W 1024
#define LCD_H 600
#define ADDR_ES8389 0x10
#define ADDR_GT911_A 0x5D
#define ADDR_GT911_B 0x14
#define ADDR_RTC 0x32

static int g_pass, g_fail, g_skip;
static void scr_line(int kind, const char *txt);
static void rep(const char *kind, int *cnt, const char *name, const char *fmt, ...)
{
    char body[200];
    va_list ap; va_start(ap, fmt);
    if (cnt) (*cnt)++;
    vsnprintf(body, sizeof body, fmt, ap);
    va_end(ap);
    printf("[%s] %s: %s\n", kind, name, body);
    char l[260]; snprintf(l, sizeof l, "[%s] %s: %s", kind, name, body);
    scr_line(kind[0], l);
}
#define PASS(name, ...) rep("PASS", &g_pass, name, __VA_ARGS__)
#define FAIL(name, ...) rep("FAIL", &g_fail, name, __VA_ARGS__)
#define SKIP(name, ...) rep("SKIP", &g_skip, name, __VA_ARGS__)
#define INFO(name, ...) rep("INFO", NULL, name, __VA_ARGS__)

static i2c_master_bus_handle_t g_i2c;
static esp_lcd_panel_handle_t g_panel;
static uint16_t *g_fb;
static bool g_bl_init;
static i2s_chan_handle_t g_tx, g_rx;
static bool g_codec_ok;
static bool g_netif_init;

/* ---------------------------- helpers ---------------------------- */
static void msleep(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

static int read_line(char *buf, int max, int timeout_ms)
{
    int n = 0;
    int64_t t0 = esp_timer_get_time();
    while (1) {
        uint8_t c;
        int r = usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(50));
        if (r == 1) {
            if (c == '\r' || c == '\n') {
                if (n > 0) { buf[n] = 0; printf("\n"); return n; }
                continue;
            }
            if ((c == 8 || c == 127) && n > 0) { n--; printf("\b \b"); continue; }
            if (n < max - 1 && c >= 32) { buf[n++] = c; putchar(c); fflush(stdout); }
        } else if (timeout_ms > 0 && (esp_timer_get_time() - t0) / 1000 > timeout_ms) {
            return -1;
        }
    }
}

/* ---------------------------- I2C ---------------------------- */
static esp_err_t i2c_bus_init(void)
{
    if (g_i2c) return ESP_OK;
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    return i2c_new_master_bus(&cfg, &g_i2c);
}

static i2c_master_dev_handle_t i2c_dev(uint8_t addr, uint32_t hz)
{
    i2c_device_config_t d = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = hz };
    i2c_master_dev_handle_t h = NULL;
    if (i2c_master_bus_add_device(g_i2c, &d, &h) != ESP_OK) return NULL;
    return h;
}

static esp_err_t es_wr(i2c_master_dev_handle_t h, uint8_t reg, uint8_t v)
{
    uint8_t b[2] = { reg, v };
    return i2c_master_transmit(h, b, 2, 200);
}
static esp_err_t es_rd(i2c_master_dev_handle_t h, uint8_t reg, uint8_t *v)
{
    return i2c_master_transmit_receive(h, &reg, 1, v, 1, 200);
}
static void es_upd(i2c_master_dev_handle_t h, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t v = 0; es_rd(h, reg, &v); v = (v & ~mask) | (val & mask); es_wr(h, reg, v);
}

static void t_i2c(void)
{
    if (i2c_bus_init() != ESP_OK) { FAIL("i2c.bus", "init failed"); return; }
    char found[200] = ""; int n = 0;
    bool has_es = false, has_gt = false, has_rtc = false;
    for (int a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(g_i2c, a, 50) == ESP_OK) {
            char t[16]; snprintf(t, sizeof t, "0x%02X ", a); strcat(found, t); n++;
            if (a == ADDR_ES8389) has_es = true;
            if (a == ADDR_GT911_A || a == ADDR_GT911_B) has_gt = true;
            if (a == ADDR_RTC) has_rtc = true;
        }
    }
    INFO("i2c.scan", "%d device(s) on I2C0 G2/G3: %s", n, found);
    has_es ? PASS("i2c.es8389", "ack at 0x10") : FAIL("i2c.es8389", "no ack at 0x10");
    has_gt ? PASS("i2c.gt911", "ack at 0x5D/0x14") : FAIL("i2c.gt911", "no ack at 0x5D or 0x14 (touch may need RST pulse, see 'touch')");
    has_rtc ? PASS("i2c.rtc", "ack at 0x32") : FAIL("i2c.rtc", "no ack at 0x32");
}

/* ---------------------------- system info ---------------------------- */
static void t_info(void)
{
    esp_chip_info_t ci; esp_chip_info(&ci);
    INFO("sys.chip", "model=%d rev=%d.%d cores=%d feat=0x%" PRIx32, ci.model, ci.revision / 100, ci.revision % 100, ci.cores, ci.features);
    uint8_t mac[6]; esp_read_mac(mac, ESP_MAC_WIFI_STA);
    INFO("sys.mac", "wifi_sta %02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    uint32_t fsz = 0; esp_flash_get_size(NULL, &fsz);
    fsz == 16u * 1024 * 1024 ? PASS("sys.flash", "%" PRIu32 " MB (N16 ok)", fsz >> 20) : FAIL("sys.flash", "%" PRIu32 " bytes, expected 16MB", fsz);
    uint32_t jid = 0; esp_flash_read_id(NULL, &jid);
    INFO("sys.flash_id", "jedec=0x%06" PRIx32, jid);
    size_t ps = esp_psram_get_size();
    ps >= 15u * 1024 * 1024 ? PASS("sys.psram", "%u KB (R16 ok)", (unsigned)(ps >> 10)) : FAIL("sys.psram", "%u bytes, expected 16MB", (unsigned)ps);
    INFO("sys.heap", "internal free=%u psram free=%u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

static void t_mem(void)
{
    size_t sz = 2 * 1024 * 1024;
    uint32_t *p = heap_caps_malloc(sz, MALLOC_CAP_SPIRAM);
    if (!p) { FAIL("mem.psram", "alloc 2MB failed"); return; }
    size_t n = sz / 4; int bad = 0;
    int64_t t0 = esp_timer_get_time();
    for (size_t i = 0; i < n; i++) p[i] = (uint32_t)(i * 2654435761u);
    int64_t t1 = esp_timer_get_time();
    for (size_t i = 0; i < n; i++) if (p[i] != (uint32_t)(i * 2654435761u)) bad++;
    int64_t t2 = esp_timer_get_time();
    for (size_t i = 0; i < n; i++) p[i] = ~(uint32_t)i;
    for (size_t i = 0; i < n; i++) if (p[i] != ~(uint32_t)i) bad++;
    heap_caps_free(p);
    bad == 0 ? PASS("mem.psram", "2MB pattern r/w ok, write %.1f MB/s read %.1f MB/s", 2.0 * 1e6 / (t1 - t0), 2.0 * 1e6 / (t2 - t1))
             : FAIL("mem.psram", "%d mismatches", bad);
}

/* ---------------------------- backlight ---------------------------- */
static void bl_set(int pct)
{
    if (!g_bl_init) {
        ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_1, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK };
        ledc_timer_config(&t);
        ledc_channel_config_t c = { .gpio_num = PIN_BL, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0 };
        ledc_channel_config(&c);
        g_bl_init = true;
    }
    if (pct < 0) pct = 0; if (pct > 100) pct = 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, pct * 1023 / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

static void t_backlight(void)
{
    for (int p = 0; p <= 100; p += 5) { bl_set(p); msleep(40); }
    for (int p = 100; p >= 20; p -= 5) { bl_set(p); msleep(40); }
    bl_set(80);
    PASS("bl.ledc", "G52 20kHz 10-bit LEDC fade run (visual: backlight ramps up/down, ends 80%%)");
}

/* ---------------------------- LCD ---------------------------- */
static esp_err_t lcd_init(void)
{
    if (g_panel) return ESP_OK;
    esp_lcd_rgb_panel_config_t cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings = {
            .pclk_hz = 34000000, .h_res = LCD_W, .v_res = LCD_H,
            .hsync_pulse_width = 24, .hsync_back_porch = 160, .hsync_front_porch = 136,
            .vsync_pulse_width = 1, .vsync_back_porch = 23, .vsync_front_porch = 11,
            .flags = { .pclk_active_neg = 1 },
        },
        .data_width = 16, .in_color_format = LCD_COLOR_FMT_RGB565, .out_color_format = LCD_COLOR_FMT_RGB565, .num_fbs = 1, .bounce_buffer_size_px = 0,
        .hsync_gpio_num = 44, .vsync_gpio_num = 45, .de_gpio_num = 43, .pclk_gpio_num = 40, .disp_gpio_num = -1,
        .data_gpio_nums = { 36, 37, 38, 39, 46, 7, 35, 48, 49, 50, 51, 4, 5, 0, 1, 6 },
        .flags = { .fb_in_psram = 1 },
    };
    esp_err_t e = esp_lcd_new_rgb_panel(&cfg, &g_panel);
    if (e != ESP_OK) return e;
    esp_lcd_panel_reset(g_panel);
    esp_lcd_panel_init(g_panel);
    void *fb = NULL;
    esp_lcd_rgb_panel_get_frame_buffer(g_panel, 1, &fb);
    g_fb = fb;
    return g_fb ? ESP_OK : ESP_FAIL;
}

#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static void fill(int x0, int y0, int x1, int y1, uint16_t c)
{
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0; if (x1 > LCD_W) x1 = LCD_W; if (y1 > LCD_H) y1 = LCD_H;
    for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) g_fb[y * LCD_W + x] = c;
}
static void lcd_flush(void)
{
    /* write-back cache so DMA sees the data */
    esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fb);
}

static void pattern_bars(void)
{
    static const uint16_t col[8] = { 0xFFFF, RGB565(255, 255, 0), RGB565(0, 255, 255), RGB565(0, 255, 0), RGB565(255, 0, 255), RGB565(255, 0, 0), RGB565(0, 0, 255), 0x0000 };
    for (int i = 0; i < 8; i++) fill(i * LCD_W / 8, 0, (i + 1) * LCD_W / 8, LCD_H, col[i]);
    lcd_flush();
}
static void pattern_ramps(void)
{
    for (int y = 0; y < LCD_H; y++) for (int x = 0; x < LCD_W; x++) {
        int v = x * 255 / (LCD_W - 1); uint16_t c;
        switch (y * 4 / LCD_H) { case 0: c = RGB565(v, 0, 0); break; case 1: c = RGB565(0, v, 0); break; case 2: c = RGB565(0, 0, v); break; default: c = RGB565(v, v, v); }
        g_fb[y * LCD_W + x] = c;
    }
    lcd_flush();
}
static void pattern_grid(void)
{
    fill(0, 0, LCD_W, LCD_H, 0x0000);
    for (int x = 0; x < LCD_W; x += 64) fill(x, 0, x + 1, LCD_H, 0xFFFF);
    for (int y = 0; y < LCD_H; y += 60) fill(0, y, LCD_W, y + 1, 0xFFFF);
    fill(0, 0, LCD_W, 3, RGB565(255, 0, 0)); fill(0, LCD_H - 3, LCD_W, LCD_H, RGB565(0, 255, 0));
    fill(0, 0, 3, LCD_H, RGB565(0, 0, 255)); fill(LCD_W - 3, 0, LCD_W, LCD_H, RGB565(255, 255, 0));
    lcd_flush();
}

static bool g_scr_on;
static int g_scr_y;
static void draw_text(int x, int y, const char *t, uint16_t fg)
{
    for (; *t; t++, x += FONT_W) {
        int c = (unsigned char)*t; if (c < 32 || c > 126) c = '?';
        const uint16_t *g = &font9x18[(c - 32) * FONT_H];
        for (int r = 0; r < FONT_H; r++) for (int b = 0; b < FONT_W; b++)
            if ((g[r] >> (FONT_W - 1 - b)) & 1) { int px = x + b, py = y + r; if (px < LCD_W && py < LCD_H) g_fb[py * LCD_W + px] = fg; }
    }
}
static void scr_begin(const char *title)
{
    if (lcd_init() != ESP_OK) { g_scr_on = false; return; }
    bl_set(80);
    fill(0, 0, LCD_W, LCD_H, RGB565(0, 0, 40));
    fill(0, 0, LCD_W, 26, RGB565(0, 80, 160));
    draw_text(8, 4, title, 0xFFFF);
    g_scr_y = 32; g_scr_on = true; lcd_flush();
}
static void scr_line(int kind, const char *txt)
{
    if (!g_scr_on || !g_fb) return;
    const int step = FONT_H + 2;
    if (g_scr_y + FONT_H > LCD_H) {
        memmove(g_fb + 30 * LCD_W, g_fb + (30 + step) * LCD_W, (size_t)(LCD_H - 30 - step) * LCD_W * 2);
        fill(0, LCD_H - step, LCD_W, LCD_H, RGB565(0, 0, 40));
        g_scr_y -= step;
    }
    uint16_t c = kind == 'P' ? RGB565(80, 255, 80) : kind == 'F' ? RGB565(255, 80, 80) : kind == 'S' ? RGB565(255, 220, 60) : 0xFFFF;
    char b[120]; strncpy(b, txt, sizeof b - 1); b[sizeof b - 1] = 0;
    draw_text(6, g_scr_y, b, c); g_scr_y += step; lcd_flush();
}

static void t_lcd(void)
{
    esp_err_t e = lcd_init();
    if (e != ESP_OK) { FAIL("lcd.init", "esp_lcd RGB panel init: %s", esp_err_to_name(e)); return; }
    PASS("lcd.init", "RGB panel 1024x600 RGB565 pclk=34MHz fb=%p (PSRAM)", (void *)g_fb);
    bl_set(80);
    pattern_bars();  msleep(1500);
    pattern_ramps(); msleep(1500);
    pattern_grid();  msleep(1500);
    fill(0, 0, LCD_W, LCD_H, RGB565(255, 0, 0)); lcd_flush(); msleep(700);
    fill(0, 0, LCD_W, LCD_H, RGB565(0, 255, 0)); lcd_flush(); msleep(700);
    fill(0, 0, LCD_W, LCD_H, RGB565(0, 0, 255)); lcd_flush(); msleep(700);
    pattern_grid();
    PASS("lcd.patterns", "bars, RGB ramps, grid, solid R/G/B drawn (visual check required: order white,yellow,cyan,green,magenta,red,blue,black; solids must be red,green,blue)");
}

/* ---------------------------- touch (GT911) ---------------------------- */
static i2c_master_dev_handle_t g_gt;
static uint8_t g_gt_addr;

static esp_err_t gt_rd(uint16_t reg, uint8_t *buf, size_t n)
{
    uint8_t r[2] = { reg >> 8, reg & 0xFF };
    return i2c_master_transmit_receive(g_gt, r, 2, buf, n, 100);
}
static esp_err_t gt_wr1(uint16_t reg, uint8_t v)
{
    uint8_t b[3] = { reg >> 8, reg & 0xFF, v };
    return i2c_master_transmit(g_gt, b, 3, 100);
}

static bool gt_open(void)
{
    if (g_gt) return true;
    if (i2c_bus_init() != ESP_OK) return false;
    for (int attempt = 0; attempt < 2; attempt++) {
        uint8_t a = 0;
        if (i2c_master_probe(g_i2c, ADDR_GT911_A, 50) == ESP_OK) a = ADDR_GT911_A;
        else if (i2c_master_probe(g_i2c, ADDR_GT911_B, 50) == ESP_OK) a = ADDR_GT911_B;
        if (a) { g_gt_addr = a; g_gt = i2c_dev(a, 100000); return g_gt != NULL; }
        /* not answering: pulse RST on G60 (INT is hard-grounded -> address 0x5D) */
        INFO("touch.reset", "no ack, pulsing RST G60 (INT low => addr 0x5D)");
        gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_TOUCH_RST, .mode = GPIO_MODE_OUTPUT };
        gpio_config(&io);
        gpio_set_level(PIN_TOUCH_RST, 0); msleep(10);
        gpio_set_level(PIN_TOUCH_RST, 1); msleep(60);
    }
    return false;
}

static void t_touch_id(void)
{
    if (!gt_open()) { FAIL("touch.gt911", "no GT911 found at 0x5D/0x14"); return; }
    uint8_t id[4] = { 0 }, cfg[1], res[4] = { 0 };
    gt_rd(0x8140, id, 4); gt_rd(0x8047, cfg, 1); gt_rd(0x8048, res, 4);
    char s[5]; memcpy(s, id, 4); s[4] = 0;
    INFO("touch.id", "addr=0x%02X product='%s' cfg_ver=0x%02X x_max=%d y_max=%d", g_gt_addr, s, cfg[0], res[0] | (res[1] << 8), res[2] | (res[3] << 8));
    (id[0] == '9' && id[1] == '1' && id[2] == '1') ? PASS("touch.gt911", "GT911 detected at 0x%02X", g_gt_addr) : FAIL("touch.gt911", "unexpected product id");
}

static void t_touch(int seconds)
{
    t_touch_id();
    if (!g_gt) return;
    if (lcd_init() == ESP_OK) { bl_set(80); pattern_grid(); fill(0, 0, 120, 40, RGB565(255, 255, 0)); lcd_flush(); }
    printf("touch the screen for %d s (coordinates printed, dot drawn)...\n", seconds);
    int64_t end = esp_timer_get_time() + (int64_t)seconds * 1000000;
    int touches = 0, maxx = 0, maxy = 0, minx = 9999, miny = 9999;
    while (esp_timer_get_time() < end) {
        uint8_t st = 0;
        if (gt_rd(0x814E, &st, 1) == ESP_OK && (st & 0x80)) {
            int n = st & 0x0F;
            if (n > 0 && n <= 5) {
                uint8_t p[40]; gt_rd(0x814F, p, n * 8);
                for (int i = 0; i < n; i++) {
                    int x = p[i * 8 + 1] | (p[i * 8 + 2] << 8), y = p[i * 8 + 3] | (p[i * 8 + 4] << 8);
                    touches++; if (x > maxx) maxx = x; if (y > maxy) maxy = y; if (x < minx) minx = x; if (y < miny) miny = y;
                    printf("  pt%d id=%d x=%d y=%d size=%d\n", i, p[i * 8], x, y, p[i * 8 + 5] | (p[i * 8 + 6] << 8));
                    if (g_fb) { fill(x - 8, y - 8, x + 8, y + 8, RGB565(255, 0, 0)); lcd_flush(); }
                }
            }
            gt_wr1(0x814E, 0);
        }
        msleep(10);
    }
    if (touches) PASS("touch.points", "%d touch samples, x range %d..%d y range %d..%d (panel 1024x600: check corners reach limits)", touches, minx, maxx, miny, maxy);
    else SKIP("touch.points", "no touch input during %d s (touch the screen to test)", seconds);
}

/* ---------------------------- RTC (RX8025T) ---------------------------- */
static uint8_t bcd2d(uint8_t b) { return (b >> 4) * 10 + (b & 15); }
static uint8_t d2bcd(uint8_t d) { return ((d / 10) << 4) | (d % 10); }

static bool rtc_read_time(i2c_master_dev_handle_t h, uint8_t t[7])
{
    uint8_t reg = 0x00;
    return i2c_master_transmit_receive(h, &reg, 1, t, 7, 100) == ESP_OK;
}

static void rtc_print(const char *tag, uint8_t t[7])
{
    INFO("rtc.time", "%s 20%02d-%02d-%02d %02d:%02d:%02d (raw %02X %02X %02X %02X %02X %02X %02X)", tag,
         bcd2d(t[6]), bcd2d(t[5] & 0x1F), bcd2d(t[4] & 0x3F), bcd2d(t[2] & 0x3F), bcd2d(t[1] & 0x7F), bcd2d(t[0] & 0x7F),
         t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
}

static void rtc_set(i2c_master_dev_handle_t h, int Y, int M, int D, int hh, int mm, int ss)
{
    uint8_t b[8] = { 0x00, d2bcd(ss), d2bcd(mm), d2bcd(hh), 0x00, d2bcd(D), d2bcd(M), d2bcd(Y % 100) };
    i2c_master_transmit(h, b, 8, 100);
}

static void t_rtc(int do_set, int Y, int M, int D, int hh, int mm, int ss)
{
    if (i2c_bus_init() != ESP_OK) { FAIL("rtc", "i2c init"); return; }
    i2c_master_dev_handle_t h = i2c_dev(ADDR_RTC, 100000);
    if (!h) { FAIL("rtc", "cannot add device"); return; }
    uint8_t t0[7], t1[7], f[2];
    if (!rtc_read_time(h, t0)) { FAIL("rtc.read", "read of time regs at 0x32 failed"); return; }
    /* flag/control registers: RX8025T layout (plain addr 0x0E/0x0F/0x10) and RX8025 layout (reg<<4) */
    uint8_t r = 0x0E; i2c_master_transmit_receive(h, &r, 1, f, 2, 100);
    INFO("rtc.flags", "plain 0x0E=%02X 0x0F=%02X", f[0], f[1]);
    r = 0xE0; uint8_t g[2] = { 0, 0 }; i2c_master_transmit_receive(h, &r, 1, g, 2, 100);
    INFO("rtc.flags", "reg<<4 (RX8025 style) CTRL1=%02X CTRL2=%02X", g[0], g[1]);
    if (do_set) { rtc_set(h, Y, M, D, hh, mm, ss); msleep(50); rtc_read_time(h, t0); rtc_print("after set:", t0); }
    else rtc_print("now:", t0);
    msleep(2100);
    rtc_read_time(h, t1); rtc_print("+2.1s:", t1);
    int s0 = bcd2d(t0[0] & 0x7F), s1 = bcd2d(t1[0] & 0x7F);
    int d = (s1 - s0 + 60) % 60;
    if (d >= 1 && d <= 3) PASS("rtc.tick", "clock ticking (+%d s in 2.1 s)", d);
    else {
        FAIL("rtc.tick", "seconds did not advance (%d -> %d): oscillator stopped or time invalid; use 'rtcset YYYY MM DD hh mm ss'", s0, s1);
    }
    bool sane = bcd2d(t1[5] & 0x1F) >= 1 && bcd2d(t1[5] & 0x1F) <= 12 && bcd2d(t1[4] & 0x3F) >= 1 && bcd2d(t1[4] & 0x3F) <= 31 && bcd2d(t1[2] & 0x3F) < 24 && bcd2d(t1[1] & 0x7F) < 60;
    sane ? PASS("rtc.valid", "date/time fields valid BCD") : FAIL("rtc.valid", "date/time fields invalid");
    i2c_master_bus_rm_device(h);
}

/* ---------------------------- SD card ---------------------------- */
static void t_sd(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4; slot.cd = SDMMC_SLOT_NO_CD; slot.wp = SDMMC_SLOT_NO_WP;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mc = { .format_if_mount_failed = false, .max_files = 4, .allocation_unit_size = 16 * 1024 };
    sdmmc_card_t *card = NULL;
    esp_err_t e = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mc, &card);
    if (e != ESP_OK) {
        INFO("sd.retry", "4-bit 20MHz failed (%s), retrying 1-bit 400 kHz probing speed", esp_err_to_name(e));
        host = (sdmmc_host_t)SDMMC_HOST_DEFAULT(); host.slot = SDMMC_HOST_SLOT_0; host.max_freq_khz = SDMMC_FREQ_PROBING;
        slot.width = 1;
        e = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mc, &card);
    }
    if (e != ESP_OK) {
        if (e == ESP_ERR_TIMEOUT || e == ESP_ERR_NOT_FOUND || e == ESP_ERR_INVALID_RESPONSE) SKIP("sd.mount", "no card or no response (%s): insert a FAT32 TF card", esp_err_to_name(e));
        else FAIL("sd.mount", "%s (card inserted? FAT32 formatted?)", esp_err_to_name(e));
        return;
    }
    uint64_t cap = (uint64_t)card->csd.capacity * card->csd.sector_size;
    PASS("sd.mount", "name=%s type=%s cap=%llu MB bus=4bit freq=%d kHz", card->cid.name, (card->ocr & (1u << 30)) ? "SDHC/XC" : "SDSC", (unsigned long long)(cap >> 20), card->real_freq_khz);
    {
        int nf = 0, npng = 0, njpg = 0, nmp3 = 0;
        const char *dirs[2] = { "/sdcard", NULL };
        char sub[300] = "";
        for (int pass = 0; pass < 2; pass++) {
            const char *dn = pass == 0 ? "/sdcard" : sub;
            if (pass == 1 && !sub[0]) break;
            DIR *d = opendir(dn); if (!d) continue;
            struct dirent *e;
            while ((e = readdir(d)) && nf < 60) {
                char full[300]; snprintf(full, sizeof full, "%s/%s", dn, e->d_name);
                struct stat st; if (stat(full, &st) != 0) continue;
                if (S_ISDIR(st.st_mode)) { if (pass == 0 && !sub[0] && e->d_name[0] != '.' && strncasecmp(e->d_name, "System", 6)) snprintf(sub, sizeof sub, "%s", full); INFO("sd.dir", "%s/", full + 7); continue; }
                const char *x = strrchr(e->d_name, '.'); char ext[8] = ""; if (x) { for (int i = 0; i < 7 && x[1 + i]; i++) ext[i] = tolower((unsigned char)x[1 + i]); }
                if (!strcmp(ext, "png")) npng++; else if (!strcmp(ext, "jpg") || !strcmp(ext, "jpeg")) njpg++; else if (!strcmp(ext, "mp3")) nmp3++;
                nf++; INFO("sd.file", "%s  %ld KB", full + 7, (long)(st.st_size / 1024));
            }
            closedir(d);
        }
        (void)dirs;
        INFO("sd.media", "png=%d jpg=%d mp3=%d (files seen in root + first subfolder)", npng, njpg, nmp3);
    }
    const char *fn = "/sdcard/hwtest.bin";
    size_t sz = 256 * 1024; uint8_t *buf = heap_caps_malloc(sz, MALLOC_CAP_SPIRAM);
    if (!buf) { FAIL("sd.rw", "no memory"); goto out; }
    for (size_t i = 0; i < sz; i++) buf[i] = (uint8_t)((i * 31) ^ (i >> 8));
    int64_t t0 = esp_timer_get_time();
    FILE *f = fopen(fn, "wb");
    if (!f) { FAIL("sd.rw", "fopen write failed"); heap_caps_free(buf); goto out; }
    size_t wr = fwrite(buf, 1, sz, f); fclose(f);
    int64_t t1 = esp_timer_get_time();
    memset(buf, 0, sz);
    f = fopen(fn, "rb");
    size_t rd = f ? fread(buf, 1, sz, f) : 0; if (f) fclose(f);
    int64_t t2 = esp_timer_get_time();
    int bad = 0; for (size_t i = 0; i < sz; i++) if (buf[i] != (uint8_t)((i * 31) ^ (i >> 8))) bad++;
    remove(fn); heap_caps_free(buf);
    (wr == sz && rd == sz && !bad) ? PASS("sd.rw", "256KB write %.0f KB/s read %.0f KB/s verify ok", 256e6 / (t1 - t0) , 256e6 / (t2 - t1))
                                  : FAIL("sd.rw", "wr=%u rd=%u mismatches=%d", (unsigned)wr, (unsigned)rd, bad);
out:
    esp_vfs_fat_sdcard_unmount("/sdcard", card);
}

/* ---------------------------- audio codec ES8389 ---------------------------- */
static i2c_master_dev_handle_t g_es;

static const uint8_t es_open_seq[][2] = {
    {0xF3,0x00},{0x00,0x7E},{0xF3,0x38},{0x24,0x64},{0x25,0x04},{0x45,0x03},{0x60,0x2A},{0x61,0xC9},{0x62,0x4F},{0x63,0x06},
    {0x6B,0x00},{0x6D,0x16},{0x6E,0xAA},{0x6F,0x66},{0x70,0x99},{0x23,0x00},{0x72,0x10},{0x73,0x10},{0x10,0xC4},{0x01,0x08},
    {0xF1,0x00},{0x12,0x01},{0x13,0x01},{0x14,0x01},{0x15,0x01},{0x16,0x35},{0x17,0x09},{0x18,0x91},{0x19,0x28},{0x1A,0x01},
    {0x1B,0x01},{0x1C,0x11},{0x2A,0x00},{0x20,0x60},{0x40,0x60},{0xF0,0x01},{0x02,0x00},{0x04,0x00},{0x05,0x10},{0x06,0x00},
    {0x07,0xC0},{0x08,0x00},{0x09,0xC0},{0x0A,0x80},{0x0B,0x04},{0x0C,0x01},{0x0D,0x00},{0x0F,0x10},{0x21,0x1F},{0x22,0x7F},
    {0x2F,0xC0},{0x30,0xF4},{0x31,0x00},{0x44,0x00},{0x41,0x7F},{0x42,0x7F},{0x43,0x10},{0x49,0x0F},{0x4C,0xC0},{0x00,0x00},
    {0x03,0xC1},{0x00,0x01},{0x4D,0x00},{0x26,0xBF},{0x27,0xBF},{0x28,0xBF},{0x46,0xBF},{0x47,0xBF},{0x48,0xBE},
};
/* clock row for BCLK=32fs (16b stereo, no dac ref) @48k: regs 04,05,06,07,08,09,0A,0F(m C0),11,21,22,26,30(m C0),41,42,43(m 81),F0(m 73),F1,16,18,19 */
static const uint8_t es_row_48k_r32[21] = {0x00,0x45,0xA4,0xD0,0x10,0xD1,0x80,0x00,0x00,0x1F,0x7F,0xBF,0xC0,0x7F,0x7F,0x00,0x12,0x00,0x35,0x91,0x28};
static const uint8_t es_row_cols[21]    = {0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0F,0x11,0x21,0x22,0x26,0x30,0x41,0x42,0x43,0xF0,0xF1,0x16,0x18,0x19};
static const uint8_t es_row_mask[21]    = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xC0,0xFF,0xFF,0xFF,0xFF,0xC0,0xFF,0xFF,0x81,0x73,0xFF,0xFF,0xFF,0xFF};

static esp_err_t codec_init(void)
{
    if (g_codec_ok) return ESP_OK;
    esp_err_t e = i2c_bus_init(); if (e != ESP_OK) return e;
    if (!g_es) g_es = i2c_dev(ADDR_ES8389, 100000);
    if (!g_es) return ESP_FAIL;
    /* I2S0, ESP is master; codec slave, clocks from SCLK, 48 kHz, 16 bit stereo, BCLK = 32 fs */
    if (!g_tx) {
        i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
        cc.dma_desc_num = 6; cc.dma_frame_num = 240;
        e = i2s_new_channel(&cc, &g_tx, &g_rx); if (e != ESP_OK) return e;
        i2s_std_config_t sc = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
            .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = PIN_I2S_BCLK, .ws = PIN_I2S_WS, .dout = PIN_I2S_DOUT, .din = PIN_I2S_DIN },
        };
        e = i2s_channel_init_std_mode(g_tx, &sc); if (e != ESP_OK) return e;
        e = i2s_channel_init_std_mode(g_rx, &sc); if (e != ESP_OK) return e;
        i2s_channel_enable(g_tx); i2s_channel_enable(g_rx);
    }
    msleep(20);
    uint8_t v;
    if (es_rd(g_es, 0xFD, &v) != ESP_OK) return ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < sizeof es_open_seq / 2; i++) es_wr(g_es, es_open_seq[i][0], es_open_seq[i][1]);
    es_upd(g_es, 0x01, 0x01, 0);      /* slave */
    es_upd(g_es, 0x02, 0xC0, 0x40);   /* clock from SCLK (no MCLK) */
    es_wr(g_es, 0xF0, 0x12);          /* no_dac_ref: right channel = ADCR */
    for (int i = 0; i < 21; i++) {
        if (es_row_mask[i] == 0xFF) es_wr(g_es, es_row_cols[i], es_row_48k_r32[i]);
        else es_upd(g_es, es_row_cols[i], es_row_mask[i], es_row_48k_r32[i]);
    }
    es_upd(g_es, 0x20, 0xE0, 0x60); es_upd(g_es, 0x40, 0xE0, 0x60);   /* 16-bit */
    es_upd(g_es, 0x20, 0x1C, 0x00); es_upd(g_es, 0x40, 0x1C, 0x00);   /* I2S */
    es_upd(g_es, 0x0C, 0xE0, 0x00);
    /* start (bias on) */
    es_wr(g_es, 0x4D, 0x00); es_upd(g_es, 0x69, 0x20, 0x20); es_wr(g_es, 0x61, 0xD9); es_wr(g_es, 0x64, 0x8F);
    es_wr(g_es, 0x10, 0xE4); es_wr(g_es, 0x00, 0x01); es_wr(g_es, 0x03, 0xC3); es_wr(g_es, 0x24, 0x6A); es_wr(g_es, 0x25, 0x0A);
    es_upd(g_es, 0x20, 0x03, 0x00);   /* unmute ADC */
    es_wr(g_es, 0x72, 0x18); es_wr(g_es, 0x73, 0x18);   /* mic PGA: diff input, 18.5 dB */
    gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_PA, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io); gpio_set_level(PIN_PA, 0);
    g_codec_ok = true;
    return ESP_OK;
}

static void t_codec(void)
{
    esp_err_t e = codec_init();
    if (e != ESP_OK) { FAIL("audio.codec", "ES8389 init: %s", esp_err_to_name(e)); return; }
    uint8_t id[3] = { 0 };
    es_rd(g_es, 0xFD, &id[0]); es_rd(g_es, 0xFE, &id[1]); es_rd(g_es, 0xFF, &id[2]);
    INFO("audio.chipid", "regs FD/FE/FF = %02X %02X %02X", id[0], id[1], id[2]);
    uint8_t r10 = 0, r61 = 0, r46 = 0;
    es_rd(g_es, 0x10, &r10); es_rd(g_es, 0x61, &r61); es_rd(g_es, 0x46, &r46);
    PASS("audio.codec", "ES8389 initialised, I2S0 48kHz 16b stereo (reg10=%02X reg61=%02X dacvol=%02X)", r10, r61, r46);
}

static void t_tone(int seconds)
{
    if (codec_init() != ESP_OK) { FAIL("audio.tone", "codec not available"); return; }
    printf("playing 440 Hz / 880 Hz alternating tone for %d s on the speaker (CN1)...\n", seconds);
    gpio_set_level(PIN_PA, 1);
    es_wr(g_es, 0x46, 0xB0); es_wr(g_es, 0x47, 0xB0);
    int16_t buf[480 * 2];
    int64_t end = esp_timer_get_time() + (int64_t)seconds * 1000000;
    double ph = 0; int64_t start = esp_timer_get_time();
    size_t w;
    int errs = 0;
    while (esp_timer_get_time() < end) {
        double f = (((esp_timer_get_time() - start) / 500000) & 1) ? 880.0 : 440.0;
        for (int i = 0; i < 480; i++) {
            int16_t s = (int16_t)(sin(ph) * 9000); ph += 2 * M_PI * f / 48000.0; if (ph > 2 * M_PI) ph -= 2 * M_PI;
            buf[2 * i] = s; buf[2 * i + 1] = s;
        }
        if (i2s_channel_write(g_tx, buf, sizeof buf, &w, 1000) != ESP_OK) errs++;
    }
    gpio_set_level(PIN_PA, 0);
    errs ? FAIL("audio.tone", "%d i2s write errors", errs) : PASS("audio.tone", "tone streamed over I2S and PA(G42) enabled (audible only if a speaker is connected)");
}

static void mic_run(int seconds, bool live)
{
    if (codec_init() != ESP_OK) { FAIL("audio.mic", "codec not available"); return; }
    int16_t buf[480 * 2];
    size_t r;
    int64_t end = esp_timer_get_time() + (int64_t)seconds * 1000000;
    double sL = 0, sR = 0, qL = 0, qR = 0; long cnt = 0; int peakL = 0, peakR = 0; bool dumped = false;
    long win = 0; double wl = 0, wr = 0, wsl = 0, wsr = 0;
    while (esp_timer_get_time() < end) {
        if (i2s_channel_read(g_rx, buf, sizeof buf, &r, 500) != ESP_OK) continue;
        int n = r / 4;
        if (!dumped && n >= 8) { printf("  first samples L/R:"); for (int i = 0; i < 8; i++) printf(" %d/%d", buf[2 * i], buf[2 * i + 1]); printf("\n"); dumped = true; }
        for (int i = 0; i < n; i++) {
            double l = buf[2 * i], rr = buf[2 * i + 1];
            sL += l; sR += rr; qL += l * l; qR += rr * rr; wsl += l; wsr += rr; wl += l * l; wr += rr * rr;
            if (fabs(l) > peakL) peakL = (int)fabs(l);
            if (fabs(rr) > peakR) peakR = (int)fabs(rr);
        }
        cnt += n; win += n;
        if (live && win >= 12000) {
            double ml = wsl / win, mr = wsr / win;
            double al = sqrt(wl / win - ml * ml), ar = sqrt(wr / win - mr * mr);
            int bl = (int)(al / 50), br = (int)(ar / 50); if (bl > 40) bl = 40; if (br > 40) br = 40;
            printf("  L dc=%6.0f ac=%6.0f |%.*s%*s|  R dc=%6.0f ac=%6.0f |%.*s%*s|\n", ml, al, bl, "########################################", 40 - bl, "", mr, ar, br, "########################################", 40 - br, "");
            win = 0; wl = wr = wsl = wsr = 0;
        }
    }
    if (cnt == 0) { FAIL("audio.mic", "no I2S RX data"); return; }
    double mL = sL / cnt, mR = sR / cnt, aL = sqrt(qL / cnt - mL * mL), aR = sqrt(qR / cnt - mR * mR);
    INFO("audio.mic", "samples=%ld L: dc=%.0f ac_rms=%.1f peak=%d  R: dc=%.0f ac_rms=%.1f peak=%d", cnt, mL, aL, peakL, mR, aR, peakR);
    if (peakL == 0 && peakR == 0) FAIL("audio.mic", "all samples zero: codec/mics not delivering data");
    else PASS("audio.mic", "I2S RX data from codec (L=MIC1 ac_rms %.0f, R=MIC2 ac_rms %.0f; speak/tap near mics to see ac level rise)", aL, aR);
}

/* ---------------------------- Ethernet ---------------------------- */
static volatile bool g_eth_link, g_eth_ip;
static uint32_t g_eth_ip_addr;
static void eth_evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == ETH_EVENT) { if (id == ETHERNET_EVENT_CONNECTED) g_eth_link = true; if (id == ETHERNET_EVENT_DISCONNECTED) g_eth_link = false; }
    else if (base == IP_EVENT && id == IP_EVENT_ETH_GOT_IP) { g_eth_ip = true; g_eth_ip_addr = ((ip_event_got_ip_t *)data)->ip_info.ip.addr; }
}
static void net_base_init(void)
{
    if (g_netif_init) return;
    nvs_flash_init(); esp_netif_init(); esp_event_loop_create_default(); g_netif_init = true;
}
static esp_eth_handle_t g_eth_h;
static esp_eth_mac_t *g_eth_mac;
static void t_eth(void)
{
    net_base_init();
    if (g_eth_h) {
        INFO("eth", "already initialised; link=%d ip=%d", g_eth_link, g_eth_ip);
        g_eth_link ? PASS("eth.link", "link up") : SKIP("eth.link", "no link (cable?)");
        if (g_eth_ip) PASS("eth.dhcp", "IP " IPSTR, IP2STR((esp_ip4_addr_t *)&g_eth_ip_addr));
        return;
    }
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
    if (!mac || !phy) { FAIL("eth.init", "MAC/PHY object creation failed"); return; }
    esp_eth_config_t ec = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth = NULL;
    g_eth_mac = mac;
    esp_err_t e = esp_eth_driver_install(&ec, &eth);
    if (e != ESP_OK) { FAIL("eth.init", "driver install: %s (IP101 not answering on MDC G53/MDIO G10, or 50MHz REF_CLK missing on G13)", esp_err_to_name(e)); return; }
    int pa = -1; esp_eth_ioctl(eth, ETH_CMD_G_PHY_ADDR, &pa);
    uint32_t id1 = 0, id2 = 0;
    mac->read_phy_reg(mac, pa, 2, &id1); mac->read_phy_reg(mac, pa, 3, &id2);
    INFO("eth.phy", "addr=%d id=0x%04" PRIx32 " 0x%04" PRIx32, pa, id1, id2);
    PASS("eth.phy", "PHY responds on SMI, EMAC RMII driver installed");
    esp_netif_config_t nc = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *netif = esp_netif_new(&nc);
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, eth_evt, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, eth_evt, NULL);
    g_eth_link = g_eth_ip = false;
    esp_eth_start(eth);
    for (int i = 0; i < 60 && !g_eth_link; i++) msleep(100);
    if (!g_eth_link) { SKIP("eth.link", "no cable/link within 6 s (plug in Ethernet to test link + DHCP)"); }
    else {
        eth_speed_t sp; esp_eth_ioctl(eth, ETH_CMD_G_SPEED, &sp);
        PASS("eth.link", "link up, speed=%s", sp == ETH_SPEED_100M ? "100M" : "10M");
        for (int i = 0; i < 100 && !g_eth_ip; i++) msleep(100);
        g_eth_ip ? PASS("eth.dhcp", "got IP " IPSTR, IP2STR((esp_ip4_addr_t *)&g_eth_ip_addr)) : FAIL("eth.dhcp", "no DHCP lease in 10 s");
    }
    g_eth_h = eth;
}

/* ---------------------------- UARTs / RS485 ---------------------------- */
static void uart_loop(int port, int tx, int rx, const char *tag, bool is485)
{
    uart_config_t c = { .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
    if (uart_driver_install(port, 512, 512, 0, NULL, 0) != ESP_OK) { FAIL(tag, "driver install"); return; }
    uart_param_config(port, &c); uart_set_pin(port, tx, rx, -1, -1);
    uart_flush_input(port);
    const char *msg = "HWTEST-UART-0123456789";
    uart_write_bytes(port, msg, strlen(msg)); uart_wait_tx_done(port, 200);
    char rb[64] = { 0 };
    int n = uart_read_bytes(port, rb, sizeof rb - 1, pdMS_TO_TICKS(300));
    if (n >= (int)strlen(msg) && !strncmp(rb, msg, strlen(msg))) PASS(tag, "loopback echo received (%d bytes)%s", n, is485 ? " (RS485 transceiver echoes own TX)" : "");
    else SKIP(tag, "no echo (%d bytes) - needs %s", n, is485 ? "RS485 bus/device on J4/J5 (or a transceiver that echoes)" : "jumper TX(G58)->RX(G59) on CN2 or a device");
    uart_driver_delete(port);
}
static void t_uart(void)
{
    uart_loop(UART_NUM_1, PIN_UART1_TX, PIN_UART1_RX, "uart1.rs485", true);
    uart_loop(UART_NUM_0, PIN_UART0_TX, PIN_UART0_RX, "uart0.cn2", false);
}

/* ---------------------------- ADC (battery) ---------------------------- */
static void t_adc(void)
{
    adc_unit_t unit; adc_channel_t ch;
    esp_err_t e = adc_oneshot_io_to_channel(PIN_VBAT_ADC, &unit, &ch);
    if (e != ESP_OK) { FAIL("adc.vbat", "G57 has no ADC channel: %s", esp_err_to_name(e)); return; }
    adc_oneshot_unit_handle_t h;
    adc_oneshot_unit_init_cfg_t uc = { .unit_id = unit };
    e = adc_oneshot_new_unit(&uc, &h);
    if (e != ESP_OK) { FAIL("adc.vbat", "unit init: %s", esp_err_to_name(e)); return; }
    adc_oneshot_chan_cfg_t cc = { .atten = ADC_ATTEN_DB_0, .bitwidth = ADC_BITWIDTH_DEFAULT };
    adc_oneshot_config_channel(h, ch, &cc);
    long sum = 0; int mn = 1 << 30, mx = 0, n = 0;
    for (int i = 0; i < 200; i++) { int v; if (adc_oneshot_read(h, ch, &v) == ESP_OK) { sum += v; n++; if (v < mn) mn = v; if (v > mx) mx = v; } }
    adc_oneshot_del_unit(h);
    if (!n) { FAIL("adc.vbat", "no samples"); return; }
    INFO("adc.vbat", "unit=%d ch=%d raw avg=%ld min=%d max=%d (divider 100k/68k: Vbat = Vadc*168/68)", unit + 1, ch, sum / n, mn, mx);
    PASS("adc.vbat", "G57 ADC%d_CH%d readable (raw avg %ld)", unit + 1, ch, sum / n);
}

/* ---------------------------- buttons / GPIO ---------------------------- */
static void t_btn(int seconds)
{
    gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_BOOT, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&io);
    int lvl = gpio_get_level(PIN_BOOT);
    INFO("btn.boot", "BOOT (G61) idle level=%d (expected 1 = released)", lvl);
    if (seconds <= 0) { lvl ? PASS("btn.boot", "released, reads high") : FAIL("btn.boot", "reads low while idle"); return; }
    printf("press the BOOT button within %d s...\n", seconds);
    int64_t end = esp_timer_get_time() + (int64_t)seconds * 1000000; bool pressed = false;
    while (esp_timer_get_time() < end) { if (gpio_get_level(PIN_BOOT) == 0) { pressed = true; break; } msleep(5); }
    pressed ? PASS("btn.boot", "press detected") : SKIP("btn.boot", "no press in %d s", seconds);
}

/* ---------------------------- Wi-Fi (on-chip radio) ---------------------------- */
static void t_wifi(void)
{
    net_base_init();
    static bool inited;
    if (!inited) {
        esp_netif_create_default_wifi_sta();
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t e = esp_wifi_init(&cfg);
        if (e != ESP_OK) { FAIL("wifi.init", "%s", esp_err_to_name(e)); return; }
        esp_wifi_set_mode(WIFI_MODE_STA);
        e = esp_wifi_start();
        if (e != ESP_OK) { FAIL("wifi.start", "%s", esp_err_to_name(e)); return; }
        inited = true;
    }
    esp_err_t e = esp_wifi_scan_start(NULL, true);
    if (e != ESP_OK) { FAIL("wifi.scan", "%s", esp_err_to_name(e)); return; }
    uint16_t n = 0; esp_wifi_scan_get_ap_num(&n);
    wifi_ap_record_t recs[16]; uint16_t m = 16; esp_wifi_scan_get_ap_records(&m, recs);
    for (int i = 0; i < m; i++) INFO("wifi.ap", "ch%-2d rssi=%d %s", recs[i].primary, recs[i].rssi, recs[i].ssid);
    n > 0 ? PASS("wifi.scan", "%u AP(s) found by on-chip radio", n) : FAIL("wifi.scan", "0 APs found (antenna?)");
}

/* ---------------------------- USB OTG device on the HS (UTMI) port ---------------------------- */
static volatile int g_usb_att = -1;   /* -1 none, 1 attached, 0 detached */
static volatile bool g_usb_rx;
static volatile bool g_usb_dtr;
static bool g_usb_inst;
static void usb_evt(tinyusb_event_t *ev, void *arg)
{
    if (ev->id == TINYUSB_EVENT_ATTACHED) g_usb_att = 1;
    else if (ev->id == TINYUSB_EVENT_DETACHED) g_usb_att = 0;
}
static void usb_cdc_cb(int itf, cdcacm_event_t *ev)
{
    if (ev->type == CDC_EVENT_RX) g_usb_rx = true;
    else if (ev->type == CDC_EVENT_LINE_STATE_CHANGED) g_usb_dtr = ev->line_state_changed_data.dtr;
}
static void t_usb(int seconds)
{
    if (!g_usb_inst) {
        tinyusb_config_t tc = TINYUSB_DEFAULT_CONFIG(usb_evt);
        esp_err_t e = tinyusb_driver_install(&tc);
        if (e != ESP_OK) { FAIL("usb.hs", "tinyusb install on HS OTG port: %s", esp_err_to_name(e)); return; }
        tinyusb_config_cdcacm_t cc = { .cdc_port = TINYUSB_CDC_ACM_0, .callback_rx = usb_cdc_cb, .callback_line_state_changed = usb_cdc_cb };
        e = tinyusb_cdcacm_init(&cc);
        if (e != ESP_OK) { FAIL("usb.hs", "cdc init: %s", esp_err_to_name(e)); return; }
        g_usb_inst = true;
        PASS("usb.hs.init", "TinyUSB device stack running on HS OTG (UTMI) port, CDC-ACM, VID 303A default descriptors");
    }
    printf("connect the USB2 (high-speed) Type-C to the PC; waiting up to %d s for the host to enumerate and open the new COM port...\n", seconds);
    int64_t end = esp_timer_get_time() + (int64_t)seconds * 1000000;
    bool mounted = false, opened = false;
    while (esp_timer_get_time() < end) {
        if (!mounted && tud_mounted()) { mounted = true; INFO("usb.hs", "host enumerated the device (mounted), speed=%s", tud_speed_get() == TUSB_SPEED_HIGH ? "HIGH 480M" : tud_speed_get() == TUSB_SPEED_FULL ? "FULL 12M" : "LOW"); }
        if (g_usb_dtr) { opened = true; break; }
        msleep(50);
    }
    if (!mounted) { FAIL("usb.hs", "no host enumeration in %d s (cable on HS port? VBUS present?)", seconds); return; }
    PASS("usb.hs.enum", "enumerated by PC, speed=%s", tud_speed_get() == TUSB_SPEED_HIGH ? "high-speed" : "full-speed");
    if (!opened) { SKIP("usb.hs.cdc", "COM port not opened by the PC within %d s (open the new COM port in a terminal to test data)", seconds); return; }
    const char *msg = "hello from JC1060F570C HS USB\r\n";
    tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, (const uint8_t *)msg, strlen(msg));
    tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0, pdMS_TO_TICKS(200));
    PASS("usb.hs.cdc", "COM port opened by PC and greeting sent; type characters on the PC side to see them echoed");
    end = esp_timer_get_time() + 5000000; int echoed = 0;
    while (esp_timer_get_time() < end) {
        uint8_t b[64]; size_t n = 0;
        if (tinyusb_cdcacm_read(TINYUSB_CDC_ACM_0, b, sizeof b, &n) == ESP_OK && n) {
            tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, b, n); tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0, pdMS_TO_TICKS(100)); echoed += n;
        }
        msleep(20);
    }
    echoed ? PASS("usb.hs.echo", "%d bytes received from PC and echoed back", echoed) : SKIP("usb.hs.echo", "no bytes received from PC in 5 s");
}

/* ---------------------------- command loop ---------------------------- */
static void run_all(void)
{
    g_pass = g_fail = g_skip = 0;
    printf("=== ALL AUTOMATIC TESTS ===\n");
    t_info(); t_mem(); t_i2c(); t_backlight(); if (!g_scr_on) t_lcd(); t_touch_id(); t_rtc(0, 0, 0, 0, 0, 0, 0);
    t_sd(); t_codec(); mic_run(2, false); t_adc(); t_btn(0); t_uart(); t_eth(); t_wifi();
    printf("=== SUMMARY: %d pass, %d fail, %d skip ===\n", g_pass, g_fail, g_skip);
    printf("SUMMARY END\n");
}


/* ---------------------------- touch helpers ---------------------------- */
static void touch_flush(void)
{
    if (!gt_open()) return;
    for (int i = 0; i < 15; i++) { uint8_t st; if (gt_rd(0x814E, &st, 1) == ESP_OK && (st & 0x80)) gt_wr1(0x814E, 0); msleep(10); }
}
/* returns true when a tap (touch followed by release) happened */
static bool touch_wait_tap(int *ox, int *oy, int timeout_ms)
{
    if (!gt_open()) return false;
    int64_t end = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    bool seen = false; int x = 0, y = 0;
    while (esp_timer_get_time() < end) {
        uint8_t st = 0;
        if (gt_rd(0x814E, &st, 1) == ESP_OK && (st & 0x80)) {
            int n = st & 0x0F;
            if (n > 0) { uint8_t p[8]; gt_rd(0x814F, p, 8); x = p[1] | (p[2] << 8); y = p[3] | (p[4] << 8); seen = true; gt_wr1(0x814E, 0); }
            else { gt_wr1(0x814E, 0); if (seen) { if (ox) *ox = x; if (oy) *oy = y; return true; } }
        }
        msleep(10);
    }
    return false;
}

/* ---------------------------- image viewer (PNG + JPG from SD) ---------------------------- */
static uint32_t be32(const uint8_t *p) { return ((uint32_t)p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3]; }

static uint8_t *read_file(const char *path, size_t *len, bool jpeg_in)
{
    FILE *f = fopen(path, "rb"); if (!f) return NULL;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *b;
    if (jpeg_in) { size_t al; jpeg_decode_memory_alloc_cfg_t mc = { .buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER }; b = jpeg_alloc_decoder_mem(n, &mc, &al); }
    else b = heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    if (!b) { fclose(f); return NULL; }
    size_t r = fread(b, 1, n, f); fclose(f);
    if (r != (size_t)n) { heap_caps_free(b); return NULL; }
    *len = n; return b;
}

static uint16_t *png_decode(const uint8_t *d, size_t n, int *ow, int *oh, const char **err)
{
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
    if (n < 40 || memcmp(d, sig, 8)) { *err = "not a PNG"; return NULL; }
    uint32_t w = 0, h = 0; int depth = 0, ct = 0, il = 0, npal = 0; uint8_t pal[256][3] = { 0 };
    uint8_t *idat = heap_caps_malloc(n, MALLOC_CAP_SPIRAM); size_t ilen = 0;
    if (!idat) { *err = "no memory"; return NULL; }
    for (size_t p = 8; p + 12 <= n;) {
        uint32_t len = be32(d + p); const uint8_t *t = d + p + 4, *c = d + p + 8;
        if (p + 12 + len > n) break;
        if (!memcmp(t, "IHDR", 4)) { w = be32(c); h = be32(c + 4); depth = c[8]; ct = c[9]; il = c[12]; }
        else if (!memcmp(t, "PLTE", 4)) { npal = len / 3 > 256 ? 256 : len / 3; for (int i = 0; i < npal; i++) { pal[i][0] = c[3 * i]; pal[i][1] = c[3 * i + 1]; pal[i][2] = c[3 * i + 2]; } }
        else if (!memcmp(t, "IDAT", 4)) { memcpy(idat + ilen, c, len); ilen += len; }
        else if (!memcmp(t, "IEND", 4)) break;
        p += 12 + len;
    }
    uint16_t *out = NULL; uint8_t *raw = NULL;
    int ch = ct == 0 ? 1 : ct == 2 ? 3 : ct == 3 ? 1 : ct == 4 ? 2 : ct == 6 ? 4 : 0;
    if (!w || !h || !ch || il) { *err = il ? "interlaced PNG unsupported" : "bad PNG header"; goto fail; }
    if (!(depth == 8 || depth == 16 || (ct == 3 && (depth == 1 || depth == 2 || depth == 4)))) { *err = "unsupported bit depth"; goto fail; }
    size_t sb = ((size_t)w * ch * depth + 7) / 8; int bpp = (ch * depth + 7) / 8;
    size_t rawsz = (size_t)h * (1 + sb);
    if (rawsz > 14u * 1024 * 1024 || (size_t)w * h * 2 > 8u * 1024 * 1024) { *err = "PNG too large"; goto fail; }
    raw = heap_caps_malloc(rawsz, MALLOC_CAP_SPIRAM); out = heap_caps_malloc((size_t)w * h * 2, MALLOC_CAP_SPIRAM);
    if (!raw || !out) { *err = "no memory"; goto fail; }
    size_t got = tinfl_decompress_mem_to_mem(raw, rawsz, idat, ilen, TINFL_FLAG_PARSE_ZLIB_HEADER);
    if (got != rawsz) { *err = "inflate failed"; goto fail; }
    for (uint32_t y = 0; y < h; y++) {
        uint8_t *ln = raw + y * (1 + sb) + 1; uint8_t ft = ln[-1]; uint8_t *pr = y ? ln - (1 + sb) : NULL;
        for (size_t i = 0; i < sb; i++) {
            int a = i >= (size_t)bpp ? ln[i - bpp] : 0, b = pr ? pr[i] : 0, c = (pr && i >= (size_t)bpp) ? pr[i - bpp] : 0, v = ln[i];
            switch (ft) {
            case 1: v += a; break;
            case 2: v += b; break;
            case 3: v += (a + b) >> 1; break;
            case 4: { int pp = a + b - c, pa = abs(pp - a), pb = abs(pp - b), pc = abs(pp - c); v += (pa <= pb && pa <= pc) ? a : (pb <= pc ? b : c); break; }
            }
            ln[i] = (uint8_t)v;
        }
        for (uint32_t x = 0; x < w; x++) {
            int r, g, b, al = 255; int sbyte = depth == 16 ? 2 : 1;
            if (ct == 3) {
                int idx;
                if (depth == 8) idx = ln[x]; else { int per = 8 / depth; int bits = (ln[x / per] >> (8 - depth * (x % per + 1))) & ((1 << depth) - 1); idx = bits; }
                r = pal[idx][0]; g = pal[idx][1]; b = pal[idx][2];
            } else if (ct == 0 || ct == 4) { const uint8_t *q = ln + x * ch * sbyte; r = g = b = q[0]; if (ct == 4) al = q[sbyte]; }
            else { const uint8_t *q = ln + x * ch * sbyte; r = q[0]; g = q[sbyte]; b = q[2 * sbyte]; if (ct == 6) al = q[3 * sbyte]; }
            if (al != 255) { r = r * al / 255; g = g * al / 255; b = b * al / 255; }
            out[y * w + x] = RGB565(r, g, b);
        }
    }
    heap_caps_free(raw); heap_caps_free(idat);
    *ow = w; *oh = h; return out;
fail:
    heap_caps_free(raw); heap_caps_free(out); heap_caps_free(idat);
    return NULL;
}

static uint16_t *jpg_decode(const uint8_t *d, size_t n, int *ow, int *oh, int *ostride, const char **err)
{
    jpeg_decode_picture_info_t info;
    if (jpeg_decoder_get_info(d, n, &info) != ESP_OK) { *err = "not a decodable JPEG"; return NULL; }
    uint32_t stride = (info.width + 15) & ~15u, rows = (info.height + 15) & ~15u;
    size_t sz = (size_t)stride * rows * 2;
    if (sz > 13u * 1024 * 1024) { *err = "JPEG too large for PSRAM"; return NULL; }
    jpeg_decoder_handle_t eng; jpeg_decode_engine_cfg_t ec = { .timeout_ms = 8000 };
    if (jpeg_new_decoder_engine(&ec, &eng) != ESP_OK) { *err = "decoder engine init failed"; return NULL; }
    jpeg_decode_cfg_t dc = { .output_format = JPEG_DECODE_OUT_FORMAT_RGB565, .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR, .conv_std = JPEG_YUV_RGB_CONV_STD_BT601 };
    jpeg_decode_memory_alloc_cfg_t mc = { .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER };
    size_t al = 0; uint16_t *out = jpeg_alloc_decoder_mem(sz, &mc, &al);
    if (!out) { jpeg_del_decoder_engine(eng); *err = "no memory"; return NULL; }
    uint32_t osz = 0;
    esp_err_t e = jpeg_decoder_process(eng, &dc, d, n, (uint8_t *)out, al, &osz);
    jpeg_del_decoder_engine(eng);
    if (e != ESP_OK) { heap_caps_free(out); *err = esp_err_to_name(e); return NULL; }
    *ow = info.width; *oh = info.height; *ostride = stride; return out;
}

static void blit_fit(const uint16_t *src, int sw, int sh, int stride)
{
    fill(0, 0, LCD_W, LCD_H, 0);
    int dw, dh;
    if ((int64_t)sw * LCD_H > (int64_t)sh * LCD_W) { dw = LCD_W; dh = (int64_t)sh * LCD_W / sw; } else { dh = LCD_H; dw = (int64_t)sw * LCD_H / sh; }
    int ox = (LCD_W - dw) / 2, oy = (LCD_H - dh) / 2;
    static int xmap[LCD_W];
    for (int x = 0; x < dw; x++) xmap[x] = (int64_t)x * sw / dw;
    for (int y = 0; y < dh; y++) {
        const uint16_t *row = src + (size_t)((int64_t)y * sh / dh) * stride; uint16_t *dst = g_fb + (size_t)(oy + y) * LCD_W + ox;
        for (int x = 0; x < dw; x++) dst[x] = row[xmap[x]];
    }
}

static void show_images(void)
{
    if (lcd_init() != ESP_OK) { FAIL("img", "lcd init failed"); return; }
    bool was = g_scr_on; g_scr_on = false;
    sdmmc_host_t host = SDMMC_HOST_DEFAULT(); host.slot = SDMMC_HOST_SLOT_0;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT(); slot.width = 4; slot.cd = SDMMC_SLOT_NO_CD; slot.wp = SDMMC_SLOT_NO_WP; slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mc = { .format_if_mount_failed = false, .max_files = 4, .allocation_unit_size = 16 * 1024 };
    sdmmc_card_t *card = NULL;
    if (esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mc, &card) != ESP_OK) { g_scr_on = was; SKIP("img", "SD card not available"); return; }
    char names[12][96]; int cnt = 0;
    DIR *d = opendir("/sdcard"); struct dirent *e;
    while (d && (e = readdir(d)) && cnt < 12) {
        const char *x = strrchr(e->d_name, '.'); if (!x) continue;
        char ext[6] = ""; for (int i = 0; i < 5 && x[1 + i]; i++) ext[i] = tolower((unsigned char)x[1 + i]);
        if (!strcmp(ext, "png") || !strcmp(ext, "jpg") || !strcmp(ext, "jpeg")) snprintf(names[cnt++], sizeof names[0], "%s", e->d_name);
    }
    if (d) closedir(d);
    if (!cnt) { esp_vfs_fat_sdcard_unmount("/sdcard", card); g_scr_on = was; SKIP("img", "no png/jpg files on card"); return; }
    bl_set(80); touch_flush();
    int shown = 0;
    for (int i = 0; i < cnt; i++) {
        char path[128]; snprintf(path, sizeof path, "/sdcard/%.90s", names[i]);
        const char *x = strrchr(names[i], '.'); bool jpg = tolower((unsigned char)x[1]) == 'j';
        size_t len = 0; uint8_t *buf = read_file(path, &len, jpg);
        int w = 0, h = 0, stride = 0; const char *err = "read failed"; uint16_t *px = NULL;
        int64_t t0 = esp_timer_get_time();
        if (buf) {
            if (jpg) px = jpg_decode(buf, len, &w, &h, &stride, &err); else { px = png_decode(buf, len, &w, &h, &err); stride = w; }
            heap_caps_free(buf);
        }
        int ms = (esp_timer_get_time() - t0) / 1000;
        char cap[160];
        if (px) {
            blit_fit(px, w, h, stride); heap_caps_free(px);
            snprintf(cap, sizeof cap, " %s  %dx%d  decode %d ms  [tap = next]", names[i], w, h, ms);
            PASS("img.decode", "%s %s %dx%d decoded in %d ms", jpg ? "JPEG(hw)" : "PNG(sw)", names[i], w, h, ms); shown++;
        } else {
            fill(0, 0, LCD_W, LCD_H, RGB565(60, 0, 0));
            snprintf(cap, sizeof cap, " %s  FAILED: %s  [tap = next]", names[i], err);
            FAIL("img.decode", "%s: %s", names[i], err);
        }
        fill(0, LCD_H - 24, LCD_W, LCD_H, RGB565(0, 0, 0)); draw_text(4, LCD_H - 22, cap, 0xFFFF); lcd_flush();
        touch_wait_tap(NULL, NULL, 20000);
    }
    esp_vfs_fat_sdcard_unmount("/sdcard", card);
    g_scr_on = was;
    INFO("img", "%d of %d images shown", shown, cnt);
}

/* ---------------------------- touch menu ---------------------------- */
static SemaphoreHandle_t g_busy;
static volatile bool g_menu_redraw = true;
typedef struct { const char *label; void (*fn)(void); bool scr; uint16_t col; } menu_item_t;

static void m_info(void) { t_info(); t_mem(); }
static void m_i2c(void) { t_i2c(); t_touch_id(); }
static void m_touch(void) { t_touch(10); }
static void m_rtc(void) { t_rtc(0, 0, 0, 0, 0, 0, 0); }
static void m_audio(void) { t_codec(); mic_run(2, false); }
static void m_tone(void) { t_tone(3); }
static void m_usb(void) { t_usb(15); }
static void m_misc(void) { t_adc(); t_btn(0); }
static void m_all(void) { run_all(); }
static void m_lcd(void) { t_lcd(); }
static void m_bl(void) { t_backlight(); }

static const menu_item_t g_menu[16] = {
    { "System info", m_info, true, 0 }, { "I2C + chips", m_i2c, true, 0 }, { "LCD patterns", m_lcd, false, 0 }, { "Backlight", m_bl, false, 0 },
    { "Touch test", m_touch, false, 0 }, { "RTC clock", m_rtc, true, 0 }, { "SD card", t_sd, true, 0 }, { "Show images", show_images, false, 0 },
    { "Audio + mics", m_audio, true, 0 }, { "Speaker tone", m_tone, true, 0 }, { "Ethernet", t_eth, true, 0 }, { "WiFi scan", t_wifi, true, 0 },
    { "USB HS device", m_usb, true, 0 }, { "ADC + BOOT btn", m_misc, true, 0 }, { "UART/RS485", t_uart, true, 0 }, { "RUN ALL", m_all, true, 0 },
};
#define MENU_X0 16
#define MENU_Y0 56
#define MENU_BW 238
#define MENU_BH 116
#define MENU_GAP 12

static void menu_btn(int i, bool pressed)
{
    int c = i % 4, r = i / 4; int x = MENU_X0 + c * (MENU_BW + MENU_GAP), y = MENU_Y0 + r * (MENU_BH + MENU_GAP);
    uint16_t bg = pressed ? RGB565(255, 200, 40) : (i == 15 ? RGB565(20, 120, 40) : RGB565(30, 70, 130));
    fill(x, y, x + MENU_BW, y + MENU_BH, bg);
    fill(x, y, x + MENU_BW, y + 3, 0xFFFF); fill(x, y + MENU_BH - 3, x + MENU_BW, y + MENU_BH, RGB565(10, 20, 40));
    int tw = strlen(g_menu[i].label) * FONT_W;
    draw_text(x + (MENU_BW - tw) / 2, y + (MENU_BH - FONT_H) / 2, g_menu[i].label, pressed ? 0 : 0xFFFF);
}
static void menu_draw(void)
{
    fill(0, 0, LCD_W, LCD_H, RGB565(8, 12, 24));
    fill(0, 0, LCD_W, 44, RGB565(0, 80, 160));
    draw_text(12, 13, "JC1060F570C hardware test  -  tap a test (results shown on screen, serial console also works)", 0xFFFF);
    for (int i = 0; i < 16; i++) menu_btn(i, false);
    char st[96]; snprintf(st, sizeof st, "last run: %d pass  %d fail  %d skip", g_pass, g_fail, g_skip);
    draw_text(16, LCD_H - 26, st, RGB565(180, 200, 220));
    lcd_flush();
}
static void menu_run(int i)
{
    g_pass = g_fail = g_skip = 0;
    if (g_menu[i].scr) scr_begin(g_menu[i].label);
    g_menu[i].fn();
    if (g_menu[i].scr && g_fb) {
        char b[96]; snprintf(b, sizeof b, "== done: %d pass, %d fail, %d skip ==  tap anywhere to return", g_pass, g_fail, g_skip);
        scr_line('I', b);
        touch_flush(); touch_wait_tap(NULL, NULL, 120000);
    }
    g_scr_on = false;
    g_menu_redraw = true;
}
static void menu_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(3000));
    for (;;) {
        if (xSemaphoreTake(g_busy, 0) != pdTRUE) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        if (lcd_init() != ESP_OK || !gt_open()) { xSemaphoreGive(g_busy); vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
        if (g_menu_redraw) { bl_set(80); menu_draw(); touch_flush(); g_menu_redraw = false; }
        int x, y;
        if (touch_wait_tap(&x, &y, 300)) {
            for (int i = 0; i < 16; i++) {
                int c = i % 4, r = i / 4, bx = MENU_X0 + c * (MENU_BW + MENU_GAP), by = MENU_Y0 + r * (MENU_BH + MENU_GAP);
                if (x >= bx && x < bx + MENU_BW && y >= by && y < by + MENU_BH) { menu_btn(i, true); lcd_flush(); menu_run(i); break; }
            }
        }
        xSemaphoreGive(g_busy);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void help(void)
{
    printf("commands:\n"
           "  all            run every automatic test\n"
           "  info mem i2c bl lcd touchid sd codec adc btn uart eth wifi rtc\n"
           "  touch [s]      interactive touch test (default 15 s)\n"
           "  tone [s]       play tone on speaker (default 3)\n"
           "  mic [s]        live microphone level meter (default 5)\n"
           "  btnwait [s]    wait for BOOT button press\n"
           "  usb [s]        wait for a USB device on HS port\n"
           "  bl <0-100>     set backlight\n"
           "  lcdfill <r> <g> <b>  fill screen (0-255)\n"
           "  img            show png/jpg from SD card on display\n"
           "  (touch menu runs automatically on the display)\n"
           "  demo           SD list + Ethernet + WiFi scan, shown on display\n"
           "  rtcset Y M D h m s  set RTC time\n"
           "  reboot\n");
}

void app_main(void)
{
    usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb_serial_jtag_driver_install(&uc);
    setvbuf(stdout, NULL, _IONBF, 0);
    esp_log_level_set("*", ESP_LOG_WARN);
    msleep(500);
    printf("\n=== JC1060F570C hwtest ready (type 'help') ===\n");
    g_busy = xSemaphoreCreateMutex();
    xTaskCreate(menu_task, "menu", 24576, NULL, 4, NULL);
    char line[96];
    while (1) {
        printf("> ");
        int n = read_line(line, sizeof line, 0);
        if (n <= 0) continue;
        xSemaphoreTake(g_busy, portMAX_DELAY);
        char *cmd = strtok(line, " "); char *a1 = strtok(NULL, " ");
        int arg = a1 ? atoi(a1) : -1;
        if (!strcmp(cmd, "help")) help();
        else if (!strcmp(cmd, "all")) run_all();
        else if (!strcmp(cmd, "info")) t_info();
        else if (!strcmp(cmd, "mem")) t_mem();
        else if (!strcmp(cmd, "i2c")) t_i2c();
        else if (!strcmp(cmd, "bl")) { if (arg >= 0) { bl_set(arg); INFO("bl", "set %d%%", arg); } else t_backlight(); }
        else if (!strcmp(cmd, "lcd")) t_lcd();
        else if (!strcmp(cmd, "lcdfill")) {
            char *g = strtok(NULL, " "), *b = strtok(NULL, " ");
            if (a1 && g && b && lcd_init() == ESP_OK) { fill(0, 0, LCD_W, LCD_H, RGB565(atoi(a1), atoi(g), atoi(b))); lcd_flush(); bl_set(80); INFO("lcdfill", "done"); } else printf("usage: lcdfill r g b\n");
        }
        else if (!strcmp(cmd, "demo")) {
            g_pass = g_fail = g_skip = 0;
            scr_begin("JC1060F570C: SD / Ethernet / WiFi");
            t_sd(); t_eth(); t_wifi();
            g_scr_on = false;
        }
        else if (!strcmp(cmd, "touchid")) t_touch_id();
        else if (!strcmp(cmd, "touch")) t_touch(arg > 0 ? arg : 15);
        else if (!strcmp(cmd, "sd")) t_sd();
        else if (!strcmp(cmd, "codec")) t_codec();
        else if (!strcmp(cmd, "tone")) t_tone(arg > 0 ? arg : 3);
        else if (!strcmp(cmd, "mic")) mic_run(arg > 0 ? arg : 5, true);
        else if (!strcmp(cmd, "adc")) t_adc();
        else if (!strcmp(cmd, "btn")) t_btn(0);
        else if (!strcmp(cmd, "btnwait")) t_btn(arg > 0 ? arg : 10);
        else if (!strcmp(cmd, "uart")) t_uart();
        else if (!strcmp(cmd, "eth")) t_eth();
        else if (!strcmp(cmd, "wifi")) t_wifi();
        else if (!strcmp(cmd, "usb")) t_usb(arg > 0 ? arg : 10);
        else if (!strcmp(cmd, "rtc")) t_rtc(0, 0, 0, 0, 0, 0, 0);
        else if (!strcmp(cmd, "rtcset")) {
            int v[6] = { 0 }; char *t = a1; int i = 0;
            while (t && i < 6) { v[i++] = atoi(t); t = strtok(NULL, " "); }
            if (i == 6) t_rtc(1, v[0], v[1], v[2], v[3], v[4], v[5]); else printf("usage: rtcset Y M D h m s\n");
        }
        else if (!strcmp(cmd, "reboot")) esp_restart();
        else if (!strcmp(cmd, "img")) show_images();
        else printf("unknown command '%s' (try help)\n", cmd);
        g_menu_redraw = true;
        xSemaphoreGive(g_busy);
    }
}

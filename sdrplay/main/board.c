/* Board support for JC1060F570C: LCD, GT911 touch, ES8389 codec/I2S, speaker amp. Init sequences copied from hwtest. */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "board.h"

static const char *TAG = "board";

#define PIN_I2C_SDA   2
#define PIN_I2C_SCL   3
#define PIN_I2S_WS    47
#define PIN_I2S_BCLK  54
#define PIN_I2S_DOUT  56
#define PIN_I2S_DIN   16
#define PIN_PA        42
#define PIN_BL        52
#define PIN_TOUCH_RST 60
#define ADDR_ES8389   0x10
#define ADDR_GT911_A  0x5D
#define ADDR_GT911_B  0x14

static i2c_master_bus_handle_t g_i2c;
static esp_lcd_panel_handle_t g_panel;
static uint16_t *g_fb;
static i2s_chan_handle_t g_tx, g_rx;
static i2c_master_dev_handle_t g_es, g_gt;

static void msleep(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

/* ------------------------------------------------------------------ I2C */
static i2c_master_dev_handle_t i2c_dev(uint8_t addr, uint32_t hz)
{
    i2c_device_config_t d = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = hz };
    i2c_master_dev_handle_t h = NULL;
    if (i2c_master_bus_add_device(g_i2c, &d, &h) != ESP_OK) return NULL;
    return h;
}

/* ------------------------------------------------------------------ backlight */
void board_backlight(int pct)
{
    static bool init;
    if (!init) {
        ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_1,
                                  .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK };
        ledc_timer_config(&t);
        ledc_channel_config_t c = { .gpio_num = PIN_BL, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1,
                                    .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0 };
        ledc_channel_config(&c);
        init = true;
    }
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, pct * 1023 / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

/* ------------------------------------------------------------------ LCD */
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
        .num_fbs = 1, .bounce_buffer_size_px = 0,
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
    if (!g_fb) return ESP_FAIL;
    memset(g_fb, 0, (size_t)LCD_W * LCD_H * 2);
    esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fb);
    return ESP_OK;
}

uint16_t *board_fb(void) { return g_fb; }

void board_lcd_flush(int y0, int y1)
{
    if (y0 < 0) y0 = 0;
    if (y1 > LCD_H) y1 = LCD_H;
    if (y1 <= y0) return;
    /* source is the frame buffer itself -> the driver only syncs the cache for rows y0..y1 */
    esp_lcd_panel_draw_bitmap(g_panel, 0, y0, LCD_W, y1, g_fb);
}

/* ------------------------------------------------------------------ touch GT911 */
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

static esp_err_t touch_init(void)
{
    for (int attempt = 0; attempt < 2; attempt++) {
        uint8_t a = 0;
        if (i2c_master_probe(g_i2c, ADDR_GT911_A, 50) == ESP_OK) a = ADDR_GT911_A;
        else if (i2c_master_probe(g_i2c, ADDR_GT911_B, 50) == ESP_OK) a = ADDR_GT911_B;
        if (a) {
            g_gt = i2c_dev(a, 100000);
            return g_gt ? ESP_OK : ESP_FAIL;
        }
        /* not answering: pulse RST (INT is hard-grounded -> address 0x5D) */
        gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_TOUCH_RST, .mode = GPIO_MODE_OUTPUT };
        gpio_config(&io);
        gpio_set_level(PIN_TOUCH_RST, 0); msleep(10);
        gpio_set_level(PIN_TOUCH_RST, 1); msleep(60);
    }
    return ESP_ERR_NOT_FOUND;
}

bool board_touch(int *x, int *y)
{
    static bool down;
    static int lx, ly;
    if (g_gt) {
        uint8_t st = 0;
        if (gt_rd(0x814E, &st, 1) == ESP_OK && (st & 0x80)) {
            int n = st & 0x0F;
            if (n > 0 && n <= 5) {
                uint8_t p[8];
                if (gt_rd(0x814F, p, 8) == ESP_OK) {
                    lx = p[1] | (p[2] << 8);
                    ly = p[3] | (p[4] << 8);
                    down = true;
                }
            } else {
                down = false;
            }
            gt_wr1(0x814E, 0);                 /* must be cleared after every read */
        }
    }
    *x = lx; *y = ly;
    return down;
}

/* ------------------------------------------------------------------ audio ES8389 */
static esp_err_t es_wr(uint8_t reg, uint8_t v)
{
    uint8_t b[2] = { reg, v };
    return i2c_master_transmit(g_es, b, 2, 200);
}
static esp_err_t es_rd(uint8_t reg, uint8_t *v)
{
    return i2c_master_transmit_receive(g_es, &reg, 1, v, 1, 200);
}
static void es_upd(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t v = 0; es_rd(reg, &v); v = (v & ~mask) | (val & mask); es_wr(reg, v);
}

static const uint8_t es_open_seq[][2] = {
    {0xF3,0x00},{0x00,0x7E},{0xF3,0x38},{0x24,0x64},{0x25,0x04},{0x45,0x03},{0x60,0x2A},{0x61,0xC9},{0x62,0x4F},{0x63,0x06},
    {0x6B,0x00},{0x6D,0x16},{0x6E,0xAA},{0x6F,0x66},{0x70,0x99},{0x23,0x00},{0x72,0x10},{0x73,0x10},{0x10,0xC4},{0x01,0x08},
    {0xF1,0x00},{0x12,0x01},{0x13,0x01},{0x14,0x01},{0x15,0x01},{0x16,0x35},{0x17,0x09},{0x18,0x91},{0x19,0x28},{0x1A,0x01},
    {0x1B,0x01},{0x1C,0x11},{0x2A,0x00},{0x20,0x60},{0x40,0x60},{0xF0,0x01},{0x02,0x00},{0x04,0x00},{0x05,0x10},{0x06,0x00},
    {0x07,0xC0},{0x08,0x00},{0x09,0xC0},{0x0A,0x80},{0x0B,0x04},{0x0C,0x01},{0x0D,0x00},{0x0F,0x10},{0x21,0x1F},{0x22,0x7F},
    {0x2F,0xC0},{0x30,0xF4},{0x31,0x00},{0x44,0x00},{0x41,0x7F},{0x42,0x7F},{0x43,0x10},{0x49,0x0F},{0x4C,0xC0},{0x00,0x00},
    {0x03,0xC1},{0x00,0x01},{0x4D,0x00},{0x26,0xBF},{0x27,0xBF},{0x28,0xBF},{0x46,0xBF},{0x47,0xBF},{0x48,0xBE},
};
static const uint8_t es_row_48k_r32[21] = {0x00,0x45,0xA4,0xD0,0x10,0xD1,0x80,0x00,0x00,0x1F,0x7F,0xBF,0xC0,0x7F,0x7F,0x00,0x12,0x00,0x35,0x91,0x28};
static const uint8_t es_row_cols[21]    = {0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0F,0x11,0x21,0x22,0x26,0x30,0x41,0x42,0x43,0xF0,0xF1,0x16,0x18,0x19};
static const uint8_t es_row_mask[21]    = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xC0,0xFF,0xFF,0xFF,0xFF,0xC0,0xFF,0xFF,0x81,0x73,0xFF,0xFF,0xFF,0xFF};

static esp_err_t codec_init(void)
{
    g_es = i2c_dev(ADDR_ES8389, 100000);
    if (!g_es) return ESP_FAIL;
    /* I2S0 master, codec slave clocked from SCLK (no MCLK), 48 kHz 16 bit stereo, BCLK = 32 fs */
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 8; cc.dma_frame_num = 480;
    esp_err_t e = i2s_new_channel(&cc, &g_tx, &g_rx);
    if (e != ESP_OK) return e;
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = PIN_I2S_BCLK, .ws = PIN_I2S_WS, .dout = PIN_I2S_DOUT, .din = PIN_I2S_DIN },
    };
    if ((e = i2s_channel_init_std_mode(g_tx, &sc)) != ESP_OK) return e;
    if ((e = i2s_channel_init_std_mode(g_rx, &sc)) != ESP_OK) return e;
    i2s_channel_enable(g_tx);
    i2s_channel_enable(g_rx);
    msleep(20);
    uint8_t v;
    if (es_rd(0xFD, &v) != ESP_OK) return ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < sizeof es_open_seq / 2; i++) es_wr(es_open_seq[i][0], es_open_seq[i][1]);
    es_upd(0x01, 0x01, 0);
    es_upd(0x02, 0xC0, 0x40);
    es_wr(0xF0, 0x12);
    for (int i = 0; i < 21; i++) {
        if (es_row_mask[i] == 0xFF) es_wr(es_row_cols[i], es_row_48k_r32[i]);
        else es_upd(es_row_cols[i], es_row_mask[i], es_row_48k_r32[i]);
    }
    es_upd(0x20, 0xE0, 0x60); es_upd(0x40, 0xE0, 0x60);
    es_upd(0x20, 0x1C, 0x00); es_upd(0x40, 0x1C, 0x00);
    es_upd(0x0C, 0xE0, 0x00);
    es_wr(0x4D, 0x00); es_upd(0x69, 0x20, 0x20); es_wr(0x61, 0xD9); es_wr(0x64, 0x8F);
    es_wr(0x10, 0xE4); es_wr(0x00, 0x01); es_wr(0x03, 0xC3); es_wr(0x24, 0x6A); es_wr(0x25, 0x0A);
    es_upd(0x20, 0x03, 0x00);
    es_wr(0x72, 0x18); es_wr(0x73, 0x18);
    es_wr(0x46, 0xB8); es_wr(0x47, 0xB8);     /* DAC volume (0xBF = 0 dB); the app also scales in software */
    gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_PA, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io);
    gpio_set_level(PIN_PA, 0);
    return ESP_OK;
}

void board_audio_amp(bool on) { gpio_set_level(PIN_PA, on ? 1 : 0); }

esp_err_t board_audio_write(const int16_t *stereo, size_t frames, TickType_t wait)
{
    if (!g_tx) return ESP_ERR_INVALID_STATE;
    size_t w = 0;
    return i2s_channel_write(g_tx, stereo, frames * 4, &w, wait);
}

/* ------------------------------------------------------------------ init */
esp_err_t board_init(void)
{
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    esp_err_t e = i2c_new_master_bus(&bc, &g_i2c);
    if (e != ESP_OK) { ESP_LOGE(TAG, "i2c: %s", esp_err_to_name(e)); return e; }
    if ((e = lcd_init()) != ESP_OK) { ESP_LOGE(TAG, "lcd: %s", esp_err_to_name(e)); return e; }
    board_backlight(80);
    if ((e = touch_init()) != ESP_OK) ESP_LOGW(TAG, "touch: %s", esp_err_to_name(e));
    if ((e = codec_init()) != ESP_OK) ESP_LOGW(TAG, "audio codec: %s", esp_err_to_name(e));
    return ESP_OK;
}

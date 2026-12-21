/* Board support for JC1060F570C: LCD, GT911 touch, Init sequences copied from hwtest. */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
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
static i2c_master_dev_handle_t g_gt;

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
    return ESP_OK;
}

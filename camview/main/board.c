/* Board support for JC1060F570C: LCD, GT911 touch, backlight, SD card. Init sequences copied from hwtest / sdrplay. */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_cache.h"
#include "board.h"

static const char *TAG = "board";

#define PIN_I2C_SDA   2
#define PIN_I2C_SCL   3
#define PIN_BL        52
#define PIN_TOUCH_RST 60
#define ADDR_GT911_A  0x5D
#define ADDR_GT911_B  0x14

static i2c_master_bus_handle_t g_i2c;
static esp_lcd_panel_handle_t g_panel;
static SemaphoreHandle_t g_vsync;

static bool vsync_cb(esp_lcd_panel_handle_t p, const esp_lcd_rgb_panel_event_data_t *e, void *u)
{
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(g_vsync, &hp);
    return hp == pdTRUE;
}
static uint16_t *g_fb[2];
static i2c_master_dev_handle_t g_gt;
static sdmmc_card_t *g_card;

static void msleep(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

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
        .num_fbs = 2, .bounce_buffer_size_px = 0,
        .hsync_gpio_num = 44, .vsync_gpio_num = 45, .de_gpio_num = 43, .pclk_gpio_num = 40, .disp_gpio_num = -1,
        .data_gpio_nums = { 36, 37, 38, 39, 46, 7, 35, 48, 49, 50, 51, 4, 5, 0, 1, 6 },
        .flags = { .fb_in_psram = 1 },
    };
    esp_err_t e = esp_lcd_new_rgb_panel(&cfg, &g_panel);
    if (e != ESP_OK) return e;
    g_vsync = xSemaphoreCreateBinary();
    esp_lcd_rgb_panel_event_callbacks_t cbs = { .on_vsync = vsync_cb };
    esp_lcd_rgb_panel_register_event_callbacks(g_panel, &cbs, NULL);
    esp_lcd_panel_reset(g_panel);
    esp_lcd_panel_init(g_panel);
    void *f0 = NULL, *f1 = NULL;
    esp_lcd_rgb_panel_get_frame_buffer(g_panel, 2, &f0, &f1);
    g_fb[0] = f0; g_fb[1] = f1;
    if (!g_fb[0] || !g_fb[1]) return ESP_FAIL;
    memset(g_fb[0], 0, (size_t)LCD_W * LCD_H * 2);
    memset(g_fb[1], 0, (size_t)LCD_W * LCD_H * 2);
    esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fb[0]);
    return ESP_OK;
}

uint16_t *board_fb(int i) { return g_fb[i & 1]; }

/* cache write-back of rows y0..y1-1 of buffer i (no display change) */
void board_cache_wb(int i, int y0, int y1)
{
    if (y0 < 0) y0 = 0;
    if (y1 > LCD_H) y1 = LCD_H;
    if (y1 <= y0) return;
    esp_cache_msync(g_fb[i & 1] + (size_t)y0 * LCD_W, (size_t)(y1 - y0) * LCD_W * 2, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
}

/* show buffer i at the next vsync (blocks until the panel switched) */
void board_flip(int i)
{
    xSemaphoreTake(g_vsync, 0);
    esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fb[i & 1]);
}

/* call before writing into the buffer that was displayed until the flip */
void board_flip_wait(void)
{
    /* the switch is asynchronous (DMA link is re-pointed at the end of the running frame): after the next vsync the old
     * buffer is no longer being scanned, so it is safe to draw into it */
    xSemaphoreTake(g_vsync, pdMS_TO_TICKS(100));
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
            i2c_device_config_t d = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = a, .scl_speed_hz = 100000 };
            if (i2c_master_bus_add_device(g_i2c, &d, &g_gt) != ESP_OK) return ESP_FAIL;
            return ESP_OK;
        }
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

/* ------------------------------------------------------------------ SD card */
esp_err_t board_sd_mount(void)
{
    if (g_card) return ESP_OK;
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;       /* 40 MHz if the card supports high speed */
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4; slot.cd = SDMMC_SLOT_NO_CD; slot.wp = SDMMC_SLOT_NO_WP;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mc = { .format_if_mount_failed = false, .max_files = 4, .allocation_unit_size = 16 * 1024 };
    esp_err_t e = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mc, &g_card);
    if (e != ESP_OK) {
        host = (sdmmc_host_t)SDMMC_HOST_DEFAULT();
        host.slot = SDMMC_HOST_SLOT_0;
        host.max_freq_khz = SDMMC_FREQ_PROBING;
        slot.width = 1;
        g_card = NULL;
        e = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mc, &g_card);
    }
    if (e != ESP_OK) g_card = NULL;
    return e;
}

void board_sd_info(char *out, size_t n)
{
    if (!g_card) { snprintf(out, n, "not mounted"); return; }
    snprintf(out, n, "width %d, max %d kHz, real %d kHz, %llu MB, ddr %d", (g_card->host.flags & SDMMC_HOST_FLAG_4BIT) ? 4 : 1,
             (int)g_card->max_freq_khz, (int)g_card->real_freq_khz, ((unsigned long long)g_card->csd.capacity * g_card->csd.sector_size) >> 20,
             (g_card->is_ddr) ? 1 : 0);
}

void board_sd_unmount(void)
{
    if (g_card) {
        esp_vfs_fat_sdcard_unmount("/sdcard", g_card);
        g_card = NULL;
    }
}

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

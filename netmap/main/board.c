/* Init sequences copied from hwtest / zigsocket (hardware-verified). */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_intr_alloc.h"
#include "esp_timer.h"
#include "hal/lcd_ll.h"
#include "soc/interrupts.h"
#include "board.h"

static const char *TAG = "board";

#define PIN_I2C_SDA   2
#define PIN_I2C_SCL   3
#define PIN_BL        52
#define PIN_TOUCH_RST 60
#define PIN_BOOT      61
#define PCLK_RUN      40000000             /* 47 Hz; the panel's nominal 51.2 MHz starves the frame buffer DMA */
#define PCLK_SAFE     34000000             /* vendor setting: 40 Hz */

static i2c_master_bus_handle_t g_i2c;
static i2c_master_dev_handle_t g_gt;
static esp_lcd_panel_handle_t g_panel;
#define NFB 3                          /* drawing never has to wait for the panel to release the previous frame */
static uint16_t *g_fb[NFB];
static int g_back = 1;
static volatile uint32_t g_vsync;
static uint32_t g_flip_vsync, g_prev_flip_vsync;

static volatile uint32_t g_underruns;

/* The panel stays shifted sideways for good after the DMA once failed to deliver in time, and the driver cannot
 * recover by itself on this chip. So: notice it (this handler shares the interrupt and runs before the driver's). */
static void on_underrun(void *arg) { g_underruns++; }

uint32_t board_underruns(void) { return g_underruns; }

void board_set_pclk(uint32_t hz) { esp_lcd_rgb_panel_set_pclk(g_panel, hz); }

/* ... and then start the panel's transfer again from the top of a frame */
void board_check_sync(void)
{
    static uint32_t seen;
    static int64_t last;
    uint32_t u = g_underruns;
    if (u == seen || esp_timer_get_time() - last < 100000) return;
    seen = u;
    last = esp_timer_get_time();
    uint32_t v = g_vsync;
    for (int t = 0; t < 50 && g_vsync == v; t++) vTaskDelay(1);
    esp_lcd_panel_init(g_panel);
}

static bool on_vsync(esp_lcd_panel_handle_t p, const esp_lcd_rgb_panel_event_data_t *e, void *ctx)
{
    g_vsync++;
    return false;
}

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
            .pclk_hz = PCLK_RUN, .h_res = LCD_W, .v_res = LCD_H,
            .hsync_pulse_width = 24, .hsync_back_porch = 160, .hsync_front_porch = 136,
            .vsync_pulse_width = 1, .vsync_back_porch = 23, .vsync_front_porch = 11,
            .flags = { .pclk_active_neg = 1 },
        },
        .data_width = 16, .in_color_format = LCD_COLOR_FMT_RGB565, .out_color_format = LCD_COLOR_FMT_RGB565,
        .num_fbs = NFB, .bounce_buffer_size_px = 0, .dma_burst_size = 64,
        .hsync_gpio_num = 44, .vsync_gpio_num = 45, .de_gpio_num = 43, .pclk_gpio_num = 40, .disp_gpio_num = -1,
        .data_gpio_nums = { 36, 37, 38, 39, 46, 7, 35, 48, 49, 50, 51, 4, 5, 0, 1, 6 },
        .flags = { .fb_in_psram = 1 },
    };
    esp_err_t e = esp_lcd_new_rgb_panel(&cfg, &g_panel);
    if (e != ESP_OK) return e;
    esp_lcd_rgb_panel_event_callbacks_t cb = { .on_vsync = on_vsync };
    esp_lcd_rgb_panel_register_event_callbacks(g_panel, &cb, NULL);
    esp_lcd_panel_reset(g_panel);
    esp_lcd_panel_init(g_panel);
    intr_handle_t ih;
    esp_intr_alloc_intrstatus(ETS_LCD_CAM_INTR_SOURCE, ESP_INTR_FLAG_SHARED | ESP_INTR_FLAG_LOWMED,
                              (uint32_t)lcd_ll_get_interrupt_status_reg(&LCD_CAM), LCD_LL_EVENT_UNDERRUN, on_underrun, NULL, &ih);
    void *f[NFB] = { 0 };
    esp_lcd_rgb_panel_get_frame_buffer(g_panel, NFB, &f[0], &f[1], &f[2]);
    for (int i = NFB - 1; i >= 0; i--) {
        g_fb[i] = f[i];
        if (!g_fb[i]) return ESP_FAIL;
        memset(g_fb[i], 0, (size_t)LCD_W * LCD_H * 2);
        esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fb[i]);
    }
    return ESP_OK;
}

uint16_t *board_back(void)
{
    /* the next buffer left the screen with the flip before last: one vsync after that flip it is free */
    if ((int32_t)(g_vsync - (g_prev_flip_vsync + 1)) < 0) {
        for (int t = 0; t < 100 && (int32_t)(g_vsync - (g_prev_flip_vsync + 1)) < 0; t++) vTaskDelay(1);
        vTaskDelay(1);
    }
    return g_fb[g_back];
}

const uint16_t *board_front(void) { return g_fb[(g_back + NFB - 1) % NFB]; }

int board_back_index(void) { return g_back; }

/* BOOT button: switch to the vendor's slower panel clock and back */
void board_poll_button(void)
{
    static bool down, slow;
    bool now = !gpio_get_level(PIN_BOOT);
    if (now && !down) {
        slow = !slow;
        esp_lcd_rgb_panel_set_pclk(g_panel, slow ? PCLK_SAFE : PCLK_RUN);
        ESP_LOGW(TAG, "panel %s Hz", slow ? "40" : "47");
    }
    down = now;
}

void board_flip(void)
{
    while (g_vsync == g_flip_vsync) vTaskDelay(1);      /* at most one new picture per refresh */
    g_prev_flip_vsync = g_flip_vsync;
    g_flip_vsync = g_vsync;
    esp_lcd_panel_draw_bitmap(g_panel, 0, 0, LCD_W, LCD_H, g_fb[g_back]);
    g_back = (g_back + 1) % NFB;
}

/* ---- touch GT911 ---- */
static esp_err_t gt_rd(uint16_t reg, uint8_t *buf, size_t n)
{
    uint8_t r[2] = { reg >> 8, reg & 0xFF };
    return i2c_master_transmit_receive(g_gt, r, 2, buf, n, 100);
}

static esp_err_t touch_init(void)
{
    for (int attempt = 0; attempt < 2; attempt++) {
        uint8_t a = 0;
        if (i2c_master_probe(g_i2c, 0x5D, 50) == ESP_OK) a = 0x5D;
        else if (i2c_master_probe(g_i2c, 0x14, 50) == ESP_OK) a = 0x14;
        if (a) {
            i2c_device_config_t d = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = a, .scl_speed_hz = 400000 };
            return i2c_master_bus_add_device(g_i2c, &d, &g_gt);
        }
        gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_TOUCH_RST, .mode = GPIO_MODE_OUTPUT };
        gpio_config(&io);
        gpio_set_level(PIN_TOUCH_RST, 0); vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(PIN_TOUCH_RST, 1); vTaskDelay(pdMS_TO_TICKS(60));
    }
    return ESP_ERR_NOT_FOUND;
}

int board_touch(int *x, int *y, int *x2, int *y2)
{
    static int n, ax, ay, bx, by;
    if (g_gt) {
        uint8_t st = 0;
        if (gt_rd(0x814E, &st, 1) == ESP_OK && (st & 0x80)) {
            int k = st & 0x0F;
            if (k > 5) k = 0;
            uint8_t p[16];
            if (!k) n = 0;
            else if (gt_rd(0x814F, p, k > 1 ? 16 : 8) == ESP_OK) {     /* 8 bytes per finger */
                n = k > 1 ? 2 : 1;
                ax = p[1] | (p[2] << 8);
                ay = p[3] | (p[4] << 8);
                if (k > 1) { bx = p[9] | (p[10] << 8); by = p[11] | (p[12] << 8); }
            }
            uint8_t clr[3] = { 0x81, 0x4E, 0 };         /* must be cleared after every read */
            i2c_master_transmit(g_gt, clr, 3, 100);
        }
    }
    *x = ax; *y = ay; *x2 = bx; *y2 = by;
    return n;
}

esp_err_t board_init(void)
{
    gpio_config_t btn = { .pin_bit_mask = 1ULL << PIN_BOOT, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&btn);
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    esp_err_t e = i2c_new_master_bus(&bc, &g_i2c);
    if (e != ESP_OK) { ESP_LOGE(TAG, "i2c: %s", esp_err_to_name(e)); return e; }
    if ((e = lcd_init()) != ESP_OK) { ESP_LOGE(TAG, "lcd: %s", esp_err_to_name(e)); return e; }
    if ((e = touch_init()) != ESP_OK) ESP_LOGW(TAG, "touch: %s", esp_err_to_name(e));
    return ESP_OK;
}

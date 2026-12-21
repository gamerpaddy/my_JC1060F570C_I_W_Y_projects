#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "board.h"
#include "render.h"
#include "save.h"
#include "uvc_host.h"

static const char *TAG = "save";
static char iobuf[16384];                 /* shared by the (sequential) TIFF and BMP writers */
static char status[48] = "";
static volatile bool busy;
static TaskHandle_t task;

const char *save_status(void) { return status; }

static void le16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void le32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static esp_err_t write_tiff(const char *path, const uint16_t *raw, int w, int h)
{
    FILE *f = fopen(path, "wb");
    if (!f) return ESP_FAIL;
    setvbuf(f, iobuf, _IOFBF, sizeof iobuf);
    uint8_t hd[8 + 2 + 9 * 12 + 4] = {0};
    hd[0] = 'I'; hd[1] = 'I'; le16(hd + 2, 42); le32(hd + 4, 8);
    le16(hd + 8, 9);
    const uint32_t data_off = sizeof hd, bytes = (uint32_t)w * h * 2;
    const struct { uint16_t tag, type; uint32_t val; } e[9] = {
        { 256, 3, (uint32_t)w }, { 257, 3, (uint32_t)h }, { 258, 3, 16 }, { 259, 3, 1 }, { 262, 3, 1 },
        { 273, 4, data_off }, { 277, 3, 1 }, { 278, 3, (uint32_t)h }, { 279, 4, bytes },
    };
    for (int i = 0; i < 9; i++) {
        uint8_t *p = hd + 10 + i * 12;
        le16(p, e[i].tag); le16(p + 2, e[i].type); le32(p + 4, 1); le32(p + 8, e[i].val);
    }
    fwrite(hd, 1, sizeof hd, f);
    uint16_t row[FRAME_MAX_W];
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) row[x] = raw[(size_t)y * w + x] & 0x3FFF;
        fwrite(row, 2, w, f);
    }
    fclose(f);
    return ESP_OK;
}

static esp_err_t write_bmp(const char *path, const uint16_t *raw, const uint16_t *lut, int w, int h)
{
    FILE *f = fopen(path, "wb");
    if (!f) return ESP_FAIL;
    setvbuf(f, iobuf, _IOFBF, sizeof iobuf);
    const int stride = (w * 3 + 3) & ~3;
    uint8_t hd[54] = {0};
    hd[0] = 'B'; hd[1] = 'M';
    le32(hd + 2, 54 + stride * h); le32(hd + 10, 54); le32(hd + 14, 40);
    le32(hd + 18, w); le32(hd + 22, h); le16(hd + 26, 1); le16(hd + 28, 24); le32(hd + 34, stride * h);
    fwrite(hd, 1, 54, f);
    uint8_t row[FRAME_MAX_W * 3 + 4];
    for (int y = h - 1; y >= 0; y--) {
        const uint16_t *p = raw + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            uint16_t c = lut[p[x] & 0x3FFF];
            uint8_t r = (c >> 8) & 0xF8, g = (c >> 3) & 0xFC, b = (c << 3) & 0xF8;
            row[x * 3] = b | (b >> 5); row[x * 3 + 1] = g | (g >> 6); row[x * 3 + 2] = r | (r >> 5);
        }
        fwrite(row, 1, stride, f);
    }
    fclose(f);
    return ESP_OK;
}

static void save_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        busy = true;
        snprintf(status, sizeof status, "saving...");
        if (!render_snapshot_acquire(5000)) { snprintf(status, sizeof status, "save: no frame"); busy = false; continue; }
        const uint16_t *raw, *lut;
        int w, h;
        render_snapshot_get(&raw, &lut, &w, &h);
        if (board_sd_mount() != ESP_OK) {
            snprintf(status, sizeof status, "save: no SD card");
        } else {
            static int n = 1;
            char p1[40], p2[40];
            struct stat st;
            do { snprintf(p1, sizeof p1, "/sdcard/TH%04d.TIF", n); n++; } while (stat(p1, &st) == 0 && n < 9999);
            snprintf(p2, sizeof p2, "/sdcard/TH%04d.BMP", n - 1);
            esp_err_t e1 = write_tiff(p1, raw, w, h);
            esp_err_t e2 = write_bmp(p2, raw, lut, w, h);
            if (e1 == ESP_OK && e2 == ESP_OK) snprintf(status, sizeof status, "saved TH%04d .TIF/.BMP", n - 1);
            else snprintf(status, sizeof status, "save: write failed");
            ESP_LOGI(TAG, "%s", status);
        }
        render_snapshot_release();
        busy = false;
    }
}

void save_request(void)
{
    if (!busy && task) xTaskNotifyGive(task);
}

void save_init(void)
{
    xTaskCreatePinnedToCore(save_task, "save", 6144, NULL, 3, &task, 0);
}

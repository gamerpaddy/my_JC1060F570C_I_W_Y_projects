#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "nvs.h"
#include "ui.h"
#include "view.h"
#include "cap.h"
#include "fritz.h"
#include "prefs.h"

enum { ID_SETUP = 1, ID_PANEL_CLOSE, ID_RENAME, ID_HIDE, ID_CAPTURE, ID_VIEW, ID_CHIP = 100 };

typedef struct { int16_t x, y, w, h; int id; } hot_t;
static hot_t s_hot[96];
static int s_nhot;
static bool s_setup;
static bool s_redraw = true;                    /* setup page needs repainting */
static int s_bright = 80;
static uint32_t s_hidden;                       /* protocol types switched off */
static uint32_t s_ver = 1, s_drawn[3];          /* overlays: version shown in each frame buffer */
static host_t *s_hosts;
static cap_stats_t s_stats;
static net_status_t s_net;
static fz_status_t s_fz;
static float s_fps;
static int s_flying;
static volatile bool s_shot, s_demo_req = -1;
static QueueHandle_t s_cmds;
typedef struct { int16_t a, b; uint8_t kind; } cmd_t;
enum { CMD_TAP, CMD_DRAG, CMD_DEMO, CMD_ZOOM, CMD_SEL, CMD_VIEW };

/* ---- shared widgets ---- */
void ui_hot(int x, int y, int w, int h, int id)
{
    if (s_nhot < (int)(sizeof s_hot / sizeof s_hot[0])) s_hot[s_nhot++] = (hot_t){ x, y, w, h, id };
}

void ui_button(int x, int y, int w, int h, const char *label, uint16_t bg, int id)
{
    gfx_round(x, y, w, h, 8, bg);
    const font_t *f = h >= 56 ? &F_L : &F_M;
    if (gfx_text_w(f, label) > w - 8) f = &F_M;
    if (h < 40) f = &F_S;
    gfx_text_c(x + w / 2, y + (h - f->line_h) / 2, f, label, C_TEXT);
    ui_hot(x, y, w, h, id);
}

void ui_card(int x, int y, int w, int h, const char *title, uint16_t accent)
{
    gfx_round(x, y, w, h, 12, C_CARD);
    if (title) {
        gfx_round(x + 12, y + 13, 5, 20, 2, accent);
        gfx_text_fit(x + 26, y + 8, w - 40, &F_M, title, C_TEXT);
    }
}

static const char *rate(char *b, size_t n, float bytes)
{
    float bits = bytes * 8;
    if (bits >= 1e6f) snprintf(b, n, "%.1f Mbit/s", bits / 1e6f);
    else if (bits >= 1e3f) snprintf(b, n, "%.0f kbit/s", bits / 1e3f);
    else snprintf(b, n, "%.0f bit/s", bits);
    return b;
}

/* which picture was used last */
static void view_save(void)
{
    nvs_handle_t h;
    if (nvs_open("netmap", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "view", view_mode());
    nvs_commit(h);
    nvs_close(h);
}

static void view_load(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("netmap", NVS_READONLY, &h) != ESP_OK) return;
    nvs_get_u8(h, "view", &v);
    nvs_close(h);
    view_set_mode(v);
}

/* ---- overlays of the map ---- */
static void draw_top(void)
{
    char l[140], r[32];
    gfx_fill(0, 0, LCD_W, VIEW_TOP, C_BAR);
    ui_button(8, 5, 140, 34, VIEW_NAME[view_mode()], C_BTN_ON, ID_VIEW);
    gfx_text(134, 11, &F_S, ">", C_TEXT);
    int x = 166;
    bool live = s_fz.state == FZ_LIVE;
    bool online = net_netif() != NULL;
    gfx_round(x, 16, 12, 12, 6, live ? C_GREEN : online ? C_AMBER : C_RED);
    bool off = s_fz.has_pass && !s_fz.on;
    if (live) strlcpy(l, "Live - slows your internet", sizeof l);
    else if (!online) strlcpy(l, "No network - open Setup", sizeof l);
    else if (s_fz.state == FZ_NOPASS) strlcpy(l, "Broadcasts only - enter router password in Setup", sizeof l);
    else if (off) strlcpy(l, "Capture off - full internet speed", sizeof l);
    else snprintf(l, sizeof l, "Broadcasts only - %s", s_fz.msg);
    gfx_text_fit(x + 20, 11, 440 - x, &F_S, l, live ? C_TEXT : C_AMBER);
    if (s_fz.has_pass) ui_button(446, 5, 126, 34, s_fz.on ? "Stop capture" : "Start capture", s_fz.on ? C_DANGER : C_OK, ID_CAPTURE);

    snprintf(l, sizeof l, "%d devices  %.0f pkt/s  %s", s_stats.hosts, s_stats.pps, rate(r, sizeof r, s_stats.bps));
    gfx_text_r(852, 11, &F_S, l, C_TEXT);
    snprintf(l, sizeof l, "%.0f fps", s_fps);
    gfx_text_r(916, 11, &F_S, l, C_DIM);
    ui_button(928, 5, 90, 34, "Setup", C_BTN, ID_SETUP);
}

static void draw_legend(void)
{
    gfx_fill(0, VIEW_BOT, LCD_W, LCD_H - VIEW_BOT, C_BAR);
    for (int t = 0; t < T_COUNT; t++) {
        int x = 2 + t * 93;
        bool off = s_hidden >> t & 1;
        float p = s_stats.type_pps[t];
        gfx_round(x + 6, VIEW_BOT + 10, 9, 24, 4, off ? C_TRACK : TYPE_COL[t]);
        gfx_text_fit(x + 20, VIEW_BOT + 2, 72, &F_S, TYPE_NAME[t], off ? RGB565(80, 90, 110) : C_TEXT);
        char l[16];
        if (off) strlcpy(l, "hidden", sizeof l);
        else if (p >= 10000) snprintf(l, sizeof l, "%.0fk/s", p / 1000);
        else snprintf(l, sizeof l, p > 0 && p < 9.5f ? "%.1f/s" : "%.0f/s", p < 0.05f ? 0 : p);
        gfx_text(x + 20, VIEW_BOT + 21, &F_S, l, !off && p >= 0.05f ? TYPE_COL[t] : C_DIM);
    }
}

static void draw_panel(int i)
{
    const host_t *h = &s_hosts[i];
    const int x = 736, w = LCD_W - x;
    char l[96], r[32], b[40];
    gfx_fill(x, VIEW_TOP, w, VIEW_BOT - VIEW_TOP, C_CARD);
    gfx_fill(x, VIEW_TOP, 2, VIEW_BOT - VIEW_TOP, C_BTN_ON);
    gfx_text_fit(x + 14, VIEW_TOP + 10, w - 76, &F_M, view_label(h, i, b, sizeof b), C_TEXT);
    ui_button(x + w - 52, VIEW_TOP + 6, 44, 40, "X", C_BTN, ID_PANEL_CLOSE);
    int y = VIEW_TOP + 52;
    if (h->ip) {
        const uint8_t *p = (const uint8_t *)&h->ip;
        snprintf(l, sizeof l, "IP   %u.%u.%u.%u", p[0], p[1], p[2], p[3]);
        gfx_text(x + 14, y, &F_S, l, C_TEXT);
        y += 22;
    }
    if (i != H_INTERNET && (h->mac[0] | h->mac[1] | h->mac[2])) {
        snprintf(l, sizeof l, "MAC  %02X:%02X:%02X:%02X:%02X:%02X", h->mac[0], h->mac[1], h->mac[2], h->mac[3], h->mac[4], h->mac[5]);
        gfx_text(x + 14, y, &F_S, l, C_DIM);
        y += 22;
        if (h->mac[0] & 2) { gfx_text(x + 14, y, &F_S, "private (random) address", C_DIM); y += 22; }
    }
    if (i != H_INTERNET) {
        int age = (int)((esp_timer_get_time() - h->last_seen) / 1000000);
        if (age < 15) strlcpy(l, "active now", sizeof l);
        else snprintf(l, sizeof l, "last seen %d s ago", age);
        gfx_text(x + 14, y, &F_S, l, age < 120 ? C_GREEN : C_AMBER);
        y += 30;
    }
    gfx_text(x + 14, y, &F_S, "Sends", C_DIM);
    gfx_text_r(x + w - 14, y, &F_S, rate(r, sizeof r, h->tx_bps), C_TEXT);
    y += 22;
    gfx_text(x + 14, y, &F_S, "Receives", C_DIM);
    gfx_text_r(x + w - 14, y, &F_S, rate(r, sizeof r, h->rx_bps), C_TEXT);
    y += 32;

    float max = 1;
    for (int t = 0; t < T_COUNT; t++) if (h->type_pps[t] > max) max = h->type_pps[t];
    for (int t = 0; t < T_COUNT && y < VIEW_BOT - 84; t++) {
        float v = h->type_pps[t];
        if (v < 0.05f) continue;
        gfx_text(x + 14, y, &F_S, TYPE_NAME[t], C_TEXT);
        gfx_bar(x + 100, y + 8, 110, 8, v / max, TYPE_COL[t], C_TRACK);
        snprintf(l, sizeof l, v < 9.5f ? "%.1f/s" : "%.0f/s", v);
        gfx_text_r(x + w - 10, y, &F_S, l, C_DIM);
        y += 25;
    }
    ui_button(x + 12, VIEW_BOT - 56, 128, 46, "Rename", C_BTN_ON, ID_RENAME);
    if (i != H_ROUTER) ui_button(x + 150, VIEW_BOT - 56, 126, 46, "Hide", C_DANGER, ID_HIDE);
}

/* ---- settings in NVS ---- */
static void bright_load(void)
{
    nvs_handle_t h;
    uint8_t v;
    if (nvs_open("hwmon", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "bright", &v) == ESP_OK && v >= 10 && v <= 100) s_bright = v;
        nvs_close(h);
    }
}

static void bright_set(int v)
{
    s_bright = v < 10 ? 10 : v > 100 ? 100 : v;
    board_backlight(s_bright);
    nvs_handle_t h;
    if (nvs_open("hwmon", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "bright", s_bright);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ---- input ---- */
static void enter_map(void)
{
    setup_leave();
    s_setup = false;
    view_invalidate();
    s_ver++;
}

static void tap(int x, int y)
{
    int id = 0;
    for (int i = s_nhot - 1; i >= 0; i--) {
        const hot_t *h = &s_hot[i];
        if (x >= h->x && y >= h->y && x < h->x + h->w && y < h->y + h->h) { id = h->id; break; }
    }
    if (s_setup) {
        if (id == ID_CLOSE) enter_map();
        else if (id == ID_BL_DOWN) bright_set(s_bright - 10);
        else if (id == ID_BL_UP) bright_set(s_bright + 10);
        else if (id) setup_tap(id);
        if (setup_wants_map()) enter_map();
        s_redraw = true;
        return;
    }
    if (id == ID_SETUP) { s_setup = true; s_redraw = true; return; }
    int sel = view_selected();
    if (id == ID_VIEW) {
        view_set_mode(view_mode() + 1);
        view_save();
        s_ver++;
    } else if (id == ID_CAPTURE) {
        fritz_enable(!s_fz.on);
        fritz_status(&s_fz);
        s_ver++;
    } else if (id == ID_PANEL_CLOSE) view_select(-1);
    else if ((id == ID_RENAME || id == ID_HIDE) && sel >= 0) {
        static host_t h[MAXH];
        cap_hosts(h);
        prefs_apply(h, false);
        if (!h[sel].used) return;
        char label[32];
        uint8_t mac[6];
        view_label(&h[sel], sel, label, sizeof label);
        prefs_key(&h[sel], sel, mac);
        if (id == ID_HIDE) { prefs_hide(mac, label); view_select(-1); }
        else { setup_rename(mac, label); s_setup = true; s_redraw = true; }
    }
    else if (id >= ID_CHIP) { s_hidden ^= 1u << (id - ID_CHIP); view_filter(s_hidden); }
    else if (y >= VIEW_TOP && y < VIEW_BOT && !(view_selected() >= 0 && x >= 736)) view_select(view_pick(x, y));
    else return;
    s_ver++;
}

static void touch_poll(void)
{
    static bool was, dragging, pinch;
    static int sx, sy, lx, ly, mx, my;
    static float spread;
    int x, y, x2, y2;
    int fingers = board_touch(&x, &y, &x2, &y2);
    if (fingers == 2 && !s_setup) {                              /* pinch: zoom and move */
        float d = hypotf(x - x2, y - y2);
        int cx = (x + x2) / 2, cy = (y + y2) / 2;
        if (pinch && d > 30 && spread > 30) view_zoom(d / spread, cx - mx, cy - my);
        pinch = true;
        spread = d; mx = cx; my = cy;
        return;
    }
    if (pinch) {                                                 /* nothing else until both fingers are up */
        if (!fingers) pinch = was = false;
        return;
    }
    bool down = fingers > 0;
    if (down && !was) { sx = lx = x; sy = ly = y; dragging = false; }
    else if (down) {
        if (abs(x - sx) > 14 || abs(y - sy) > 14) dragging = true;
        if (dragging && !s_setup && sy >= VIEW_TOP && sy < VIEW_BOT) view_drag(x - lx, y - ly);
        lx = x; ly = y;
    } else if (was && !dragging) tap(sx, sy);
    was = down;
}

/* ---- debug console on USB serial: "shot" dumps the screen (RLE), "tap X Y" acts like a finger ---- */
static void serial_write(const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n) {
        int w = usb_serial_jtag_write_bytes(b, n > 1024 ? 1024 : n, pdMS_TO_TICKS(500));
        if (w <= 0) return;
        b += w; n -= w;
    }
}

static void dump_screen(void)
{
    const uint16_t *fb = board_front();
    static uint16_t out[1024];
    int no = 0;
    serial_write("\nSHOT\n", 6);
    for (int i = 0; i < LCD_W * LCD_H;) {
        uint16_t c = fb[i];
        int n = 1;
        while (i + n < LCD_W * LCD_H && n < 65535 && fb[i + n] == c) n++;
        out[no++] = n; out[no++] = c;
        if (no == 1024) { serial_write(out, sizeof out); no = 0; }
        i += n;
    }
    out[no++] = 0;
    serial_write(out, no * 2);
}

static void print_devs(void)
{
    static host_t h[MAXH];
    cap_hosts(h);
    for (int i = 0; i < MAXH; i++) {
        if (!h[i].used) continue;
        char b[40];
        const uint8_t *m = h[i].mac, *p = (const uint8_t *)&h[i].ip;
        printf("%2d %02x:%02x:%02x:%02x:%02x:%02x %u.%u.%u.%u %-28s tx %.0f rx %.0f\n", i, m[0], m[1], m[2], m[3], m[4], m[5],
               p[0], p[1], p[2], p[3], view_label(&h[i], i, b, sizeof b), h[i].tx_bps, h[i].rx_bps);
    }
}

static void console_line(char *l)
{
    cmd_t c = { 0 };
    int a, b;
    if (!strcmp(l, "shot")) s_shot = true;
    else if (sscanf(l, "tap %d %d", &a, &b) == 2) { c = (cmd_t){ a, b, CMD_TAP }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "drag %d %d", &a, &b) == 2) { c = (cmd_t){ a, b, CMD_DRAG }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "demo %d", &a) == 1) { c = (cmd_t){ a, 0, CMD_DEMO }; xQueueSend(s_cmds, &c, 0); }
    else if (!strcmp(l, "devs")) print_devs();
    else if (sscanf(l, "view %d", &a) == 1) { c = (cmd_t){ a, 0, CMD_VIEW }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "sel %d", &a) == 1 && a >= -1 && a < MAXH) { c = (cmd_t){ a, 0, CMD_SEL }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "zoom %d", &a) == 1) { c = (cmd_t){ a, 0, CMD_ZOOM }; xQueueSend(s_cmds, &c, 0); }
    else if (sscanf(l, "pclk %d", &a) == 1) board_set_pclk(a * 1000000);
    else if (!strcmp(l, "lcd")) printf("underruns %lu\n", (unsigned long)board_underruns());
    else if (sscanf(l, "capture %d", &a) == 1) fritz_enable(a != 0);
    else if (!strncmp(l, "host", 4)) fritz_set_host(l[4] ? l + 5 : "");
    else if (!strncmp(l, "pass", 4)) fritz_set_password(l[4] ? l + 5 : "");
    else if (!strcmp(l, "stats")) {
        net_status_t n;
        fz_status_t f;
        cap_stats_t s;
        net_status(&n); fritz_status(&f); cap_stats(&s);
        printf("eth %d %s | wifi %d %s | router %d \"%s\" | hosts %d pps %.0f total %lu | fps %.1f flying %d | heap %u/%u\n",
               n.eth_link, n.eth_ip, n.wl, n.wl_ip, f.state, f.msg, s.hosts, s.pps, (unsigned long)s.total, s_fps, s_flying,
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }
}

static void console_task(void *arg)
{
    static char line[128];
    int n = 0;
    for (;;) {
        char c;
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) continue;
        if (c == '\n' || c == '\r') {
            line[n] = 0;
            if (n) console_line(line);
            n = 0;
        } else if (n < (int)sizeof line - 1) line[n++] = c;
    }
}

/* ---- main loop ---- */
static void ui_task(void *arg)
{
    int64_t last = esp_timer_get_time(), t_info = 0, t_fps = last, t_log = last, t_demo = 0;
    int frames = 0, work_us = 0;
    int demo = 0;
    uint32_t net_ver = 0;
    for (;;) {
        int64_t now = esp_timer_get_time();
        float dt = (now - last) / 1e6f;
        last = now;

        touch_poll();
        board_poll_button();
        board_check_sync();
        cmd_t c;
        while (xQueueReceive(s_cmds, &c, 0) == pdTRUE) {
            if (c.kind == CMD_TAP) tap(c.a, c.b);
            else if (c.kind == CMD_DRAG) view_drag(c.a, c.b);
            else if (c.kind == CMD_ZOOM) view_zoom(c.a / 100.0f, 0, 0);
            else if (c.kind == CMD_SEL) view_select(c.a);
            else if (c.kind == CMD_VIEW) { view_set_mode(c.a); s_ver++; }
            else { demo = c.a; view_select(-1); cap_demo(demo); s_ver++; }
        }
        if (demo && now - t_demo > 50000) { t_demo = now; cap_demo_step(demo); }

        if (now - t_info >= 500000) {
            t_info = now;
            cap_tick();
            cap_hosts(s_hosts);
            prefs_apply(s_hosts, false);
            cap_stats(&s_stats);
            fritz_status(&s_fz);
            s_ver++;
            if (s_setup && net_version() != net_ver) s_redraw = true;
            static fz_state_t was;
            if (s_setup && s_fz.state != was) s_redraw = true;
            was = s_fz.state;
        }

        if (s_setup) {
            if (s_shot) { s_shot = false; dump_screen(); }
            if (s_redraw) {
                s_redraw = false;
                net_ver = net_version();
                net_status(&s_net);
                uint16_t *fb = board_back();
                gfx_target(fb);
                s_nhot = 0;
                gfx_fill(0, 0, LCD_W, LCD_H, C_BG);
                setup_draw(&s_net, s_bright);
                board_flip();
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            t_fps = esp_timer_get_time();
            frames = 0;
            continue;
        }

        uint16_t *fb = board_back();
        int fbi = board_back_index();
        int64_t w0 = esp_timer_get_time();
        static host_t *fresh;
        if (!fresh) fresh = heap_caps_malloc(MAXH * sizeof *fresh, MALLOC_CAP_SPIRAM);
        cap_hosts(fresh);                                   /* new hosts show up at once */
        prefs_apply(fresh, true);
        s_flying = view_frame(fb, fbi, dt, fresh);

        /* overlays: repainted in each buffer when their content changed */
        s_nhot = 0;
        for (int t = 0; t < T_COUNT; t++) ui_hot(2 + t * 93, VIEW_BOT - 4, 93, LCD_H - VIEW_BOT + 4, ID_CHIP + t);
        ui_hot(920, 0, 104, VIEW_TOP + 6, ID_SETUP);
        ui_hot(0, 0, 160, VIEW_TOP + 6, ID_VIEW);
        if (s_fz.has_pass) ui_hot(440, 0, 138, VIEW_TOP + 6, ID_CAPTURE);
        int sel = view_selected();
        if (sel >= 0) {
            ui_hot(1024 - 60, VIEW_TOP, 60, 56, ID_PANEL_CLOSE);
            ui_hot(748, VIEW_BOT - 58, 130, 50, ID_RENAME);
            if (sel != H_ROUTER) ui_hot(886, VIEW_BOT - 58, 130, 50, ID_HIDE);
        }
        if (s_drawn[fbi] != s_ver) {
            s_drawn[fbi] = s_ver;
            gfx_target(fb);
            int keep = s_nhot;
            draw_top();
            draw_legend();
            if (sel >= 0) draw_panel(sel);
            s_nhot = keep;                                  /* the fixed hotspots above already cover the buttons */
        }
        work_us += esp_timer_get_time() - w0;
        if (s_shot) { s_shot = false; board_flip(); dump_screen(); }
        else board_flip();
        frames++;

        now = esp_timer_get_time();
        if (now - t_fps >= 1000000) {
            s_fps = frames * 1e6f / (now - t_fps);
            if (now - t_log >= 5000000) {
                t_log = now;
                printf("fps %.1f, %.1f ms drawing, %d packets in the air, %d hosts, %.0f pkt/s\n", s_fps,
                       frames ? work_us / 1000.0f / frames : 0, s_flying, s_stats.hosts, s_stats.pps);
            }
            t_fps = now;
            frames = 0;
            work_us = 0;
        }
    }
}

void ui_start(void)
{
    s_hosts = heap_caps_calloc(MAXH, sizeof *s_hosts, MALLOC_CAP_SPIRAM);
    s_cmds = xQueueCreate(8, sizeof(cmd_t));
    view_init();
    view_load();
    prefs_load();
    bright_load();
    board_backlight(s_bright);

    usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    uc.tx_buffer_size = 4096;
    if (usb_serial_jtag_driver_install(&uc) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        xTaskCreate(console_task, "console", 4096, NULL, 2, NULL);
    }
    xTaskCreatePinnedToCore(ui_task, "ui", 8192, NULL, 6, NULL, 1);
    printf("internal RAM free %u (largest block %u)\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

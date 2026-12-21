#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_timer.h"
#include "scene.h"
#include "oui.h"

typedef struct { float x, y, z; } v3;
typedef struct { float sx, sy, z; bool ok; } pt_t;

static float s_yaw, s_pitch_add, s_zoom = 1, s_pan_x, s_pan_y, s_t;
static int64_t s_touched;
static float cy_, sy_, cp_, sp_, s_dist, s_focal, s_horizon;
static int s_vw = LCD_W, s_which = -1;

/* what can be tapped in the last frame */
typedef struct { uint8_t slot; int16_t x, y, r, xa, xb, ya, yb, h; } pick_t;
static pick_t s_pick[MAXAP];
static int s_npick;

/* ---- names and colours ---- */
static const uint16_t PAL[] = {
    RGB565(60, 220, 255), RGB565(255, 92, 170), RGB565(110, 240, 130), RGB565(255, 196, 60), RGB565(170, 130, 255), RGB565(255, 112, 80),
    RGB565(70, 150, 255), RGB565(210, 250, 80), RGB565(60, 240, 200), RGB565(240, 120, 255), RGB565(255, 160, 130), RGB565(150, 200, 255) };

uint16_t ap_color(const ap_t *a)
{
    uint32_t h = 2166136261u;                                   /* one colour per network name */
    if (a->ssid[0]) for (const char *c = a->ssid; *c; c++) h = (h ^ (uint8_t)*c) * 16777619u;
    else for (int i = 0; i < 6; i++) h = (h ^ a->bssid[i]) * 16777619u;
    return PAL[h % (sizeof PAL / sizeof PAL[0])];
}

uint16_t kind_color(int k)
{
    static const uint16_t C[K_COUNT] = {
        RGB565(130, 160, 210), RGB565(255, 90, 90), RGB565(255, 172, 50), RGB565(90, 232, 130), RGB565(80, 150, 255), RGB565(180, 120, 255),
        RGB565(255, 110, 190), RGB565(255, 224, 80), RGB565(240, 90, 240), RGB565(50, 226, 200), RGB565(80, 220, 250), RGB565(190, 240, 80) };
    return C[k];
}

uint16_t sec_color(int s)
{
    return s == SEC_OPEN || s == SEC_WEP ? C_RED : s == SEC_WPA ? C_AMBER : s == SEC_WPA3 || s == SEC_OWE ? C_CYAN : s == SEC_UNKNOWN ? C_DIM : C_GREEN;
}

const char *ap_name(const ap_t *a) { return a->ssid[0] ? a->ssid : "(hidden)"; }

const char *dev_name(const host_t *d, char *buf, int cap)
{
    if (d->name[0]) strlcpy(buf, d->name, cap);
    else {
        const char *v = oui_vendor(d->mac);
        const uint8_t *b = (const uint8_t *)&d->ip;
        if (v[0] && strcmp(v, "Private address")) snprintf(buf, cap, "%s .%u", v, b[3]);
        else snprintf(buf, cap, "%u.%u.%u.%u", b[0], b[1], b[2], b[3]);
    }
    return buf;
}

int chan_mhz(int ch) { return ch == 14 ? 2484 : 2407 + 5 * ch; }

int ap_center_mhz(const ap_t *a) { return chan_mhz(a->chan) + (a->width == 40 ? 10 * a->above : 0); }

/* ---- camera ---- */
void scene_drag(int dx, int dy)
{
    s_yaw += dx * 0.006f;
    s_pitch_add += dy * 0.004f;
    if (s_pitch_add < -0.22f) s_pitch_add = -0.22f;
    if (s_pitch_add > 0.6f) s_pitch_add = 0.6f;
    s_touched = esp_timer_get_time();
}

void scene_zoom(float factor, int dx, int dy)
{
    float z = s_zoom * factor;
    z = z < 0.7f ? 0.7f : z > 3 ? 3 : z;
    float k = z / s_zoom;
    s_pan_x = s_pan_x * k + dx;
    s_pan_y = s_pan_y * k + dy;
    s_zoom = z;
    float mx = 520 * (z - 1), my = 300 * (z - 1);
    if (mx < 0) mx = 0;
    if (my < 0) my = 0;
    s_pan_x = fminf(mx, fmaxf(-mx, s_pan_x));
    s_pan_y = fminf(my, fmaxf(-my, s_pan_y));
    s_touched = esp_timer_get_time();
}

void scene_reset(void) { s_yaw = s_pitch_add = s_pan_x = s_pan_y = 0; s_zoom = 1; }

static void camera(float yaw, float pitch, float dist, float focal, float horizon)
{
    cy_ = cosf(yaw); sy_ = sinf(yaw); cp_ = cosf(pitch); sp_ = sinf(pitch);
    s_dist = dist;
    s_focal = focal * s_zoom;
    s_horizon = horizon;
}

static pt_t project(v3 p)
{
    float x = p.x * cy_ - p.z * sy_, z = p.x * sy_ + p.z * cy_;
    float y = p.y * cp_ + z * sp_, zz = z * cp_ - p.y * sp_ + s_dist;
    if (zz < 0.4f) return (pt_t){ 0, 0, zz, false };
    float k = s_focal / zz;
    return (pt_t){ s_vw * 0.5f + x * k + s_pan_x, s_horizon - y * k + s_pan_y, zz, true };
}

static void seg(v3 a, v3 b, uint16_t c, int alpha)
{
    pt_t p = project(a), q = project(b);
    if (p.ok && q.ok) r3d_line(p.sx, p.sy, q.sx, q.sy, c, alpha);
}

/* ---- labels that do not sit on top of each other ---- */
typedef struct { int16_t x0, y0, x1, y1; } box_t;
static box_t s_box[80];
static int s_nbox;

static void keep_free(int x, int y, int w, int h) { if (s_nbox < 80) s_box[s_nbox++] = (box_t){ x, y, x + w, y + h }; }

static bool is_free(int x, int y, int w, int h)
{
    if (x < 0 || y < VIEW_TOP || x + w > s_vw || y + h > VIEW_BOT) return false;
    for (int i = 0; i < s_nbox; i++)
        if (x < s_box[i].x1 && x + w > s_box[i].x0 && y < s_box[i].y1 && y + h > s_box[i].y0) return false;
    return true;
}

/* put text near (cx, y): moving up, then below, until there is room */
static bool label(int cx, int y, const char *t, uint16_t col, bool force)
{
    const font_t *f = &F_S;
    int w = gfx_text_w(f, t) + 4, h = f->line_h;
    int x = cx - w / 2;
    if (x < 2) x = 2;
    if (x + w > s_vw - 2) x = s_vw - 2 - w;
    static const int8_t TRY[] = { 0, -1, -2, -3, 1, 2 };
    for (int i = 0; i < 6; i++) {
        int yy = y + TRY[i] * h;
        if (!is_free(x, yy, w, h)) continue;
        if (i) r3d_line(cx, y + h, x + w / 2, TRY[i] < 0 ? yy + h : yy, col, 9);
        r3d_text(x + 2, yy, f, t, col);
        keep_free(x, yy, w, h);
        return true;
    }
    if (force) r3d_text(x + 2, y, f, t, col);
    return force;
}

static void card(int x, int y, int w, int h, uint16_t accent)
{
    r3d_rect(x, y, w, h, C_CARD, 26);
    r3d_rect(x + 10, y + 12, 4, 18, accent, 32);
    keep_free(x, y, w, h);
}

static void shorten(char *out, const char *s, int max)
{
    int n = strlen(s);
    if (n <= max) { strcpy(out, s); return; }
    n = max - 2;
    while (n && ((unsigned char)s[n] & 0xC0) == 0x80) n--;
    memcpy(out, s, n);
    strcpy(out + n, "..");
}

/* ================= spectrum ================= */
#define XW    4.0f
#define FLOOR (-1.0f)
#define ZD    1.1f
#define HT    2.85f                           /* world height of 70 dB */
#define F_LO  2399.0f
#define F_HI  2485.0f
static float fx(float mhz)
{
    float t = (mhz - F_LO) / (F_HI - F_LO);
    t = t < -0.03f ? -0.03f : t > 1.03f ? 1.03f : t;
    return -XW + 2 * XW * t;
}

static void spectrum(const scene_in_t *in, float dt)
{
    static EXT_RAM_BSS_ATTR float ah[MAXAP];
    static EXT_RAM_BSS_ATTR uint8_t ab[MAXAP][6];
    float sway = sinf(s_t * 0.21f) * 0.07f;
    float yaw = s_yaw + sway;
    yaw = yaw > 0.75f ? 0.75f : yaw < -0.75f ? -0.75f : yaw;
    if (esp_timer_get_time() - s_touched > 25000000) { s_yaw *= expf(-dt); s_pitch_add *= expf(-dt); }
    camera(yaw, 0.30f + s_pitch_add, 6.2f, s_vw * 0.5f * 6.2f / (XW + 0.55f), 338);

    /* floor */
    uint16_t grid = RGB565(46, 84, 160), grid2 = RGB565(90, 140, 230);
    seg((v3){ -XW, FLOOR, -ZD - 0.1f }, (v3){ XW, FLOOR, -ZD - 0.1f }, grid2, 26);
    for (int k = 1; k <= 4; k++) seg((v3){ -XW, FLOOR, -ZD + k * ZD / 2 }, (v3){ XW, FLOOR, -ZD + k * ZD / 2 }, grid, k == 4 ? 18 : 9);
    static const int DB[] = { -40, -60, -80 };
    for (int k = 0; k < 3; k++) {                                      /* level lines on the back wall */
        float y = FLOOR + (DB[k] + 100) / 70.0f * HT;
        seg((v3){ -XW, y, ZD }, (v3){ XW, y, ZD }, grid, 8);
        pt_t p = project((v3){ -XW, y, ZD });
        char t[8];
        snprintf(t, sizeof t, "%d", DB[k]);
        if (p.ok) r3d_text((int)p.sx - 28, (int)p.sy - 10, &F_S, t, C_DIM);
    }
    seg((v3){ -XW, FLOOR, ZD }, (v3){ -XW, FLOOR + HT * 0.92f, ZD }, grid, 14);
    seg((v3){ XW, FLOOR, ZD }, (v3){ XW, FLOOR + HT * 0.92f, ZD }, grid, 14);

    /* channel lanes: lit by what is on the air right now */
    for (int ch = 1; ch <= NCH; ch++) {
        float x = fx(chan_mhz(ch));
        float k = log10f(1 + in->air->fps[ch]) / 2.6f;
        int busy = (int)(fminf(1, k) * 26);
        uint16_t lane = busy > 18 ? C_AMBER : C_CYAN;
        seg((v3){ x, FLOOR, -ZD }, (v3){ x, FLOOR, ZD }, busy ? lane : grid, busy ? 6 + busy : 6);
        pt_t p = project((v3){ x, FLOOR, -ZD - 0.1f });
        if (p.ok && busy > 6) r3d_glow(p.sx, p.sy, 4 + busy / 5, lane, 4 + busy / 2);
        if (!p.ok) continue;
        char t[8];
        snprintf(t, sizeof t, "%d", ch);
        bool here = in->link->state != LINK_CONNECTED && !in->air->paused && in->air->hop == ch;
        r3d_text_c((int)p.sx, (int)p.sy + 5, &F_S, t, here ? 0xFFFF : ch == in->best ? C_GREEN : C_DIM);
    }
    pt_t ax = project((v3){ 0, FLOOR, -ZD - 0.62f });
    if (ax.ok) r3d_text_c((int)ax.sx, (int)fminf(ax.sy - 8, VIEW_BOT - 22), &F_S, "2.4 GHz  -  channel", C_CYAN);

    /* the receiver: a frame standing on the channel being listened to */
    if (in->link->state != LINK_CONNECTED && !in->air->paused) {
        static float hx;
        if (in->air->hop >= 1 && in->air->hop <= NCH) {
            hx += (fx(chan_mhz(in->air->hop)) - hx) * fminf(1, dt * 18);
            seg((v3){ hx, FLOOR, -ZD }, (v3){ hx, FLOOR + 0.55f, -ZD }, 0xFFFF, 16);
            seg((v3){ hx, FLOOR + 0.55f, -ZD }, (v3){ hx, FLOOR + 0.55f, ZD }, 0xFFFF, 9);
            seg((v3){ hx, FLOOR, ZD }, (v3){ hx, FLOOR + 0.55f, ZD }, 0xFFFF, 8);
        }
    }

    /* HUD */
    char t[64];
    int hidden = 0, open = 0, wpa2 = 0, wpa3 = 0;
    for (int i = 0; i < in->norder; i++) {
        const ap_t *a = &in->ap[in->order[i]];
        if (!a->ssid[0]) hidden++;
        if (a->sec == SEC_OPEN || a->sec == SEC_WEP) open++;
        else if (a->sec == SEC_WPA3 || a->sec == SEC_WPA23 || a->sec == SEC_OWE) wpa3++;
        else if (a->sec != SEC_UNKNOWN) wpa2++;
    }
    card(10, 56, 232, 94, C_CYAN);
    snprintf(t, sizeof t, "%d", in->norder);
    r3d_text(24, 58, &F_XL, t, C_TEXT);
    int w = gfx_text_w(&F_XL, t);
    r3d_text(32 + w, 78, &F_S, "networks", C_DIM);
    if (in->chan) snprintf(t, sizeof t, "on channel %d only", in->chan);
    else snprintf(t, sizeof t, "%d hide their name", hidden);
    r3d_text(24, 120, &F_S, t, C_TEXT);

    int rx = s_vw - 222;
    card(rx, 56, 212, 94, C_GREEN);
    r3d_text(rx + 22, 62, &F_S, "Least crowded", C_DIM);
    snprintf(t, sizeof t, in->best ? "channel %d" : "-", in->best);
    r3d_text(rx + 22, 86, &F_L, t, C_GREEN);
    int loud = 1;
    for (int ch = 2; ch <= NCH; ch++) if (in->air->fps[ch] > in->air->fps[loud]) loud = ch;
    snprintf(t, sizeof t, "busiest air: ch %d", loud);
    r3d_text(rx + 22, 120, &F_S, t, C_DIM);

    if (s_vw > 900) {
        card(254, 56, 300, 62, C_AMBER);
        r3d_text(276, 62, &F_S, "Security", C_DIM);
        int x = 276;
        snprintf(t, sizeof t, "%d open", open);
        r3d_text(x, 88, &F_S, t, open ? C_RED : C_DIM); x += gfx_text_w(&F_S, t) + 18;
        snprintf(t, sizeof t, "%d WPA/WPA2", wpa2);
        r3d_text(x, 88, &F_S, t, C_GREEN); x += gfx_text_w(&F_S, t) + 18;
        snprintf(t, sizeof t, "%d WPA3", wpa3);
        r3d_text(x, 88, &F_S, t, C_CYAN);
    }

    /* the networks: strong ones at the back and tall, weak ones in front and low */
    int n = in->norder;
    typedef struct { float cx, top; uint8_t slot; } peak_t;
    static peak_t peak[MAXAP];
    int np = 0;
    for (int rank = 0; rank < n; rank++) {
        int slot = in->order[rank];
        const ap_t *a = &in->ap[slot];
        if (memcmp(ab[slot], a->bssid, 6)) { memcpy(ab[slot], a->bssid, 6); ah[slot] = 0; }
        float target = (a->level + 100) / 70.0f * HT;
        target = target < 0.18f ? 0.18f : target > HT ? HT : target;
        ah[slot] += (target - ah[slot]) * fminf(1, dt * 3);
        int fc = ap_center_mhz(a);
        float half = a->width == 40 ? 20 : 10, x0 = fx(fc - half), x1 = fx(fc + half);
        float z = n > 1 ? ZD - 2 * ZD * rank / (n - 1) : 0;
        pt_t p = project((v3){ x0, FLOOR, z }), q = project((v3){ x1, FLOOR, z });
        v3 mid = { (x0 + x1) / 2, FLOOR, z };
        pt_t m0 = project(mid);
        mid.y += ah[slot];
        pt_t m1 = project(mid);
        if (!p.ok || !q.ok || !m0.ok || !m1.ok) continue;
        float h = m0.sy - m1.sy;
        bool sel = slot == in->sel_ap, mine = in->link->state == LINK_CONNECTED && !memcmp(a->bssid, in->link->bssid, 6);
        bool stale = esp_timer_get_time() - a->last_seen > 20000000;
        uint16_t col = ap_color(a);
        int fill = sel ? 24 : in->sel_ap >= 0 ? 6 : 15;
        if (stale) fill /= 2;
        r3d_arch(p.sx, p.sy, q.sx, q.sy, h, col, fill);
        int line = sel ? 32 : in->sel_ap >= 0 ? 12 : stale ? 12 : 28;
        float px = p.sx, py = p.sy;
        for (int i = 1; i <= 14; i++) {
            float u = i / 14.0f, xx = p.sx + (q.sx - p.sx) * u, yy = p.sy + (q.sy - p.sy) * u - h * 4 * u * (1 - u);
            if (sel || mine || rank < 3) r3d_bold(px, py, xx, yy, sel ? r3d_mix(col, 0xFFFF, 14) : col, line);
            else r3d_line(px, py, xx, yy, col, line);
            px = xx; py = yy;
        }
        float cx = (p.sx + q.sx) / 2, top = (p.sy + q.sy) / 2 - h;
        r3d_glow(cx, top, sel ? 10 : 6, col, sel ? 16 : 11);
        if (mine) r3d_halo(cx, top, 5, 22 + sinf(s_t * 5) * 3, 0xFFFF, 0.8f);
        s_pick[s_npick++] = (pick_t){ slot, (int)cx, (int)top, 26, (int)p.sx, (int)q.sx, (int)p.sy, (int)q.sy, (int)h };
        peak[np++] = (peak_t){ cx, top, slot };
    }
    /* names: the chosen one first, then by strength */
    int shown = 0;
    for (int pass = 0; pass < 2; pass++)
        for (int i = 0; i < np && shown < 16; i++) {
            const ap_t *a = &in->ap[peak[i].slot];
            bool sel = peak[i].slot == in->sel_ap;
            if ((pass == 0) != sel) continue;
            char name[24], l[40];
            shorten(name, ap_name(a), 18);
            snprintf(l, sizeof l, "%s %d", name, (int)lroundf(a->level));
            if (label((int)peak[i].cx, (int)peak[i].top - 26, l, sel ? 0xFFFF : r3d_mix(ap_color(a), 0xFFFF, 8), sel)) shown++;
        }
    if (!n) r3d_text_c(s_vw / 2, 260, &F_L, "Listening...", C_DIM);
}

/* ================= orbit ================= */
static float orbit_radius(float rssi)
{
    float r = 0.6f + (-35 - rssi) / 55.0f * 2.3f;
    return r < 0.6f ? 0.6f : r > 3.0f ? 3.0f : r;
}

static void orbit(const scene_in_t *in, float dt)
{
    static EXT_RAM_BSS_ATTR float ar[MAXAP];
    float yaw = s_yaw + s_t * 0.05f;
    camera(yaw, 0.50f + s_pitch_add, 9.0f, s_vw < 1000 ? 930 : 1060, s_vw < 1000 ? 232 : 214);
    const float fy = -0.42f;
    uint16_t grid = RGB565(46, 84, 160);

    static const int DB[] = { -50, -65, -80 };
    for (int k = 0; k < 3; k++) {
        float r = orbit_radius(DB[k]);
        v3 prev = { r, fy, 0 };
        for (int i = 1; i <= 48; i++) {
            float a = i * 6.2831853f / 48;
            v3 p = { cosf(a) * r, fy, sinf(a) * r };
            seg(prev, p, grid, 20 - k * 4);
            prev = p;
        }
        pt_t p = project((v3){ 0, fy, -r });
        char t[16];
        snprintf(t, sizeof t, "%d dBm", DB[k]);
        if (p.ok) r3d_text_c((int)p.sx, (int)p.sy - 8, &F_S, t, C_DIM);
    }
    for (int ch = 1; ch <= NCH; ch++) {                              /* the channels once round the dial */
        float a = (ch - 1) * 6.2831853f / NCH;
        bool here = in->link->state != LINK_CONNECTED && !in->air->paused && in->air->hop == ch;
        seg((v3){ cosf(a) * 0.3f, fy, sinf(a) * 0.3f }, (v3){ cosf(a) * 3.05f, fy, sinf(a) * 3.05f }, grid, 7);
        pt_t p = project((v3){ cosf(a) * 3.3f, fy, sinf(a) * 3.3f });
        char t[12];
        snprintf(t, sizeof t, ch == 1 ? "ch %d" : "%d", ch);
        if (p.ok) r3d_text_c((int)p.sx, (int)p.sy - 10, &F_M, t, here ? 0xFFFF : ch == in->best ? C_GREEN : C_CYAN);
    }

    /* radar beam pointing at the channel being listened to */
    if (in->link->state != LINK_CONNECTED && !in->air->paused && in->air->hop >= 1) {
        static float beam;
        float want = (in->air->hop - 1) * 6.2831853f / NCH, turn = want - beam;
        if (turn < -3.14159f) turn += 6.2831853f;
        beam = fmodf(beam + turn * fminf(1, dt * 12), 6.2831853f);
        for (int i = 0; i < 9; i++) {
            float a = beam - i * 0.035f;
            seg((v3){ 0, fy, 0 }, (v3){ cosf(a) * 3.05f, fy, sinf(a) * 3.05f }, C_GREEN, i ? 16 - i * 2 + 2 : 28);
        }
    }

    pt_t c = project((v3){ 0, 0, 0 });
    typedef struct { pt_t p; pt_t foot; float rad; uint8_t slot; } orb_t;
    static orb_t o[MAXAP];
    int n = 0;
    for (int i = 0; i < in->norder && n < 60; i++) {
        int slot = in->order[i];
        const ap_t *a = &in->ap[slot];
        float want = orbit_radius(a->level);
        if (!ar[slot]) ar[slot] = 3.1f;
        ar[slot] += (want - ar[slot]) * fminf(1, dt * 2.5f);
        float deg = (a->chan - 1) * 360.0f / NCH + (a->bssid[5] % 19) - 9;
        float an = deg * 0.0174533f, x = cosf(an) * ar[slot], z = sinf(an) * ar[slot];
        float y = ((a->bssid[4] % 7) - 3) * 0.07f + sinf(s_t * 0.9f + a->bssid[5]) * 0.025f + 0.05f;
        o[n] = (orb_t){ project((v3){ x, y, z }), project((v3){ x, fy, z }), 0, slot };
        if (!o[n].p.ok || !o[n].foot.ok) continue;
        float rw = a->width == 40 ? 0.105f : 0.08f;
        o[n].rad = rw * s_focal / o[n].p.z;
        n++;
    }
    for (int i = 1; i < n; i++) {                                 /* far ones first */
        orb_t k = o[i];
        int j = i - 1;
        while (j >= 0 && o[j].p.z < k.p.z) { o[j + 1] = o[j]; j--; }
        o[j + 1] = k;
    }
    bool centre_done = false;
    float cz = c.z;
    for (int i = 0; i <= n; i++) {
        if (!centre_done && (i == n || o[i].p.z < cz)) {
            r3d_halo(c.sx, c.sy, 14, 46 + sinf(s_t * 3) * 6, C_CYAN, 0.8f);
            r3d_sphere(c.sx, c.sy, 0.15f * s_focal / c.z, RGB565(225, 240, 255));
            r3d_text_c((int)c.sx, (int)(c.sy + 0.17f * s_focal / c.z + 2), &F_S, "you", C_TEXT);
            keep_free((int)c.sx - 20, (int)c.sy - 20, 40, 60);
            centre_done = true;
        }
        if (i == n) break;
        const ap_t *a = &in->ap[o[i].slot];
        bool sel = o[i].slot == in->sel_ap, mine = in->link->state == LINK_CONNECTED && !memcmp(a->bssid, in->link->bssid, 6);
        uint16_t col = ap_color(a);
        float x = o[i].p.sx, y = o[i].p.sy, rr = o[i].rad * (sel ? 1.35f : 1);
        r3d_line(x, y, o[i].foot.sx, o[i].foot.sy, col, 12);
        r3d_glow(o[i].foot.sx, o[i].foot.sy, 4, col, 8);
        r3d_line(c.sx, c.sy, x, y, col, mine || sel ? 24 : 4);
        if (mine) {                                              /* traffic on the joined network */
            for (int k = 0; k < 4; k++) {
                float u = fmodf(s_t * 0.8f + k * 0.25f, 1);
                r3d_glow(c.sx + (x - c.sx) * u, c.sy + (y - c.sy) * u, 6, 0xFFFF, 14);
            }
        }
        if (a->stations > 0 || a->busy > 25)
            r3d_halo(x, y, rr, rr * 2.2f, col, fminf(1, 0.3f + a->stations * 0.08f + a->busy * 0.008f));
        r3d_sphere(x, y, rr, col);
        if (a->sec == SEC_OPEN || a->sec == SEC_WEP) r3d_halo(x, y, rr + 3, rr + 9, C_RED, 0.9f);
        s_pick[s_npick++] = (pick_t){ o[i].slot, (int)x, (int)y, (int)rr + 18, 0, 0, 0, 0, 0 };
    }
    card(10, 56, 260, 92, C_CYAN);
    r3d_text(32, 62, &F_M, "Signal orbit", C_TEXT);
    r3d_text(24, 92, &F_S, "closer to you = stronger", C_DIM);
    r3d_text(24, 118, &F_S, "red ring = open network", C_RED);
    int shown = 0;
    for (int pass = 0; pass < 2; pass++)
        for (int k = 0; k < in->norder && shown < 18; k++) {
            int slot = in->order[k];
            if ((pass == 0) != (slot == in->sel_ap)) continue;
            for (int i = 0; i < n; i++) {
                if (o[i].slot != slot) continue;
                char name[24];
                shorten(name, ap_name(&in->ap[slot]), 18);
                if (label((int)o[i].p.sx, (int)(o[i].p.sy - o[i].rad) - 24, name,
                          slot == in->sel_ap ? 0xFFFF : r3d_mix(ap_color(&in->ap[slot]), 0xFFFF, 8), slot == in->sel_ap)) shown++;
            }
        }
}

/* ================= devices ================= */
typedef struct { bool used; uint8_t dev, back; float t, speed; uint16_t col; } packet_t;
static packet_t s_pkt[96];

static void send_packet(int dev, bool back, float seconds, uint16_t col)
{
    for (int i = 0; i < 96; i++)
        if (!s_pkt[i].used) { s_pkt[i] = (packet_t){ true, dev, back, 0, 1 / seconds, col }; return; }
}

static v3 arc(v3 a, v3 b, float lift, float t)
{
    float u = 1 - t;
    v3 c = { (a.x + b.x) / 2, (a.y + b.y) / 2 + lift, (a.z + b.z) / 2 };
    return (v3){ a.x * u * u + c.x * 2 * u * t + b.x * t * t, a.y * u * u + c.y * 2 * u * t + b.y * t * t, a.z * u * u + c.z * 2 * u * t + b.z * t * t };
}

static void globe(pt_t p, float r)
{
    r3d_halo(p.sx, p.sy, r, r * 2.1f, RGB565(60, 130, 255), 0.7f);
    r3d_sphere(p.sx, p.sy, r, RGB565(36, 96, 214));
    for (int m = 0; m < 3; m++) {                                 /* turning meridians */
        float ph = s_t * 0.5f + m * 1.047f, k = cosf(ph);
        float px = p.sx, py = p.sy - r;
        for (int i = 1; i <= 12; i++) {
            float a = -1.5708f + i * 3.14159f / 12, x = p.sx + cosf(a) * r * k, y = p.sy + sinf(a) * r;
            r3d_line(px, py, x, y, RGB565(150, 210, 255), sinf(ph) > 0 ? 18 : 7);
            px = x; py = y;
        }
    }
    r3d_line(p.sx - r, p.sy, p.sx + r, p.sy, RGB565(150, 210, 255), 12);
}

static void devices(const scene_in_t *in, float dt)
{
    static EXT_RAM_BSS_ATTR uint32_t seen_r[MAXDEV], seen_f[MAXDEV], seen_ip[MAXDEV];
    static float next_inet;
    static float spin;
    if (esp_timer_get_time() - s_touched > 4000000) spin += dt * 0.09f;
    camera(s_yaw + spin, 0.50f + s_pitch_add, 9.0f, s_vw < 1000 ? 880 : 1050, s_vw < 1000 ? 270 : 262);
    const float fy = -0.45f;
    uint16_t grid = RGB565(40, 70, 140);
    static const float RING[3] = { 1.35f, 2.15f, 2.9f };
    for (int k = 0; k < 3; k++) {
        v3 prev = { RING[k], fy, 0 };
        for (int i = 1; i <= 48; i++) {
            float a = i * 6.2831853f / 48;
            v3 p = { cosf(a) * RING[k], fy, sinf(a) * RING[k] };
            seg(prev, p, grid, 16 - k * 3);
            prev = p;
        }
    }
    for (int i = 0; i < 12; i++) {
        float a = i * 6.2831853f / 12;
        seg((v3){ cosf(a) * 0.4f, fy, sinf(a) * 0.4f }, (v3){ cosf(a) * 3.1f, fy, sinf(a) * 3.1f }, grid, 6);
    }

    const lan_info_t *lan = in->lan;
    if (!lan->up) {
        pt_t g = project((v3){ 0, 0.2f, 0 });
        if (g.ok) globe(g, 60);
        r3d_text_c(s_vw / 2, 92, &F_L, "Not connected to a network", C_TEXT);
        r3d_text_c(s_vw / 2, 132, &F_M, "Open Spectrum, Orbit or List, tap a network, then Connect.", C_DIM);
        return;
    }

    int gw = -1, n = 0;
    uint8_t others[MAXDEV];
    for (int i = 0; i < MAXDEV; i++) {
        if (!in->dev[i].used) continue;
        if (in->dev[i].ip == lan->gw && gw < 0) gw = i; else others[n++] = i;
    }
    static v3 pos[MAXDEV];
    const v3 hub = { 0, 0, 0 }, net = { 0, 1.35f, 0 };
    if (gw >= 0) pos[gw] = hub;
    for (int k = 0; k < n; k++) {
        int i = others[k];
        int ring = n <= 7 ? 1 : k < 7 ? 0 : k < 20 ? 1 : 2;
        float a = fmodf(k * 0.6180339f + 0.05f, 1) * 6.2831853f;
        if (n <= 12) { a = k * 6.2831853f / n + 0.4f; ring = 1; }
        pos[i] = (v3){ cosf(a) * RING[ring], ((k % 3) - 1) * 0.12f + sinf(s_t * 0.8f + k) * 0.02f, sinf(a) * RING[ring] };
    }

    /* what happened since the last frame */
    for (int k = 0; k < n; k++) {
        int i = others[k];
        const host_t *d = &in->dev[i];
        if (seen_ip[i] != d->ip) { seen_ip[i] = d->ip; seen_r[i] = d->replies; seen_f[i] = d->frames; continue; }
        float secs = 0.5f + (d->rtt > 0 ? fminf(d->rtt, 200) / 90.0f : 0);
        if (d->replies != seen_r[i]) { seen_r[i] = d->replies; send_packet(i, false, secs, kind_color(d->kind)); send_packet(i, true, secs, 0xFFFF); }
        if (d->frames != seen_f[i]) {
            int burst = d->frames - seen_f[i];
            seen_f[i] = d->frames;
            for (int b = 0; b < burst && b < 3; b++) send_packet(i, false, 0.6f + b * 0.15f, kind_color(d->kind));
        }
    }
    pt_t g = project(hub), in_p = project(net);
    if (!g.ok || !in_p.ok) return;
    r3d_bold(g.sx, g.sy, in_p.sx, in_p.sy, RGB565(80, 140, 255), lan->inet_rtt >= 0 ? 16 : 4);
    if (lan->inet_rtt >= 0) {
        if (s_t > next_inet) next_inet = s_t + 1;
        for (int k = 0; k < 3; k++) {
            float u = fmodf(s_t * 0.7f + k / 3.0f, 1);
            r3d_glow(g.sx + (in_p.sx - g.sx) * u, g.sy + (in_p.sy - g.sy) * u, 5, 0xFFFF, 12);
            r3d_glow(in_p.sx + (g.sx - in_p.sx) * u + 6, in_p.sy + (g.sy - in_p.sy) * u, 5, C_CYAN, 12);
        }
    }

    for (int k = 0; k < n; k++) {
        int i = others[k];
        uint16_t col = kind_color(in->dev[i].kind);
        v3 prev = pos[i];
        for (int s = 1; s <= 8; s++) {
            v3 p = arc(pos[i], hub, 0.45f, s / 8.0f);
            seg(prev, p, col, i == in->sel_dev ? 26 : in->sel_dev >= 0 ? 4 : 9);
            prev = p;
        }
    }
    for (int i = 0; i < 96; i++) {
        packet_t *q = &s_pkt[i];
        if (!q->used) continue;
        q->t += q->speed * dt;
        if (q->t >= 1 || !in->dev[q->dev].used) { q->used = false; continue; }
        float t = q->back ? 1 - q->t : q->t;
        pt_t p = project(arc(pos[q->dev], hub, 0.45f, t)), tail = project(arc(pos[q->dev], hub, 0.45f, t + (q->back ? 0.09f : -0.09f) < 0 ? 0 : t + (q->back ? 0.09f : -0.09f)));
        if (!p.ok || !tail.ok) continue;
        r3d_bold(tail.sx, tail.sy, p.sx, p.sy, q->col, 18);
        r3d_glow(p.sx, p.sy, 7, q->col, 16);
    }

    /* balls, far ones first; the router and the Internet take part */
    typedef struct { pt_t p; int idx; float r; } ball_t;
    static ball_t b[MAXDEV + 1];
    int nb = 0;
    for (int i = 0; i < MAXDEV; i++) {
        if (!in->dev[i].used) continue;
        pt_t p = project(pos[i]);
        if (!p.ok) continue;
        b[nb++] = (ball_t){ p, i, (i == gw ? 0.25f : 0.105f) * s_focal / p.z };
    }
    b[nb++] = (ball_t){ in_p, -1, 0.17f * s_focal / in_p.z };
    for (int i = 1; i < nb; i++) {
        ball_t k = b[i];
        int j = i - 1;
        while (j >= 0 && b[j].p.z < k.p.z) { b[j + 1] = b[j]; j--; }
        b[j + 1] = k;
    }
    for (int i = 0; i < nb; i++) {
        float x = b[i].p.sx, y = b[i].p.sy, r = b[i].r;
        if (b[i].idx < 0) { globe(b[i].p, r); continue; }
        const host_t *d = &in->dev[b[i].idx];
        uint16_t col = kind_color(d->kind);
        bool quiet = esp_timer_get_time() - d->last_seen > 60000000 && d->ip != lan->ip;
        if (b[i].idx == gw) r3d_halo(x, y, r, r * 2.3f + sinf(s_t * 2.4f) * 4, col, 0.9f);
        else if (b[i].idx == in->sel_dev) r3d_halo(x, y, r + 2, r * 2.6f, 0xFFFF, 1);
        r3d_sphere(x, y, r, quiet ? r3d_mix(col, BG_COL, 18) : col);
        r3d_line(x, y + r, x, project((v3){ pos[b[i].idx].x, fy, pos[b[i].idx].z }).sy, col, 8);
        s_pick[s_npick++] = (pick_t){ b[i].idx, (int)x, (int)y, (int)r + 20, 0, 0, 0, 0, 0 };
        keep_free((int)(x - r), (int)(y - r), (int)(2 * r), (int)(2 * r));
    }

    /* HUD */
    char t[80];
    const uint8_t *ip = (const uint8_t *)&lan->ip, *gwb = (const uint8_t *)&lan->gw, *dns = (const uint8_t *)&lan->dns;
    card(10, 56, 254, 214, C_CYAN);
    shorten(t, in->link->ssid, 20);
    r3d_text(30, 60, &F_M, t, C_TEXT);
    int y = 92;
    #define ROWT(label_, col_, ...) do { snprintf(t, sizeof t, __VA_ARGS__); r3d_text(22, y, &F_S, label_, C_DIM); \
                                         r3d_text(252 - gfx_text_w(&F_S, t), y, &F_S, t, col_); y += 21; } while (0)
    ROWT("This board", C_TEXT, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    ROWT("Router", C_TEXT, "%u.%u.%u.%u", gwb[0], gwb[1], gwb[2], gwb[3]);
    ROWT("DNS", C_TEXT, "%u.%u.%u.%u", dns[0], dns[1], dns[2], dns[3]);
    ROWT("Router ping", lan->gw_rtt < 0 ? C_AMBER : C_GREEN, lan->gw_rtt < 0 ? "-" : "%d ms", lan->gw_rtt);
    ROWT("Internet ping", lan->inet_rtt < 0 ? C_RED : C_GREEN, lan->inet_rtt < 0 ? "no answer" : "%d ms", lan->inet_rtt);
    ROWT("Signal", C_TEXT, "%d dBm  ch %d", in->link->rssi, in->link->chan);
    ROWT("Devices", C_TEXT, "%d", n + (gw >= 0));
    #undef ROWT
    if (lan->sweep < 100) {
        r3d_rect(22, 250, 230, 8, RGB565(40, 52, 84), 32);
        r3d_rect(22, 250, 230 * lan->sweep / 100 + 1, 8, C_CYAN, 32);
    } else r3d_text(22, 244, &F_S, "watching", C_DIM);

    int count[K_COUNT] = { 0 }, kinds = 0;
    for (int i = 0; i < MAXDEV; i++) if (in->dev[i].used) count[in->dev[i].kind]++;
    for (int k = 0; k < K_COUNT; k++) if (count[k]) kinds++;
    if (kinds) {
        int x = s_vw - 196, yy = 64;
        card(x, 56, 186, 14 + kinds * 21, C_AMBER);
        for (int k = 0; k < K_COUNT; k++) {
            if (!count[k]) continue;
            r3d_rect(x + 24, yy + 5, 10, 10, kind_color(k), 32);
            r3d_text(x + 42, yy, &F_S, KIND_NAME[k], C_TEXT);
            snprintf(t, sizeof t, "%d", count[k]);
            r3d_text(x + 176 - gfx_text_w(&F_S, t), yy, &F_S, t, C_DIM);
            yy += 21;
        }
    }
    if (n == 0 && gw >= 0 && lan->sweeps >= 2)
        r3d_text_c(s_vw / 2, 512, &F_M, "Only the router answers - this network may keep its clients apart.", C_AMBER);

    r3d_text_c((int)in_p.sx, (int)(in_p.sy - 0.19f * s_focal / in_p.z) - 24, &F_S, "Internet", C_TEXT);
    int shown = 0;
    for (int pass = 0; pass < 2; pass++)
        for (int i = nb - 1; i >= 0 && shown < 26; i--) {
            if (b[i].idx < 0 || (pass == 0) != (b[i].idx == in->sel_dev || b[i].idx == gw)) continue;
            char name[40], cut[24];
            shorten(cut, dev_name(&in->dev[b[i].idx], name, sizeof name), 18);
            if (label((int)b[i].p.sx, (int)(b[i].p.sy + b[i].r) + 2, cut,
                      b[i].idx == in->sel_dev ? 0xFFFF : r3d_mix(kind_color(in->dev[b[i].idx].kind), 0xFFFF, 12), pass == 0)) shown++;
        }
}

/* ================= */
void scene_init(void) { r3d_init(); }

void scene_frame(int which, uint16_t *fb, int fbi, float dt, int width, const scene_in_t *in)
{
    if (which != s_which) { s_which = which; scene_reset(); r3d_invalidate(); memset(s_pkt, 0, sizeof s_pkt); }
    s_vw = width;
    s_t += dt;
    s_npick = 0;
    s_nbox = 0;
    r3d_begin(width);
    if (which == SC_SPECTRUM) spectrum(in, dt);
    else if (which == SC_ORBIT) orbit(in, dt);
    else devices(in, dt);
    r3d_end(fb, fbi);
}

int scene_pick(int x, int y)
{
    int best = -1;
    float bd = 1e9f;
    for (int i = 0; i < s_npick; i++) {
        pick_t *p = &s_pick[i];
        float d = hypotf(x - p->x, y - p->y);
        if (d > p->r) d = 1e9f;
        if (p->h && x >= p->xa && x <= p->xb && p->xb > p->xa) {   /* anywhere on a hill's outline */
            float u = (x - p->xa) / (float)(p->xb - p->xa);
            float top = p->ya + (p->yb - p->ya) * u - p->h * 4 * u * (1 - u);
            float e = fabsf(y - top);
            if (e < 26 && e < d) d = e;
        }
        if (d < bd) { bd = d; best = p->slot; }
    }
    return bd < 1e8f ? best : -1;
}

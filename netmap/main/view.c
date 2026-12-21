/*
 * Software 3D: perspective camera orbiting the router, shaded spheres that push each other apart, packet comets.
 * External RAM is slow to read, so a frame is first turned into a list of primitives, sorted into horizontal bands,
 * and composed band by band in internal RAM by both cores. Only the 16x8 tiles that hold something (now, or the
 * last time this frame buffer was shown) are cleared, composed and copied out.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "board.h"
#include "view.h"

#define NPART  300
#define NRIP   32
#define NSPARK 260
#define NSHOCK 24
#define NPRIM  3200
#define NBIN   2200                             /* primitives per band */
#define NLUT   128
#define NTEXT  40
#define BAND   24                               /* rows composed at once */
#define NBAND  ((VIEW_BOT - VIEW_TOP + BAND - 1) / BAND)
#define TROWS  ((VIEW_BOT - VIEW_TOP + 7) / 8)
#define FOCAL  800.0f
#define PANEL_W 288

const char *const TYPE_NAME[T_COUNT] = { "HTTPS", "QUIC", "HTTP", "DNS", "Discovery", "ARP", "Control", "Files", "TCP", "UDP", "Other" };
const uint16_t TYPE_COL[T_COUNT] = {
    RGB565(60, 230, 120), RGB565(40, 220, 240), RGB565(255, 140, 40), RGB565(255, 230, 60), RGB565(190, 110, 255),
    RGB565(255, 80, 170), RGB565(225, 232, 255), RGB565(70, 130, 255), RGB565(130, 180, 255), RGB565(255, 80, 70), RGB565(150, 150, 165) };

typedef struct { float x, y, z; } v3;
typedef struct { float sx, sy, z; bool ok; } pt_t;
typedef struct { bool used; uint8_t src, dst, type, size; uint16_t sgen, dgen; float t, speed, heat, jx, jy; } part_t;
typedef struct { float life, t; v3 p, v; uint16_t col; } spark_t;
typedef struct { bool used; uint8_t host; uint16_t col; float t, heat; } shock_t;
typedef struct { bool used; uint8_t src, type; uint16_t sgen; float t; } rip_t;
typedef struct { uint16_t gen; int seat; v3 base, off, pos; float act, heat, flare, shock_wait, r; uint8_t type; int sx, sy, sr;
    uint8_t spot; bool named, placed; float ang; float blocked, clear, ldx, ldy; } node_t;   /* where the name sits */
enum { P_LINE, P_GLOW, P_HALO, P_SPHERE, P_TEXT, P_BOLD };
typedef struct { uint8_t kind, a; uint16_t col; int16_t p[4]; } prim_t;   /* p: quarter pixels */
#define Q(v) ((int16_t)((v) * 4.0f))
typedef struct { uint16_t *buf; int y0, y1; } band_t;          /* buf holds screen rows y0..y1-1 */

static uint16_t *fb;
static prim_t prim[NPRIM];                                /* internal RAM: written and read every frame */
static uint16_t *bin;                                     /* NBAND lists of primitive numbers */
static uint16_t nbin[NBAND];
static char (*ptext)[32];
static uint16_t lut[NLUT][16];
static uint32_t lut_key[NLUT];
static int nprim, ntext, nlut;
static uint64_t now_mask[TROWS], prev_mask[3][TROWS], todo[TROWS];
static bool full[3] = { true, true, true };
static __attribute__((aligned(64))) uint16_t band_buf[2][LCD_W * BAND];     /* internal RAM, reserved at link time */
static atomic_int next_band;
static TaskHandle_t helper;
static SemaphoreHandle_t helper_done;

static EXT_RAM_BSS_ATTR part_t part[NPART];
static EXT_RAM_BSS_ATTR spark_t spark[NSPARK];
static shock_t shock[NSHOCK];
static rip_t rip[NRIP];
static node_t node[MAXH];
static float heat_all, shake_x, shake_y;                  /* how hard the network is working: 0..1 */
static uint16_t heat_col;
static int vw = LCD_W, sel = -1, mode = V_PLANETS;
static uint32_t hidden;
static float yaw = 0.4f, pitch = 0.46f, dist = 4.0f, spin;
static float zoom = 1, pan_x, pan_y, flat_turn;
static float horizon = 292;                              /* screen row the camera looks at */
static int64_t touched;
static float cy_, sy_, cp_, sp_, focal = FOCAL;

static uint8_t *shade;                                    /* 64x64 sphere lighting: 0..63 */
static uint8_t *glow[13];                                 /* radius 1..12: 0..15 */

/* ---- setup ---- */
static void helper_task(void *arg);

void view_init(void)
{
    bin = heap_caps_malloc(NBAND * NBIN * sizeof *bin, MALLOC_CAP_SPIRAM);
    ptext = heap_caps_malloc(NTEXT * sizeof *ptext, MALLOC_CAP_INTERNAL);
    helper_done = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(helper_task, "raster", 4096, NULL, 5, &helper, 0);
    shade = heap_caps_malloc(64 * 64, MALLOC_CAP_INTERNAL);
    for (int y = 0; y < 64; y++)
        for (int x = 0; x < 64; x++) {
            float nx = (x - 31.5f) / 32.0f, ny = (y - 31.5f) / 32.0f, r2 = nx * nx + ny * ny;
            if (r2 > 1) { float k = 1 / sqrtf(r2); nx *= k; ny *= k; r2 = 1; }
            float nz = sqrtf(1 - r2);
            float l = nx * -0.45f + ny * -0.6f + nz * 0.66f;
            float diff = l > 0 ? l : 0;
            float rz = 2 * l * nz - 0.66f;
            float spec = rz > 0 ? powf(rz, 18) : 0;
            float rim = (1 - nz) * (1 - nz) * 0.45f;
            int v = (int)((0.16f + 0.72f * diff + rim) * 47);
            if (v > 47) v = 47;
            v += (int)(spec * 16);
            shade[y * 64 + x] = v > 63 ? 63 : v;
        }
    for (int r = 1; r <= 12; r++) {
        int d = 2 * r + 1;
        glow[r] = heap_caps_malloc(d * d, MALLOC_CAP_INTERNAL);
        for (int y = 0; y < d; y++)
            for (int x = 0; x < d; x++) {
                float q = sqrtf((float)((x - r) * (x - r) + (y - r) * (y - r))) / (r + 0.5f);
                float a = q >= 1 ? 0 : 0.55f * (1 - q) * (1 - q) + (q < 0.34f ? 0.85f : q < 0.55f ? 0.85f * (0.55f - q) / 0.21f : 0);
                glow[r][y * d + x] = a >= 1 ? 15 : (int)(a * 15 + 0.5f);
            }
    }
    for (int i = 0; i < MAXH; i++) node[i].seat = -1;
}

void view_invalidate(void) { full[0] = full[1] = full[2] = true; }

void view_drag(int dx, int dy)
{
    if (mode == V_RADAR || mode == V_WARP) flat_turn += dx * 0.006f;
    else yaw += dx * 0.006f;
    pitch += dy * 0.004f;
    if (pitch < 0.08f) pitch = 0.08f;
    if (pitch > 1.0f) pitch = 1.0f;
    touched = esp_timer_get_time();
}

void view_zoom(float factor, int dx, int dy)
{
    float z = zoom * factor;
    z = z < 0.7f ? 0.7f : z > 3.5f ? 3.5f : z;
    float k = z / zoom;                                   /* what is in the middle of the pan stays put */
    pan_x = pan_x * k + dx;
    pan_y = pan_y * k + dy;
    zoom = z;
    float mx = 520 * (zoom - 1), my = 300 * (zoom - 1);
    if (mx < 0) mx = 0;
    if (my < 0) my = 0;
    pan_x = pan_x > mx ? mx : pan_x < -mx ? -mx : pan_x;
    pan_y = pan_y > my ? my : pan_y < -my ? -my : pan_y;
    touched = esp_timer_get_time();
}

int view_pick(int x, int y)
{
    int best = -1;
    float bd = 1e9f;
    for (int i = 0; i < MAXH; i++) {
        if (node[i].sr <= 0) continue;
        float d = hypotf(x - node[i].sx, y - node[i].sy), reach = node[i].sr + 22;
        if (d < reach && d < bd) { bd = d; best = i; }
    }
    return best;
}

void view_select(int h)
{
    sel = h;
    int w = h >= 0 ? LCD_W - PANEL_W : LCD_W;
    if (w != vw) { vw = w; view_invalidate(); }
}

int view_selected(void) { return sel; }
const char *const VIEW_NAME[V_COUNT] = { "Planets", "Radar", "Towers", "Warp" };
int view_mode(void) { return mode; }

void view_set_mode(int m)
{
    mode = ((m % V_COUNT) + V_COUNT) % V_COUNT;
    memset(part, 0, sizeof part);
    memset(spark, 0, sizeof spark);
    memset(shock, 0, sizeof shock);
    memset(rip, 0, sizeof rip);
    for (int i = 0; i < MAXH; i++) { node[i].named = node[i].placed = false; node[i].sr = 0; node[i].off = (v3){ 0, 0, 0 }; }
    zoom = 1;
    pan_x = pan_y = 0;
    view_invalidate();
}
void view_filter(uint32_t h) { hidden = h; }

const char *view_label(const host_t *h, int i, char *buf, int cap)
{
    if (h->name[0]) {
        strlcpy(buf, h->name, cap);
        char *d = strstr(buf, ".fritz.box");
        if (d) *d = 0;
    } else if (h->ip) {
        const uint8_t *b = (const uint8_t *)&h->ip;
        snprintf(buf, cap, "%u.%u.%u.%u", b[0], b[1], b[2], b[3]);
    } else snprintf(buf, cap, "%02x:%02x:%02x", h->mac[3], h->mac[4], h->mac[5]);
    return buf;
}

/* ---- building the list ---- */
static inline uint16_t mix(uint16_t d, uint16_t s, int a)        /* a: 0..32 */
{
    uint32_t dd = (d | ((uint32_t)d << 16)) & 0x07E0F81F, ss = (s | ((uint32_t)s << 16)) & 0x07E0F81F;
    uint32_t r = ((((ss - dd) * a) >> 5) + dd) & 0x07E0F81F;
    return r | (r >> 16);
}

static IRAM_ATTR void mark(int x0, int y0, int x1, int y1)
{
    if (x0 < 0) x0 = 0;
    if (y0 < VIEW_TOP) y0 = VIEW_TOP;
    if (x1 > vw) x1 = vw;
    if (y1 > VIEW_BOT) y1 = VIEW_BOT;
    if (x0 >= x1 || y0 >= y1) return;
    int a = x0 >> 4, b = (x1 - 1) >> 4;
    uint64_t bits = (b - a >= 63 ? ~0ULL : ((2ULL << (b - a)) - 1)) << a;
    for (int r = (y0 - VIEW_TOP) >> 3; r <= (y1 - 1 - VIEW_TOP) >> 3; r++) now_mask[r] |= bits;
}

static IRAM_ATTR prim_t *add_prim(int kind, int x0, int y0, int x1, int y1)
{
    if (nprim >= (kind == P_TEXT ? NPRIM : NPRIM - NTEXT) || y1 <= VIEW_TOP || y0 >= VIEW_BOT || x1 <= 0 || x0 >= vw) return NULL;
    mark(x0, y0, x1, y1);
    int a = y0 <= VIEW_TOP ? 0 : (y0 - VIEW_TOP) / BAND, b = y1 >= VIEW_BOT ? NBAND - 1 : (y1 - 1 - VIEW_TOP) / BAND;
    for (int n = a; n <= b; n++)
        if (nbin[n] < NBIN) bin[n * NBIN + nbin[n]++] = nprim;
    prim_t *p = &prim[nprim++];
    p->kind = kind;
    return p;
}

/* cut into short pieces, so that only tiles near the line are touched */
static IRAM_ATTR void stroke(float x0, float y0, float x1, float y1, uint16_t c, int alpha, int kind)
{
    float len = fmaxf(fabsf(x1 - x0), fabsf(y1 - y0));
    if (len > 3000 || alpha <= 0) return;
    int n = (int)(len / 28) + 1;
    float dx = (x1 - x0) / n, dy = (y1 - y0) / n;
    for (int i = 0; i < n; i++) {
        float ax = x0 + dx * i, ay = y0 + dy * i, bx = ax + dx, by = ay + dy;
        prim_t *p = add_prim(kind, (int)(ax < bx ? ax : bx) - 2, (int)(ay < by ? ay : by) - 2,
                             (int)(ax > bx ? ax : bx) + 3, (int)(ay > by ? ay : by) + 3);
        if (!p) continue;
        p->a = alpha > 32 ? 32 : alpha; p->col = c;
        p->p[0] = Q(ax); p->p[1] = Q(ay); p->p[2] = Q(bx); p->p[3] = Q(by);
    }
}

static inline void line(float x0, float y0, float x1, float y1, uint16_t c, int alpha) { stroke(x0, y0, x1, y1, c, alpha, P_LINE); }

/* the colour ramp of a glow is the same for many dots: made once per frame, while the list is built */
static int lut_for(uint16_t col, int k)
{
    uint32_t key = col | ((uint32_t)k << 16);
    for (int i = nlut - 1; i >= 0; i--)
        if (lut_key[i] == key) return i;
    if (nlut >= NLUT) return NLUT - 1;
    lut_key[nlut] = key;
    lut[nlut][0] = 0;
    for (int i = 1; i < 16; i++) {
        uint16_t c = i > 12 ? mix(col, 0xFFFF, (i - 12) * 6) : col;
        int a = (i * 2 + 2) * k >> 4;
        lut[nlut][i] = mix(0, c, a > 32 ? 32 : a);
    }
    return nlut++;
}

static IRAM_ATTR void glow_dot(int cx, int cy, int r, uint16_t col, int k)         /* k: brightness 0..16 */
{
    if (r < 1) r = 1;
    if (r > 12) r = 12;
    k &= ~1;
    if (k <= 0) return;
    prim_t *p = add_prim(P_GLOW, cx - r, cy - r, cx + r + 1, cy + r + 1);
    if (p) { p->a = lut_for(col, k); p->col = col; p->p[0] = Q(cx); p->p[1] = Q(cy); p->p[2] = Q(r); }
}

/* soft light around a busy node */
static void halo(float cx, float cy, float rin, float rout, uint16_t col, float k)
{
    if (rout > 80) rout = 80;
    if (k > 1) k = 1;
    prim_t *p = add_prim(P_HALO, (int)(cx - rout), (int)(cy - rout), (int)(cx + rout) + 1, (int)(cy + rout) + 1);
    if (p) { p->a = (int)(k * 24); p->col = col; p->p[0] = Q(cx); p->p[1] = Q(cy); p->p[2] = Q(rin); p->p[3] = Q(rout); }
}

static void sphere(float cx, float cy, float r, uint16_t col)
{
    prim_t *p = add_prim(P_SPHERE, (int)(cx - r - 1), (int)(cy - r - 1), (int)(cx + r + 2), (int)(cy + r + 2));
    if (p) { p->col = col; p->p[0] = Q(cx); p->p[1] = Q(cy); p->p[2] = Q(r); }
}

static void text(int x, int y, int w, const char *str, uint16_t col)
{
    if (ntext >= NTEXT) return;
    prim_t *p = add_prim(P_TEXT, x, y, x + w + 2, y + F_S.line_h + 2);
    if (!p) return;
    strlcpy(ptext[ntext], str, sizeof ptext[0]);
    p->col = col; p->a = ntext++; p->p[0] = Q(x); p->p[1] = Q(y);
}

/* ---- composing (runs on both cores, into internal RAM) ---- */
static inline uint16_t add565(uint16_t d, uint16_t s)            /* saturating add */
{
    uint32_t x = ((d | ((uint32_t)d << 16)) & 0x07E0F81F) + ((s | ((uint32_t)s << 16)) & 0x07E0F81F);
    uint32_t o = x & 0x08010020;
    x = (x | (o - (o >> 5))) & 0x07E0F81F;
    return x | (x >> 16);
}

#define ROW(b, y) ((b)->buf + ((y) - (b)->y0) * LCD_W)

static inline uint32_t wide565(uint16_t c) { return (c | ((uint32_t)c << 16)) & 0x07E0F81F; }

static inline void blend(uint16_t *p, uint32_t ss, int a)       /* a: 0..32 */
{
    uint32_t d = wide565(*p);
    d = ((((ss - d) * a) >> 5) + d) & 0x07E0F81F;
    *p = d | (d >> 16);
}

static IRAM_ATTR void r_line(const band_t *b, const prim_t *q)   /* anti-aliased (Wu); bold ones are 3 pixels wide */
{
    float x0 = q->p[0] * 0.25f, y0 = q->p[1] * 0.25f, x1 = q->p[2] * 0.25f, y1 = q->p[3] * 0.25f;
    int a = q->a;
    bool bold = q->kind == P_BOLD, steep = fabsf(y1 - y0) > fabsf(x1 - x0);
    if (steep) { float t = x0; x0 = y0; y0 = t; t = x1; x1 = y1; y1 = t; }
    if (x0 > x1) { float t = x0; x0 = x1; x1 = t; t = y0; y0 = y1; y1 = t; }
    float g = x1 > x0 ? (y1 - y0) / (x1 - x0) : 0;
    int ix0 = (int)x0, ix1 = (int)x1;
    int y = (int)((y0 + g * (ix0 - x0)) * 65536), step = (int)(g * 65536);
    uint32_t ss = wide565(q->col);
    int lo = steep ? b->y0 : 0, hi = steep ? b->y1 : vw;          /* clip the long axis once */
    if (ix0 < lo) { y += step * (lo - ix0); ix0 = lo; }
    if (ix1 > hi) ix1 = hi;
    if (steep) {
        for (int x = ix0; x < ix1; x++, y += step) {
            int iy = y >> 16, f = ((y & 0xFFFF) * a) >> 16;
            uint16_t *p = ROW(b, x);
            if ((unsigned)iy < (unsigned)vw) blend(p + iy, ss, bold ? a : a - f);
            if ((unsigned)(iy + 1) < (unsigned)vw) blend(p + iy + 1, ss, bold ? a : f);
            if (bold && (unsigned)(iy - 1) < (unsigned)vw) blend(p + iy - 1, ss, a >> 1);
        }
    } else {
        unsigned rows = b->y1 - b->y0;
        for (int x = ix0; x < ix1; x++, y += step) {
            int iy = (y >> 16) - b->y0, f = ((y & 0xFFFF) * a) >> 16;
            uint16_t *p = b->buf + iy * LCD_W + x;
            if ((unsigned)iy < rows) blend(p, ss, bold ? a : a - f);
            if ((unsigned)(iy + 1) < rows) blend(p + LCD_W, ss, bold ? a : f);
            if (bold && (unsigned)(iy - 1) < rows) blend(p - LCD_W, ss, a >> 1);
        }
    }
}

static IRAM_ATTR void r_glow(const band_t *b, const prim_t *q)
{
    int cx = q->p[0] >> 2, cy = q->p[1] >> 2, r = q->p[2] >> 2;
    const uint16_t *l = lut[q->a];
    int d = 2 * r + 1, x0 = cx - r, y0 = cy - r;
    int xa = x0 < 0 ? -x0 : 0, xb = x0 + d > vw ? vw - x0 : d;
    int ya = y0 < b->y0 ? b->y0 - y0 : 0, yb = y0 + d > b->y1 ? b->y1 - y0 : d;
    for (int y = ya; y < yb; y++) {
        const uint8_t *s = glow[r] + y * d;
        uint16_t *p = ROW(b, y0 + y) + x0;
        for (int x = xa; x < xb; x++)
            if (s[x]) p[x] = add565(p[x], l[s[x]]);
    }
}

/* a ring of light: whole numbers only, and only the pixels between the two radii are visited */
static IRAM_ATTR void r_halo(const band_t *b, const prim_t *q)
{
    int cx = q->p[0] >> 2, cy = q->p[1] >> 2, rin = q->p[2] >> 2, rout = q->p[3] >> 2;
    uint16_t ramp[16];
    int first = 0;
    for (int i = 0; i < 16; i++) {
        ramp[i] = mix(0, q->col, i * i * q->a / 225);
        if (!ramp[i]) first = i + 1;
    }
    int o2 = rout * rout, i2 = rin * rin * 4 / 5;
    if (first > 15 || o2 <= i2) return;
    int inv = (int)(15.99f * 65536 / (o2 - i2 + 1));
    int vis = o2 - (first << 16) / inv;                           /* farther out nothing would show */
    int y0 = cy - rout, y1 = cy + rout + 1;
    if (y0 < b->y0) y0 = b->y0;
    if (y1 > b->y1) y1 = b->y1;
    for (int y = y0; y < y1; y++) {
        int dy2 = (y - cy) * (y - cy);
        if (dy2 >= vis) continue;
        int ho = (int)sqrtf(vis - dy2), hi = dy2 < i2 ? (int)sqrtf(i2 - dy2) + 1 : 0;
        uint16_t *p = ROW(b, y);
        for (int side = 0; side < 2; side++) {
            int dx = side ? (hi ? hi : 1) : -ho, end = side ? ho : -hi;       /* inclusive */
            if (cx + dx < 0) dx = -cx;
            if (cx + end >= vw) end = vw - 1 - cx;
            int d2 = dx * dx + dy2;
            for (; dx <= end; d2 += 2 * dx + 1, dx++) {
                int v = ((o2 - d2) * inv) >> 16;
                if (v > 0) p[cx + dx] = add565(p[cx + dx], ramp[v > 15 ? 15 : v]);
            }
        }
    }
}

static IRAM_ATTR void r_sphere(const band_t *b, const prim_t *q)
{
    float cx = q->p[0] * 0.25f, cy = q->p[1] * 0.25f, r = q->p[2] * 0.25f;
    uint16_t ramp[64];
    for (int i = 0; i < 48; i++) ramp[i] = mix(0, q->col, i * 32 / 47);
    for (int i = 48; i < 64; i++) ramp[i] = mix(q->col, 0xFFFF, (i - 47) * 2);
    int y0 = (int)(cy - r - 1), y1 = (int)(cy + r + 2);
    if (y0 < b->y0) y0 = b->y0;
    if (y1 > b->y1) y1 = b->y1;
    float k = 31.5f / r, in = r - 0.7f, in2 = in * in, out2 = (r + 0.7f) * (r + 0.7f);
    int du = (int)(k * 65536);
    for (int y = y0; y < y1; y++) {
        uint16_t *p = ROW(b, y);
        float dy = y - cy, dy2 = dy * dy;
        if (dy2 >= out2) continue;
        float ho = sqrtf(out2 - dy2), hi = dy2 < in2 ? sqrtf(in2 - dy2) : -1;
        int xa = (int)ceilf(cx - ho), xb = (int)(cx + ho);        /* whole row, inclusive */
        int ia = hi < 0 ? xb + 1 : (int)ceilf(cx - hi), ib = hi < 0 ? xb : (int)(cx + hi);   /* solid part */
        if (xa < 0) xa = 0;
        if (xb >= vw) xb = vw - 1;
        if (ia < xa) ia = xa;
        if (ib > xb) ib = xb;
        int v = (int)(32 + dy * k);
        const uint8_t *s = shade + (v < 0 ? 0 : v > 63 ? 63 : v) * 64;
        int u = (int)((32 + (ia - cx) * k) * 65536);
        for (int x = ia; x <= ib; x++, u += du) {
            int ui = u >> 16;
            p[x] = ramp[s[ui < 0 ? 0 : ui > 63 ? 63 : ui]];
        }
        for (int x = xa; x <= xb; x++) {                          /* soft edge */
            if (x >= ia && x <= ib) { x = ib; continue; }
            float dx = x - cx, d2 = dx * dx + dy2;
            if (d2 >= out2) continue;
            int ui = (int)(32 + dx * k);
            int a = (int)((r + 0.7f - sqrtf(d2)) * 22.8f);
            p[x] = mix(p[x], ramp[s[ui < 0 ? 0 : ui > 63 ? 63 : ui]], a > 32 ? 32 : a);
        }
    }
}


static IRAM_ATTR void compose(uint16_t *buf)
{
    for (;;) {
        int n = atomic_fetch_add(&next_band, 1);
        if (n >= NBAND) return;
        band_t b = { buf, VIEW_TOP + n * BAND, VIEW_TOP + (n + 1) * BAND };
        if (b.y1 > VIEW_BOT) b.y1 = VIEW_BOT;
        int r0 = (b.y0 - VIEW_TOP) >> 3, r1 = (b.y1 - VIEW_TOP + 7) >> 3;
        uint64_t any = 0;
        for (int r = r0; r < r1; r++) any |= todo[r];
        if (!any) continue;

        const uint32_t bg = BG_COL | ((uint32_t)BG_COL << 16);
        for (int r = r0; r < r1; r++)
            for (uint64_t m = todo[r]; m;) {                     /* clear the tiles, run by run */
                int a = __builtin_ctzll(m), len = (~(m >> a)) ? __builtin_ctzll(~(m >> a)) : 64 - a;
                for (int y = VIEW_TOP + r * 8; y < VIEW_TOP + r * 8 + 8 && y < b.y1; y++) {
                    uint32_t *p = (uint32_t *)(ROW(&b, y) + a * 16);
                    for (int i = len * 8; i; i--) *p++ = bg;
                }
                m &= len >= 64 ? 0 : ~(((1ULL << len) - 1) << a);
            }

        for (int i = 0; i < nbin[n]; i++) {
            const prim_t *q = &prim[bin[n * NBIN + i]];
            switch (q->kind) {
            case P_LINE: case P_BOLD: r_line(&b, q); break;
            case P_GLOW: r_glow(&b, q); break;
            case P_HALO: r_halo(&b, q); break;
            case P_SPHERE: r_sphere(&b, q); break;
            default:
                gfx_text_band(b.buf, b.y0, b.y1, vw, q->p[0] / 4 + 1, q->p[1] / 4 + 1, &F_S, ptext[q->a], 0);
                gfx_text_band(b.buf, b.y0, b.y1, vw, q->p[0] / 4, q->p[1] / 4, &F_S, ptext[q->a], q->col);
            }
        }

        for (int r = r0; r < r1; r++)
            for (uint64_t m = todo[r]; m;) {                     /* copy the same tiles out */
                int a = __builtin_ctzll(m), len = (~(m >> a)) ? __builtin_ctzll(~(m >> a)) : 64 - a;
                int x = a * 16, w = len * 16;
                if (x + w > vw) w = vw - x;
                for (int y = VIEW_TOP + r * 8; w > 0 && y < VIEW_TOP + r * 8 + 8 && y < b.y1; y++)
                    memcpy(fb + y * LCD_W + x, ROW(&b, y) + x, w * 2);
                m &= len >= 64 ? 0 : ~(((1ULL << len) - 1) << a);
            }
    }
}

static void helper_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        compose(band_buf[1]);
        xSemaphoreGive(helper_done);
    }
}

static void render(int fbi)
{
    uint64_t width = (2ULL << ((vw - 1) >> 4)) - 1;
    for (int r = 0; r < TROWS; r++) {
        todo[r] = full[fbi] ? width : (now_mask[r] | prev_mask[fbi][r]) & width;
        prev_mask[fbi][r] = now_mask[r];
    }
    full[fbi] = false;
    atomic_store(&next_band, 0);
    xTaskNotifyGive(helper);
    compose(band_buf[0]);
    xSemaphoreTake(helper_done, portMAX_DELAY);
}

/* ---- 3D ---- */
static IRAM_ATTR pt_t project(v3 p)
{
    float x = p.x * cy_ - p.z * sy_, z = p.x * sy_ + p.z * cy_;
    float y = p.y * cp_ + z * sp_, zz = z * cp_ - p.y * sp_ + dist;
    if (zz < 0.4f) return (pt_t){ 0, 0, zz, false };
    float k = focal / zz;
    return (pt_t){ vw * 0.5f + x * k + pan_x + shake_x, horizon - y * k + pan_y + shake_y, zz, true };
}

static void seg3(v3 a, v3 b, uint16_t c, int alpha)
{
    pt_t p = project(a), q = project(b);
    if (p.ok && q.ok) line(p.sx, p.sy, q.sx, q.sy, c, alpha);
}

static const float RING_R[3] = { 1.3f, 2.1f, 2.85f };
static const int RING_N[3] = { 9, 15, 31 };

static v3 seat_pos(int i, int seat)
{
    if (i == H_ROUTER) return (v3){ 0, 0, 0 };
    if (i == H_INTERNET) return (v3){ 0, 1.05f, 0 };
    int ring = 0, s = seat;
    while (ring < 2 && s >= RING_N[ring]) s -= RING_N[ring++];
    /* fill a ring by golden-ratio steps, so a few devices already spread all round */
    float a = fmodf(s * 0.6180339f + ring * 0.19f, 1.0f) * 6.2831853f;
    float y = ((seat % 3) - 1) * 0.16f - ring * 0.05f;
    return (v3){ cosf(a) * RING_R[ring], y, sinf(a) * RING_R[ring] };
}

static IRAM_ATTR v3 bez(v3 a, v3 c, v3 b, float t)
{
    float u = 1 - t, k0 = u * u, k1 = 2 * u * t, k2 = t * t;
    return (v3){ a.x * k0 + c.x * k1 + b.x * k2, a.y * k0 + c.y * k1 + b.y * k2, a.z * k0 + c.z * k1 + b.z * k2 };
}

/* control point of the arc a packet takes: through the air above the router */
static IRAM_ATTR v3 control(int s, int d)
{
    v3 a = node[s].pos, b = node[d].pos, c;
    if (s == H_ROUTER || d == H_ROUTER) c = (v3){ (a.x + b.x) / 2, (a.y + b.y) / 2 + 0.55f, (a.z + b.z) / 2 };
    else c = (v3){ 0, 0.75f, 0 };
    float dx = b.x - a.x, dz = b.z - a.z, l = sqrtf(dx * dx + dz * dz) + 0.01f;
    c.x += -dz / l * 0.16f;                                       /* there and back use different lanes */
    c.z += dx / l * 0.16f;
    return c;
}

/* jitter needs no true randomness, and esp_random() waits between reads */
static inline uint32_t fast_rand(void)
{
    static uint32_t x = 0x9E3779B9;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}
static float rnd(void) { return (int32_t)fast_rand() * (1.0f / 2147483648.0f); }           /* -1..1 */

/* bytes per second -> 0 (quiet, below 20 KB/s) .. 1 (several MB/s) */
static float heat_of(float bps)
{
    float h = (log10f(bps + 1.0f) - 4.3f) / 2.3f;
    return h < 0 ? 0 : h > 1 ? 1 : h;
}

static void spawn(const host_t *h)
{
    static flow_t f[64];
    int n = cap_drain(f, 64, esp_timer_get_time());
    int k = 0;                                                    /* next free particle */
    for (int i = 0; i < n; i++) {
        int s = f[i].src, d = f[i].dst, t = f[i].type;
        if (s >= MAXH || !h[s].used || (hidden >> t & 1)) continue;
        if (sel >= 0 && s != sel && d != sel) continue;
        node[s].act = 1;
        node[s].type = t;
        if (d == H_BCAST) {
            for (int r = 0; r < NRIP; r++)
                if (!rip[r].used) { rip[r] = (rip_t){ true, s, t, h[s].gen, 0 }; break; }
            continue;
        }
        if (d >= MAXH || !h[d].used) continue;
        float heat = heat_of(f[i].bytes / 0.09f);                 /* a flow is drained every 90 ms */
        if (heat > node[s].heat) node[s].heat += (heat - node[s].heat) * 0.5f;
        if (heat > node[d].heat) node[d].heat += (heat - node[d].heat) * 0.5f;
        int count = 1 + (int)(heat * 1.5f + heat * heat * 3.5f);  /* heavy traffic: a swarm, not one dot */
        int size = 4;
        for (uint32_t b = f[i].bytes / 220; b && size < 8; b >>= 1) size++;
        size += (int)(heat * 4);
        for (int c = 0; c < count; c++) {
            while (k < NPART && part[k].used) k++;
            if (k >= NPART) return;
            float dur = (0.95f + (fast_rand() % 100) / 260.0f) / (1 + 1.7f * heat);
            float late = (c + (fast_rand() % 100) / 100.0f) / count * 0.09f;
            part[k] = (part_t){ true, s, d, t, c ? size - (int)(fast_rand() % 3) : size, h[s].gen, h[d].gen, -late / dur, 1.0f / dur,
                                heat, rnd() * heat * 0.22f, rnd() * heat * 0.17f };
        }
    }
}

static inline bool flat(void) { return mode == V_RADAR || mode == V_WARP; }

/* a hard hit: a flare at the receiver, sparks fly off and a shock ring runs out */
static void impact(int host, float heat, int type)
{
    static int next;
    node_t *n = &node[host];
    uint16_t col = TYPE_COL[type];
    if (n->flare < 0.3f) {                                        /* not while the last one still burns */
        n->flare = 0.45f + heat * 0.55f;
        int count = 4 + (int)(heat * 14);
        for (int c = 0; c < count; c++) {
            spark_t *q = &spark[next = (next + 1) % NSPARK];
            float speed = 0.8f + heat * 2.2f;
            *q = (spark_t){ 0.3f + (fast_rand() % 100) / 330.0f, 0, n->pos,
                            { rnd() * speed, (rnd() * 0.7f + 0.55f) * speed, rnd() * speed }, c & 1 ? mix(col, 0xFFFF, 16) : col };
            if (flat()) { q->p = (v3){ n->sx, n->sy, 0 }; q->v = (v3){ q->v.x * 130, q->v.z * 130, 0 }; }
        }
    }
    if (heat > 0.45f && n->shock_wait <= 0) {
        n->shock_wait = 0.34f - heat * 0.2f;
        for (int i = 0; i < NSHOCK; i++)
            if (!shock[i].used) { shock[i] = (shock_t){ true, host, col, 0, heat }; break; }
    }
}

/* the link of a busy host crackles like an arc: new jagged path every frame */
static void lightning(int i, float heat, uint16_t col)
{
    v3 a = node[H_ROUTER].pos, b = node[i].pos, c = control(H_ROUTER, i);
    uint16_t hot = mix(col, 0xFFFF, (int)(heat * 18));
    for (int strand = 0; strand < (heat > 0.6f ? 2 : 1); strand++) {
        pt_t prev = project(a);
        float amp = 0.035f + 0.11f * heat;
        for (int k = 1; k <= 9; k++) {
            v3 p = bez(a, c, b, k / 9.0f);
            if (k < 9) { p.x += rnd() * amp; p.y += rnd() * amp; p.z += rnd() * amp; }
            pt_t q = project(p);
            if (prev.ok && q.ok) line(prev.sx, prev.sy, q.sx, q.sy, strand ? col : hot, (int)(heat * (strand ? 20 : 32)));
            prev = q;
        }
    }
}

static uint16_t node_col(const host_t *h, int i, int64_t now)
{
    if (i == H_ROUTER) return RGB565(255, 80, 70);
    if (i == H_INTERNET) return RGB565(30, 90, 200);
    if (i == H_SELF) return RGB565(255, 170, 40);
    if (now - h->last_seen > 120000000) return RGB565(62, 70, 90);
    return RGB565(90, 140, 220);
}

/* ---- keeping the balls apart ---- */
static void separate(const host_t *h, float dt)
{
    static float x[MAXH], y[MAXH], ox[MAXH], oy[MAXH], z[MAXH], r[MAXH];
    static uint8_t id[MAXH];
    int n = 0;
    for (int i = 0; i < MAXH; i++) {
        if (!h[i].used) continue;
        node_t *nd = &node[i];
        float keep = expf(-dt * 0.5f);                            /* drifts back to its seat when there is room */
        nd->off.x *= keep; nd->off.y *= keep; nd->off.z *= keep;
        nd->pos = (v3){ nd->base.x + nd->off.x, nd->base.y + nd->off.y, nd->base.z + nd->off.z };
        pt_t p = project(nd->pos);
        nd->r = 0;
        if (!p.ok) continue;
        float rw = i == H_INTERNET ? 0.2f : i == H_ROUTER ? 0.15f : i == H_SELF ? 0.095f : 0.08f;
        float rr = rw * focal / p.z * (1 + nd->act * 0.12f + nd->heat * 0.2f);
        nd->r = rr > 90 ? 90 : rr;
        x[n] = ox[n] = p.sx; y[n] = oy[n] = p.sy; z[n] = p.z;
        r[n] = nd->r * (i == H_ROUTER ? 1.55f : i == H_INTERNET ? 1.3f : 1.0f);      /* the rings and the glow need room */
        id[n++] = i;
    }
    for (int it = 0; it < 6; it++) {
        for (int a = 0; a < n; a++)
            for (int b = a + 1; b < n; b++) {
                bool fa = id[a] < H_SELF, fb_ = id[b] < H_SELF;   /* router and Internet do not move */
                if (fa && fb_) continue;
                float dx = x[b] - x[a], dy = (y[b] - y[a]) * 0.68f, need = r[a] + r[b] + 12, d2 = dx * dx + dy * dy;
                if (d2 >= need * need) continue;
                float d = sqrtf(d2);
                if (d < 0.5f) { dx = cosf(b * 2.4f); dy = sinf(b * 2.4f); d = 1; need += 1; }
                float push = (need - d) / d / (fa || fb_ ? 1 : 2);
                if (!fa) { x[a] -= dx * push; y[a] -= dy * push; }
                if (!fb_) { x[b] += dx * push; y[b] += dy * push; }
            }
        if (zoom <= 1.05f)
            for (int a = 0; a < n; a++) {                         /* and stay on the screen */
                if (id[a] < H_SELF) continue;
                float m = r[a] + 4;
                x[a] = x[a] < m ? m : x[a] > vw - m ? vw - m : x[a];
                y[a] = y[a] < VIEW_TOP + m ? VIEW_TOP + m : y[a] > VIEW_BOT - m - 22 ? VIEW_BOT - m - 22 : y[a];
            }
    }
    float k = dt * 28;
    if (k > 1) k = 1;
    for (int a = 0; a < n; a++) {
        if (id[a] < H_SELF) continue;
        node_t *nd = &node[id[a]];
        float mx = (x[a] - ox[a]) * z[a] / focal * k, my = -(y[a] - oy[a]) * z[a] / focal * k;
        /* camera right and up, in world coordinates */
        nd->off.x += cy_ * mx + sp_ * sy_ * my;
        nd->off.y += cp_ * my;
        nd->off.z += -sy_ * mx + sp_ * cy_ * my;
        float l = sqrtf(nd->off.x * nd->off.x + nd->off.y * nd->off.y + nd->off.z * nd->off.z);
        if (l > 2.2f) { nd->off.x *= 2.2f / l; nd->off.y *= 2.2f / l; nd->off.z *= 2.2f / l; }
        nd->pos = (v3){ nd->base.x + nd->off.x, nd->base.y + nd->off.y, nd->base.z + nd->off.z };
    }
}

static void draw_floor(float dt)
{
    const float y = -0.62f;
    uint16_t ring = mix(RGB565(45, 80, 150), heat_col, (int)(heat_all * 24));
    static float wave;
    wave += dt * (0.4f + heat_all * 2.6f);
    if (heat_all > 0.2f)
        for (int w = 0; w < 2; w++) {
            float f = fmodf(wave + w / 2.0f, 1.0f), rad = 0.2f + f * RING_R[2];
            v3 prev = { rad, y, 0 };
            for (int i = 1; i <= 36; i++) {
                float a = i * 6.2831853f / 36;
                v3 p = { cosf(a) * rad, y, sinf(a) * rad };
                seg3(prev, p, heat_col, (int)((1 - f) * heat_all * 30));
                prev = p;
            }
        }
    for (int r = 0; r < 3; r++) {
        v3 prev = { RING_R[r], y, 0 };
        for (int i = 1; i <= 40; i++) {
            float a = i * 6.2831853f / 40;
            v3 p = { cosf(a) * RING_R[r], y, sinf(a) * RING_R[r] };
            seg3(prev, p, ring, 12 + (int)(heat_all * 12));
            prev = p;
        }
    }
    for (int i = 0; i < 12; i++) {
        float a = i * 6.2831853f / 12;
        seg3((v3){ cosf(a) * 0.35f, y, sinf(a) * 0.35f }, (v3){ cosf(a) * RING_R[2], y, sinf(a) * RING_R[2] }, RGB565(45, 80, 150), 7);
    }
    seg3((v3){ 0, y, 0 }, (v3){ 0, 0, 0 }, RGB565(120, 80, 90), 18);
}

static void draw_globe(pt_t c, float r)
{
    halo(c.sx, c.sy, r, r * 1.55f, RGB565(40, 120, 255), 0.5f + node[H_INTERNET].act * 0.5f);
    sphere(c.sx, c.sy, r, RGB565(24, 66, 150));
    float tilt = sinf(pitch), ct = cosf(pitch);
    uint16_t col = RGB565(120, 200, 255);
    for (int m = 0; m < 4; m++) {                                 /* meridians turn with the camera */
        float a = spin + m * 0.7853982f;
        float px = 0, py = -r * ct;
        for (int i = 1; i <= 24; i++) {
            float t = i * 6.2831853f / 24, x = sinf(t) * cosf(a) * r, z = sinf(t) * sinf(a), y = -cosf(t);
            float yy = (y * ct + z * tilt) * r;
            line(c.sx + px, c.sy + py, c.sx + x, c.sy + yy, col, z * ct - y * tilt < 0.15f ? 22 : 7);
            px = x; py = yy;
        }
    }
    for (int l = -1; l <= 1; l++) {
        float ly = l * 0.55f, lr = sqrtf(1 - ly * ly);
        float px = 0, py = 0;
        for (int i = 0; i <= 24; i++) {
            float t = i * 6.2831853f / 24, x = cosf(t) * lr * r, z = sinf(t) * lr, yy = (ly * ct + z * tilt) * r;
            if (i) line(c.sx + px, c.sy + py, c.sx + x, c.sy + yy, col, z * ct - ly * tilt < 0.15f ? 20 : 6);
            px = x; py = yy;
        }
    }
}

typedef struct { int x0, y0, x1, y1; } box_t;

/* place of a name: 0 below the ball, 1 above, 2 right, 3 left */
static box_t name_box(int i, int spot, int w, int *x, int *y)
{
    int r = node[i].sr;
    *x = node[i].sx - w / 2;
    *y = node[i].sy + r + 1;
    if (spot == 1) *y = node[i].sy - r - F_S.line_h;
    if (spot >= 2) { *x = spot == 2 ? node[i].sx + r + 8 : node[i].sx - r - 8 - w; *y = node[i].sy - F_S.line_h / 2; }
    if (*x < 2) *x = 2;
    if (*x + w > vw - 2) *x = vw - 2 - w;
    return (box_t){ *x - 3, *y + 2, *x + w + 3, *y + F_S.line_h - 2 };
}

static bool name_fits(int i, box_t b, const box_t *used, int nu)
{
    if (b.y0 < VIEW_TOP || b.y1 > VIEW_BOT) return false;
    for (int u = 0; u < nu; u++)
        if (b.x0 < used[u].x1 && b.x1 > used[u].x0 && b.y0 < used[u].y1 && b.y1 > used[u].y0) return false;
    for (int o = 0; o < MAXH; o++) {                                  /* not across another ball */
        if (o == i || node[o].sr <= 0) continue;
        int m = node[o].sr - 2;
        if (b.x0 < node[o].sx + m && b.x1 > node[o].sx - m && b.y0 < node[o].sy + m && b.y1 > node[o].sy - m) return false;
    }
    return true;
}

static void labels(const host_t *h, int64_t now, float dt)
{
    static box_t used[MAXH];
    int nu = 0;
    float slide = 1 - expf(-dt * 10.0f);
    /* always the same order (the selected one first), so names do not take each other's places in turns */
    for (int k = -1; k < MAXH && nu < NTEXT; k++) {
        int i = k < 0 ? sel : k;
        if (i < 0 || (k >= 0 && i == sel) || node[i].sr <= 0) continue;
        node_t *nd = &node[i];
        if (nd->sx < 0 || nd->sx >= vw) continue;
        char b[32];
        view_label(&h[i], i, b, sizeof b);
        int w = gfx_text_w(&F_S, b), x, y, home = i == H_INTERNET ? 2 : 0;
        if (!nd->named) nd->spot = home;

        bool ok = name_fits(i, name_box(i, nd->spot, w, &x, &y), used, nu);
        nd->blocked = ok ? 0 : nd->blocked + dt;
        bool home_free = nd->spot != home && name_fits(i, name_box(i, home, w, &x, &y), used, nu);
        nd->clear = home_free ? nd->clear + dt : 0;

        if (nd->clear > 1.5f) nd->spot = home;                        /* back below, once it has been free a while */
        else if (!nd->named || nd->blocked > 0.7f)                    /* move only when covered for a while */
            for (int c = home; c < 4; c++)
                if (name_fits(i, name_box(i, c, w, &x, &y), used, nu)) {
                    nd->spot = c;
                    nd->blocked = nd->clear = 0;
                    break;
                }

        used[nu++] = name_box(i, nd->spot, w, &x, &y);
        float dx = x - nd->sx, dy = y - nd->sy;
        if (!nd->named) { nd->ldx = dx; nd->ldy = dy; nd->named = true; }
        nd->ldx += (dx - nd->ldx) * slide;                            /* glides, never jumps */
        nd->ldy += (dy - nd->ldy) * slide;
        x = nd->sx + (int)lroundf(nd->ldx);
        y = nd->sy + (int)lroundf(nd->ldy);
        if (y < VIEW_TOP || y + F_S.line_h > VIEW_BOT) continue;
        uint16_t col = i == sel ? RGB565(255, 255, 255) : now - h[i].last_seen > 120000000 && i > 2 ? RGB565(95, 106, 130)
                     : nd->act > 0.3f ? RGB565(240, 246, 255) : RGB565(160, 176, 205);
        text(x, y, w, b, col);
    }
}

static void ring2d(float cx, float cy, float rr, uint16_t col, int alpha, int n)
{
    float px = cx + rr, py = cy;
    for (int i = 1; i <= n; i++) {
        float a = i * 6.2831853f / n, x = cx + cosf(a) * rr, y = cy + sinf(a) * rr;
        line(px, py, x, y, col, alpha);
        px = x; py = y;
    }
}

/* the flare: a star of light across a device */
static void flare_star(float x, float y, float r, float fl, uint16_t col)
{
    if (fl <= 0.12f) return;
    uint16_t ray = mix(col, 0xFFFF, 12);
    float len = r * (1.6f + 4.5f * fl);
    int a = (int)(fl * 32);
    for (int d = -1; d <= 1; d += 2) {
        line(x, y + d * 0.6f, x - len, y, ray, a);
        line(x, y + d * 0.6f, x + len, y, ray, a);
        line(x + d * 0.6f, y, x, y - len * 0.55f, ray, a);
        line(x + d * 0.6f, y, x, y + len * 0.55f, ray, a);
    }
    float dg = len * 0.28f;
    line(x - dg, y - dg, x + dg, y + dg, ray, a * 2 / 3);
    line(x - dg, y + dg, x + dg, y - dg, ray, a * 2 / 3);
    glow_dot((int)x, (int)y, (int)(r * 0.8f), 0xFFFF, (int)(fl * 16));
}

static void draw_node(const host_t *h, int i, int64_t now)
{
    node_t *nd = &node[i];
    pt_t p = project(nd->pos);
    if (!p.ok) return;
    float hot = nd->heat, fl = nd->flare, r = nd->r;
    nd->sx = (int)lroundf(p.sx); nd->sy = (int)lroundf(p.sy); nd->sr = (int)lroundf(r);
    p.sx += rnd() * hot * hot * 1.2f;
    p.sy += rnd() * hot * hot * 1.2f;
    if (p.sx < -r || p.sx > vw + r || p.sy < VIEW_TOP - r || p.sy > VIEW_BOT + r) { nd->sr = 0; return; }
    uint16_t col = TYPE_COL[nd->type];
    if (fl > 0.06f) halo(p.sx, p.sy, r * 0.5f, r * (1.5f + 2.3f * fl), col, fl);
    if (i == H_INTERNET) draw_globe(p, r);
    else {
        float glowing = nd->act > hot ? nd->act : hot;
        if (glowing > 0.08f) halo(p.sx, p.sy, r, r * (1.35f + 0.4f * nd->act + hot * 0.7f), col, glowing + hot * 0.4f);
        float light = 1.0f - (p.z - dist) * 0.13f;                /* farther away: darker */
        light = light > 1 ? 1 : light < 0.55f ? 0.55f : light;
        uint16_t body = mix(mix(BG_COL, node_col(&h[i], i, now), (int)(light * 32)), col, (int)(hot * 18));
        sphere(p.sx, p.sy, r, mix(body, 0xFFFF, (int)(fl * 22)));
    }
    if (i == H_ROUTER) {
        for (int ring = 0; ring < 2; ring++) {
            float tilt = ring ? 0.9f : -0.6f, a0 = spin * (ring ? 1.3f : -0.9f);
            v3 prev = { 0 };
            for (int s = 0; s <= 24; s++) {
                float a = s * 6.2831853f / 24, x = cosf(a) * 0.27f, z = sinf(a) * 0.27f;
                v3 v = { x * cosf(a0) - z * cosf(tilt) * sinf(a0), z * sinf(tilt), x * sinf(a0) + z * cosf(tilt) * cosf(a0) };
                if (s) seg3(prev, v, RGB565(255, 140, 120), 14);
                prev = v;
            }
        }
    }
    flare_star(p.sx, p.sy, r, fl, col);
    if (i == sel) ring2d(p.sx, p.sy, r + 7 + sinf(spin * 6) * 2, 0xFFFF, 28, 28);
}

/* one packet: a bright head with a streak behind it */
static void comet(const part_t *p, float big)
{
    v3 a = node[p->src].pos, c = control(p->src, p->dst), b = node[p->dst].pos;
    uint16_t col = TYPE_COL[p->type];
    float step = 0.035f + p->heat * 0.025f;
    int tail = p->heat > 0.5f ? 4 : 3;
    pt_t head = { 0 }, prev = { 0 };
    for (int k = 0; k <= tail; k++) {
        float t = p->t - k * step;
        if (t < 0) break;
        v3 pos = bez(a, c, b, t);
        float wide = 4 * t * (1 - t);
        pos.x += p->jx * wide; pos.y += p->jy * wide; pos.z -= p->jx * wide * 0.6f;
        pt_t s = project(pos);
        if (!s.ok) break;
        if (!k) head = s;
        else {
            stroke(prev.sx, prev.sy, s.sx, s.sy, col, 34 - k * 7, p->heat > 0.4f && k < 3 ? P_BOLD : P_LINE);
        }
        prev = s;
    }
    if (!head.ok) return;
    int r = (int)(p->size * 3.1f / head.z * big + 0.8f);
    glow_dot((int)head.sx, (int)head.sy, r < 2 ? 2 : r, col, 16);
    if (p->heat > 0.6f) glow_dot((int)head.sx, (int)head.sy, r / 2, 0xFFFF, 14);
}


/* move the packets on; each picture says how one of them looks */
static int packets(const host_t *h, float dt, void (*draw)(const part_t *))
{
    int flying = 0;
    for (int k = 0; k < NPART; k++) {
        part_t *p = &part[k];
        if (!p->used) continue;
        p->t += dt * p->speed;
        if (p->t >= 1 || !h[p->src].used || h[p->src].gen != p->sgen || !h[p->dst].used || h[p->dst].gen != p->dgen) {
            if (p->t >= 1 && h[p->dst].used) {
                node[p->dst].act = 1; node[p->dst].type = p->type;
                if (p->heat > 0.3f) impact(p->dst, p->heat, p->type);
            }
            p->used = false;
            continue;
        }
        if (p->t < 0) continue;
        draw(p);
        flying++;
    }
    return flying;
}

static void comet_planets(const part_t *p) { comet(p, sqrtf(zoom)); }

/* broadcasts as rings lying on a plane in space */
static void ripples3d(const host_t *h, float dt)
{
    for (int k = 0; k < NRIP; k++) {
        rip_t *r = &rip[k];
        if (!r->used) continue;
        r->t += dt * 1.1f;
        if (r->t >= 1 || !h[r->src].used || h[r->src].gen != r->sgen) { r->used = false; continue; }
        v3 c = node[r->src].pos, prev = { 0 };
        if (mode == V_TOWERS) c.y = -0.62f;
        float rad = 0.1f + r->t * 0.85f;
        int alpha = (int)((1 - r->t) * 26);
        for (int i = 0; i <= 20; i++) {
            float a = i * 6.2831853f / 20;
            v3 p = { c.x + cosf(a) * rad, c.y, c.z + sinf(a) * rad };
            if (i) seg3(prev, p, TYPE_COL[r->type], alpha);
            prev = p;
        }
    }
}

/* ---- picture 1: planets ---- */
static int draw_planets(const host_t *h, float dt, int64_t now)
{
    separate(h, dt);
    spawn(h);
    draw_floor(dt);

    /* links to the router */
    for (int i = 1; i < MAXH; i++) {
        if (!h[i].used) continue;
        float a = node[i].act;
        uint16_t c = mix(RGB565(70, 100, 160), TYPE_COL[node[i].type], (int)(a * 32));
        seg3(node[H_ROUTER].pos, node[i].pos, c, sel >= 0 && i != sel ? 5 : 8 + (int)(a * 10));
        if (node[i].heat > 0.22f && (sel < 0 || i == sel)) lightning(i, node[i].heat, TYPE_COL[node[i].type]);
    }
    ripples3d(h, dt);
    int flying = packets(h, dt, comet_planets);            /* the balls are painted over them */

    /* the balls, far to near */
    int order[MAXH], n = 0;
    float depth[MAXH];
    for (int i = 0; i < MAXH; i++) {
        node[i].sr = 0;
        if (!h[i].used) continue;
        depth[i] = project(node[i].pos).z;
        int k = n++;
        while (k > 0 && depth[order[k - 1]] < depth[i]) { order[k] = order[k - 1]; k--; }
        order[k] = i;
    }
    for (int q = 0; q < n; q++) draw_node(h, order[q], now);
    return flying;
}

/* ---- shared by the other pictures: everyone but the router gets an even share of a circle ---- */
static int spread(const host_t *h, float dt, int rank[MAXH])
{
    int n = 0;
    for (int i = 1; i < MAXH; i++) rank[i] = h[i].used ? n++ : -1;
    for (int i = 1; i < MAXH; i++) {
        if (rank[i] < 0) continue;
        node_t *nd = &node[i];
        float want = rank[i] * 6.2831853f / n - 1.5707963f;       /* the Internet on top */
        if (!nd->placed) { nd->ang = want; nd->placed = true; }
        float d = remainderf(want - nd->ang, 6.2831853f);
        nd->ang += d * (1 - expf(-dt * 3.0f));
    }
    return n;
}

/* a device in the flat pictures */
static void flat_node(const host_t *h, int i, float x, float y, float r, int64_t now)
{
    node_t *nd = &node[i];
    float hot = nd->heat, fl = nd->flare;
    nd->sx = (int)lroundf(x); nd->sy = (int)lroundf(y); nd->sr = (int)lroundf(r);
    x += rnd() * hot * hot * 1.2f;
    y += rnd() * hot * hot * 1.2f;
    uint16_t col = TYPE_COL[nd->type];
    if (fl > 0.06f) halo(x, y, r * 0.5f, r * (1.5f + 2.3f * fl), col, fl);
    if (i == H_INTERNET) draw_globe((pt_t){ x, y, 1, true }, r);
    else {
        float glowing = nd->act > hot ? nd->act : hot;
        if (glowing > 0.08f) halo(x, y, r, r * (1.35f + 0.4f * nd->act + hot * 0.7f), col, glowing + hot * 0.4f);
        sphere(x, y, r, mix(mix(node_col(&h[i], i, now), col, (int)(hot * 18)), 0xFFFF, (int)(fl * 22)));
    }
    flare_star(x, y, r, fl, col);
    if (i == sel) ring2d(x, y, r + 7 + sinf(spin * 6) * 2, 0xFFFF, 28, 28);
}

/* a crackling line for a busy device */
static void bolt(float x0, float y0, float x1, float y1, float heat, uint16_t col)
{
    float px = x0, py = y0, amp = 4 + 14 * heat;
    uint16_t hot = mix(col, 0xFFFF, (int)(heat * 18));
    for (int k = 1; k <= 8; k++) {
        float x = x0 + (x1 - x0) * k / 8, y = y0 + (y1 - y0) * k / 8;
        if (k < 8) { x += rnd() * amp; y += rnd() * amp; }
        line(px, py, x, y, hot, (int)(heat * 28));
        px = x; py = y;
    }
}

static void ripples2d(const host_t *h, float dt)
{
    for (int k = 0; k < NRIP; k++) {
        rip_t *r = &rip[k];
        if (!r->used) continue;
        r->t += dt * 1.1f;
        if (r->t >= 1 || !h[r->src].used || h[r->src].gen != r->sgen) { r->used = false; continue; }
        if (node[r->src].sr > 0)
            ring2d(node[r->src].sx, node[r->src].sy, node[r->src].sr + 6 + r->t * 60, TYPE_COL[r->type], (int)((1 - r->t) * 24), 20);
    }
}

/* where the flat pictures are centred, and the size of one world unit of theirs */
static float mid_x, mid_y, dial, tun_x, tun_y;

static void packet_dot(float x, float y, int r, uint16_t col, float heat)
{
    glow_dot((int)x, (int)y, r < 2 ? 2 : r, col, 16);
    if (heat > 0.6f) glow_dot((int)x, (int)y, r / 2, 0xFFFF, 14);
}

/* ---- picture 2: radar ---- */
static void radar_point(const part_t *p, float t, float *x, float *y)
{
    int s = p->src, d = p->dst;
    float ax = node[s].sx, ay = node[s].sy, bx = node[d].sx, by = node[d].sy;
    if (s != H_ROUTER && d != H_ROUTER) {                        /* by way of the router */
        if (t < 0.5f) { bx = mid_x; by = mid_y; t *= 2; }
        else { ax = mid_x; ay = mid_y; t = t * 2 - 1; }
    }
    float dx = bx - ax, dy = by - ay, l = sqrtf(dx * dx + dy * dy) + 1;
    float lane = (5 + p->jx * 40) * 4 * t * (1 - t);             /* there and back keep apart */
    *x = ax + dx * t - dy / l * lane;
    *y = ay + dy * t + dx / l * lane;
}

static void comet_radar(const part_t *p)
{
    float x, y, px, py;
    radar_point(p, p->t, &x, &y);
    float back = p->t - 0.09f - p->heat * 0.07f;
    radar_point(p, back < 0 ? 0 : back, &px, &py);
    stroke(px, py, x, y, TYPE_COL[p->type], 24, p->heat > 0.4f ? P_BOLD : P_LINE);
    packet_dot(x, y, p->size / 2 + 1, TYPE_COL[p->type], p->heat);
}

static int draw_radar(const host_t *h, float dt, int64_t now)
{
    static float sweep;
    int rank[MAXH];
    int n = spread(h, dt, rank);
    mid_x = vw * 0.5f + pan_x + shake_x;
    mid_y = (VIEW_TOP + VIEW_BOT) * 0.5f - 6 + pan_y + shake_y;
    float rx = fminf(380, vw * 0.40f) * zoom, ry = 208 * zoom;   /* a wide dial: the screen is wide */
    float turn = flat_turn;
    sweep = fmodf(sweep + dt * (1.6f + heat_all * 5.0f), 6.2831853f);

    uint16_t green = mix(RGB565(40, 190, 110), heat_col, (int)(heat_all * 22));
    for (int r = 1; r <= 4; r++) {
        float k = r * 0.27f, px = mid_x + rx * k, py = mid_y;
        for (int i = 1; i <= 40; i++) {
            float a = i * 6.2831853f / 40, x = mid_x + cosf(a) * rx * k, y = mid_y + sinf(a) * ry * k;
            line(px, py, x, y, green, r == 4 ? 14 : 8);
            px = x; py = y;
        }
    }
    for (int i = 0; i < 12; i++) {
        float a = turn + i * 6.2831853f / 12;
        line(mid_x, mid_y, mid_x + cosf(a) * rx * 1.08f, mid_y + sinf(a) * ry * 1.08f, green, 5);
    }
    for (int i = 0; i < 16; i++) {                               /* the sweep and its afterglow */
        float a = sweep - i * 0.035f;
        stroke(mid_x, mid_y, mid_x + cosf(a) * rx * 1.08f, mid_y + sinf(a) * ry * 1.08f, green, 28 - i * 28 / 16, i ? P_LINE : P_BOLD);
    }

    /* positions first: links and packets need them */
    for (int i = 0; i < MAXH; i++) {
        node[i].sr = 0;
        if (!h[i].used) continue;
        float x = mid_x, y = mid_y, r = 22;
        if (i != H_ROUTER) {
            float a = node[i].ang + turn, k = n > 12 ? (rank[i] & 1 ? 0.66f : 1.0f) : 0.9f;
            x += cosf(a) * rx * k;
            y += sinf(a) * ry * k;
            float passed = fmodf(sweep - a + 62.831853f, 6.2831853f);    /* lights up as the beam goes by */
            if (passed < 0.25f && node[i].act < 0.45f) node[i].act = 0.45f;
            r = (i == H_INTERNET ? 26 : 9 + node[i].heat * 5 + node[i].act * 2) * sqrtf(zoom);
        }
        node[i].sx = (int)x; node[i].sy = (int)y; node[i].sr = (int)r;
    }
    for (int i = 1; i < MAXH; i++) {
        if (node[i].sr <= 0) continue;
        uint16_t c = TYPE_COL[node[i].type];
        line(mid_x, mid_y, node[i].sx, node[i].sy, mix(green, c, (int)(node[i].act * 32)), sel >= 0 && i != sel ? 4 : 6 + (int)(node[i].act * 12));
        if (node[i].heat > 0.22f && (sel < 0 || i == sel)) bolt(mid_x, mid_y, node[i].sx, node[i].sy, node[i].heat, c);
    }
    spawn(h);
    ripples2d(h, dt);
    int flying = packets(h, dt, comet_radar);
    for (int i = 0; i < MAXH; i++)
        if (node[i].sr > 0) flat_node(h, i, node[i].sx, node[i].sy, node[i].sr, now);
    return flying;
}

/* ---- picture 3: towers ---- */
#define FLOOR_Y (-0.62f)

static void tower(const host_t *h, int i, int64_t now)
{
    node_t *nd = &node[i];
    v3 top = nd->pos;
    float w = i == H_ROUTER ? 0.17f : 0.095f, height = top.y - FLOOR_Y, hot = nd->heat, fl = nd->flare;
    float quiet = now - h[i].last_seen > 120000000 && i > H_SELF;
    uint16_t base = quiet ? RGB565(62, 70, 90) : node_col(&h[i], i, now);
    uint16_t lit = TYPE_COL[nd->type];
    uint16_t cap = mix(mix(base, lit, (int)(fmaxf(nd->act, hot) * 30)), 0xFFFF, (int)(fl * 22));
    static const int8_t cx[4] = { -1, 1, 1, -1 }, cz[4] = { -1, -1, 1, 1 };
    pt_t lo[4], hi[4];
    int near = 0;
    for (int c = 0; c < 4; c++) {
        lo[c] = project((v3){ top.x + cx[c] * w, FLOOR_Y, top.z + cz[c] * w });
        hi[c] = project((v3){ top.x + cx[c] * w, top.y, top.z + cz[c] * w });
        if (!lo[c].ok || !hi[c].ok) return;
        if (lo[c].z < lo[near].z) near = c;
    }
    int left = (near + 3) & 3, right = (near + 1) & 3, dim = sel >= 0 && i != sel ? 14 : 28;

    int levels = (int)(height / 0.085f);                         /* stacked floors, coloured upwards */
    for (int l = 1; l < levels && l < 22; l++) {
        float f = (float)l / levels;
        uint16_t c = mix(base, cap, (int)(f * 32));
        float yl = FLOOR_Y + height * f;
        pt_t a = project((v3){ top.x + cx[left] * w, yl, top.z + cz[left] * w });
        pt_t b = project((v3){ top.x + cx[near] * w, yl, top.z + cz[near] * w });
        pt_t d = project((v3){ top.x + cx[right] * w, yl, top.z + cz[right] * w });
        if (!a.ok || !b.ok || !d.ok) continue;
        stroke(a.sx, a.sy, b.sx, b.sy, c, dim * 2 / 3, P_BOLD);
        stroke(b.sx, b.sy, d.sx, d.sy, c, dim / 3, P_BOLD);
    }
    line(lo[left].sx, lo[left].sy, hi[left].sx, hi[left].sy, base, dim);
    line(lo[near].sx, lo[near].sy, hi[near].sx, hi[near].sy, cap, dim);
    line(lo[right].sx, lo[right].sy, hi[right].sx, hi[right].sy, base, dim);
    for (int c = 0; c < 4; c++) {
        stroke(hi[c].sx, hi[c].sy, hi[(c + 1) & 3].sx, hi[(c + 1) & 3].sy, cap, dim + 4, P_BOLD);
        line(lo[c].sx, lo[c].sy, lo[(c + 1) & 3].sx, lo[(c + 1) & 3].sy, base, dim / 2);
    }

    pt_t t = project(top), mid = project((v3){ top.x, (top.y + FLOOR_Y) / 2, top.z });
    pt_t foot = project((v3){ top.x, FLOOR_Y, top.z });
    if (!t.ok || !mid.ok || !foot.ok) return;
    float half = fabsf(foot.sy - t.sy) / 2 + 6;
    nd->sx = (int)mid.sx; nd->sy = (int)mid.sy; nd->sr = (int)(half > 46 ? 46 : half);
    float r = w * focal / t.z;
    if (nd->act > 0.08f || hot > 0.08f) halo(t.sx, t.sy, r * 0.4f, r * (1.6f + hot * 1.4f), lit, fmaxf(nd->act, hot));
    if (i == H_INTERNET) draw_globe(t, r * 1.5f);
    else glow_dot((int)t.sx, (int)t.sy, (int)(r * 0.7f), cap, 14);
    flare_star(t.sx, t.sy, r, fl, lit);
    if (i == sel) ring2d(mid.sx, mid.sy, nd->sr + 10 + sinf(spin * 6) * 2, 0xFFFF, 28, 28);
}

static int draw_towers(const host_t *h, float dt, int64_t now)
{
    int rank[MAXH];
    int n = spread(h, dt, rank);
    for (int i = 0; i < MAXH; i++) {                             /* a device is as tall as it is busy */
        node[i].sr = 0;
        if (!h[i].used) continue;
        node_t *nd = &node[i];
        float height = 0.2f + nd->heat * 0.7f + nd->act * 0.12f + nd->flare * 0.14f;
        if (i == H_ROUTER) { nd->pos = (v3){ 0, FLOOR_Y + height + 0.2f, 0 }; continue; }
        float rad = n > 10 ? (rank[i] & 1 ? 1.35f : 2.3f) : 1.6f;
        if (i == H_INTERNET) height += 0.25f;
        nd->pos = (v3){ cosf(nd->ang) * rad, FLOOR_Y + height, sinf(nd->ang) * rad };
    }
    spawn(h);
    draw_floor(dt);
    ripples3d(h, dt);

    int order[MAXH], m = 0;
    float depth[MAXH];
    for (int i = 0; i < MAXH; i++) {
        if (!h[i].used) continue;
        depth[i] = project(node[i].pos).z;
        int k = m++;
        while (k > 0 && depth[order[k - 1]] < depth[i]) { order[k] = order[k - 1]; k--; }
        order[k] = i;
    }
    for (int q = 0; q < m; q++) tower(h, order[q], now);
    for (int i = 1; i < MAXH; i++)
        if (h[i].used && node[i].heat > 0.35f && (sel < 0 || i == sel)) lightning(i, node[i].heat, TYPE_COL[node[i].type]);
    return packets(h, dt, comet_planets);                        /* from roof to roof */
}

/* ---- picture 4: warp tunnel ---- */
/* depth u along the way to a device: 0 = at the rim, where the device is, 1 = far away at the router */
static void tunnel_point(int host, float u, float side, float *x, float *y, float *k)
{
    *k = (1 - u) / (1 + 2.4f * u);
    float dx = node[host].sx - mid_x, dy = node[host].sy - mid_y, l = sqrtf(dx * dx + dy * dy) + 1;
    *x = mid_x + dx * *k - dy / l * side * *k;
    *y = mid_y + dy * *k + dx / l * side * *k;
}

static void warp_point(const part_t *p, float t, float *x, float *y, float *k)
{
    float side = 7 + p->jx * 130;
    if (p->src == H_ROUTER) tunnel_point(p->dst, 1 - t, -side, x, y, k);
    else if (p->dst == H_ROUTER) tunnel_point(p->src, t, side, x, y, k);
    else if (t < 0.5f) tunnel_point(p->src, t * 2, side, x, y, k);
    else tunnel_point(p->dst, 2 - t * 2, -side, x, y, k);
}

static void comet_warp(const part_t *p)
{
    float x, y, k, px, py, pk, step = 0.05f + p->heat * 0.05f;
    warp_point(p, p->t, &x, &y, &k);
    uint16_t col = TYPE_COL[p->type];
    float hx = x, hy = y, hk = k;
    for (int i = 1; i <= 3; i++) {                               /* a long streak, thick when close */
        float t = p->t - i * step;
        if (t < 0) break;
        warp_point(p, t, &px, &py, &pk);
        stroke(x, y, px, py, col, 32 - i * 8, hk > 0.45f && i < 3 ? P_BOLD : P_LINE);
        x = px; y = py;
    }
    packet_dot(hx, hy, (int)(p->size * (0.25f + hk) * 0.9f * sqrtf(zoom) + 0.5f), col, p->heat);
}

static int draw_warp(const host_t *h, float dt, int64_t now)
{
    static float fly;
    int rank[MAXH];
    int n = spread(h, dt, rank);
    mid_x = vw * 0.5f + pan_x + shake_x;
    mid_y = (VIEW_TOP + VIEW_BOT) * 0.5f - 8 + pan_y + shake_y;
    tun_x = fminf(410, vw * 0.42f) * zoom;
    tun_y = 204 * zoom;
    fly = fmodf(fly + dt * (0.18f + heat_all * 1.1f), 1.0f);

    uint16_t ring = mix(RGB565(70, 90, 210), heat_col, (int)(heat_all * 26));
    for (int r = 0; r < 7; r++) {                                /* rings rushing towards the viewer */
        float u = 1 - fmodf((r + fly * 7) / 7.0f, 1.0f);
        float k = (1 - u) / (1 + 2.4f * u) * 1.12f;
        if (k < 0.03f) continue;
        float tw = u * 1.4f + spin * 0.03f;                      /* a slight twist */
        float px = mid_x + cosf(tw) * tun_x * k, py = mid_y + sinf(tw) * tun_y * k;
        for (int i = 1; i <= 24; i++) {
            float a = tw + i * 6.2831853f / 24, x = mid_x + cosf(a) * tun_x * k, y = mid_y + sinf(a) * tun_y * k;
            line(px, py, x, y, ring, (int)(4 + k * (12 + heat_all * 16)));
            px = x; py = y;
        }
    }

    float turn = flat_turn;
    for (int i = 0; i < MAXH; i++) {
        node[i].sr = 0;
        if (!h[i].used) continue;
        float x = mid_x, y = mid_y, r = 17 + heat_all * 6;
        if (i != H_ROUTER) {
            float a = node[i].ang + turn, k = n > 14 ? (rank[i] & 1 ? 0.76f : 1.0f) : 1.0f;
            x += cosf(a) * tun_x * k;
            y += sinf(a) * tun_y * k;
            r = (i == H_INTERNET ? 27 : 11 + node[i].heat * 6 + node[i].act * 2) * sqrtf(zoom);
        }
        node[i].sx = (int)x; node[i].sy = (int)y; node[i].sr = (int)r;
    }
    for (int i = 1; i < MAXH; i++) {
        if (node[i].sr <= 0) continue;
        uint16_t c = TYPE_COL[node[i].type];
        line(mid_x, mid_y, node[i].sx, node[i].sy, mix(RGB565(70, 90, 160), c, (int)(node[i].act * 32)), sel >= 0 && i != sel ? 3 : 5 + (int)(node[i].act * 9));
        if (node[i].heat > 0.3f && (sel < 0 || i == sel)) bolt(mid_x, mid_y, node[i].sx, node[i].sy, node[i].heat, c);
    }
    if (node[H_ROUTER].sr > 0)
        halo(mid_x, mid_y, 8, 40 + heat_all * 36, mix(RGB565(255, 90, 80), heat_col, (int)(heat_all * 24)), 0.6f + heat_all * 0.4f);
    spawn(h);
    ripples2d(h, dt);
    if (node[H_ROUTER].sr > 0) flat_node(h, H_ROUTER, mid_x, mid_y, node[H_ROUTER].sr, now);
    int flying = packets(h, dt, comet_warp);                     /* they fly over the core */
    for (int i = 1; i < MAXH; i++)
        if (node[i].sr > 0) flat_node(h, i, node[i].sx, node[i].sy, node[i].sr, now);
    return flying;
}

int view_frame(uint16_t *f, int fbi, float dt, const host_t *h)
{
    fb = f;
    int64_t now = esp_timer_get_time();
    if (dt > 0.1f) dt = 0.1f;

    nprim = ntext = nlut = 0;
    memset(nbin, 0, sizeof nbin);
    memset(now_mask, 0, sizeof now_mask);

    /* seats, activity */
    int far = 0;
    bool taken[MAXH] = { 0 };
    for (int i = 0; i < MAXH; i++) {
        node_t *n = &node[i];
        if (!h[i].used || n->gen != h[i].gen) { n->seat = -1; n->sr = 0; }
        if (h[i].used && n->seat >= 0) taken[n->seat] = true;
    }
    for (int i = 0; i < MAXH; i++) {
        node_t *n = &node[i];
        if (!h[i].used) continue;
        if (i == H_ROUTER || i == H_INTERNET) { n->base = n->pos = seat_pos(i, 0); n->gen = h[i].gen; }
        else {
            if (n->seat < 0) {
                int s = 0;
                while (s < MAXH - 1 && taken[s]) s++;
                n->seat = s;
                taken[s] = true;
                n->gen = h[i].gen;
                n->base = n->pos = n->off = (v3){ 0, 0, 0 };       /* new devices fly out of the router */
                n->act = 1;
                n->heat = n->flare = 0;
                n->spot = 0; n->named = n->placed = false;
            }
            v3 t = seat_pos(i, n->seat);
            float k = 1 - expf(-dt * 3.0f);
            n->base.x += (t.x - n->base.x) * k;
            n->base.y += (t.y - n->base.y) * k;
            n->base.z += (t.z - n->base.z) * k;
            if (n->seat > far) far = n->seat;
        }
        n->act *= expf(-dt * 2.2f);
        n->flare *= expf(-dt * 6.0f);
        float target = heat_of(h[i].tx_bps + h[i].rx_bps);
        n->heat += (target - n->heat) * (1 - expf(-dt * (target > n->heat ? 4.0f : 1.6f)));
        if (n->shock_wait > 0) n->shock_wait -= dt;
    }
    float top = 0;
    for (int i = 1; i < MAXH; i++)
        if (h[i].used && node[i].heat > top) { top = node[i].heat; heat_col = TYPE_COL[node[i].type]; }
    heat_all += (top - heat_all) * (1 - expf(-dt * 3.0f));
    float quake = heat_all > 0.6f ? (heat_all - 0.6f) * 2.5f : 0;  /* only a slight tremble */
    shake_x = rnd() * quake;
    shake_y = rnd() * quake;
    if (sel >= 0 && !h[sel].used) view_select(-1);

    /* camera */
    if (now - touched > 5000000 && !flat()) yaw += dt * 0.11f;
    spin += dt * (0.6f + heat_all * 4.0f);
    float rmax = far < 9 ? RING_R[0] : far < 24 ? RING_R[1] : RING_R[2];
    float want = fmaxf(rmax * 1.62f + 1.5f, 4.3f) + (mode == V_TOWERS ? 0.9f : 0);                /* any closer cuts off the Internet globe */
    dist += (want - dist) * (1 - expf(-dt * 1.5f));
    cy_ = cosf(yaw); sy_ = sinf(yaw); cp_ = cosf(pitch); sp_ = sinf(pitch);
    focal = FOCAL * zoom;
    horizon = mode == V_TOWERS ? 262 : 292;                   /* towers stand below the middle */

    int flying = mode == V_RADAR ? draw_radar(h, dt, now) : mode == V_TOWERS ? draw_towers(h, dt, now)
               : mode == V_WARP ? draw_warp(h, dt, now) : draw_planets(h, dt, now);

    /* shock rings around receivers that are being hammered */
    for (int k = 0; k < NSHOCK; k++) {
        shock_t *w = &shock[k];
        if (!w->used) continue;
        w->t += dt * 3.2f;
        node_t *nd = &node[w->host];
        if (w->t >= 1 || nd->sr <= 0) { w->used = false; continue; }
        float rr = nd->sr * (1.1f + w->t * (1.4f + w->heat * 2.2f));
        int alpha = (int)((1 - w->t) * (20 + w->heat * 14));
        ring2d(nd->sx, nd->sy, rr, w->col, alpha, 22);
        ring2d(nd->sx, nd->sy, rr - 2, mix(w->col, 0xFFFF, 14), alpha * 2 / 3, 22);
    }

    /* sparks */
    for (int k = 0; k < NSPARK; k++) {
        spark_t *q = &spark[k];
        if (q->t >= q->life) continue;
        q->t += dt;
        if (flat()) {
            q->v.y += dt * 500;
            q->p.x += q->v.x * dt; q->p.y += q->v.y * dt;
            float left = 1 - q->t / q->life;
            if (left > 0) line(q->p.x - q->v.x * 0.05f, q->p.y - q->v.y * 0.05f, q->p.x, q->p.y, q->col, (int)(left * 34));
            continue;
        }
        q->v.y -= dt * 3.0f;
        q->p.x += q->v.x * dt; q->p.y += q->v.y * dt; q->p.z += q->v.z * dt;
        v3 tailp = { q->p.x - q->v.x * 0.08f, q->p.y - q->v.y * 0.08f, q->p.z - q->v.z * 0.08f };
        float left = 1 - q->t / q->life;
        if (left > 0) seg3(tailp, q->p, q->col, (int)(left * 34));
    }
    labels(h, now, dt);
    render(fbi);
    return flying;
}

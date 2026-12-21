#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "board.h"
#include "r3d.h"

#define NPRIM  3600
#define NBIN   2400                             /* primitives per band */
#define NLUT   128
#define NTEXT  150
#define BAND   24
#define NBAND  ((VIEW_BOT - VIEW_TOP + BAND - 1) / BAND)
#define TROWS  ((VIEW_BOT - VIEW_TOP + 7) / 8)
#define FADE   70                               /* rows over which the fill of a hill fades out */

enum { P_LINE, P_GLOW, P_HALO, P_SPHERE, P_TEXT, P_BOLD, P_ARCH, P_RECT };
typedef struct { uint8_t kind, a; uint16_t col; int16_t p[6]; } prim_t;   /* p: quarter pixels */
#define Q(v) ((int16_t)((v) * 4.0f))
typedef struct { uint16_t *buf; int y0, y1; } band_t;

static uint16_t *fb;
static prim_t prim[NPRIM];
static uint16_t *bin;
static uint16_t nbin[NBAND];
static char (*ptext)[48];
static const font_t *pfont[NTEXT];
static uint16_t lut[NLUT][16];
static uint32_t lut_key[NLUT];
static int nprim, ntext, nlut, vw = LCD_W;
static uint64_t now_mask[TROWS], prev_mask[3][TROWS], todo[TROWS];
static bool full[3] = { true, true, true };
static __attribute__((aligned(64))) uint16_t band_buf[2][LCD_W * BAND];
static atomic_int next_band;
static TaskHandle_t helper;
static SemaphoreHandle_t helper_done;
static uint8_t *shade;
static uint8_t *glow[13];

uint16_t r3d_mix(uint16_t d, uint16_t s, int a)
{
    uint32_t dd = (d | ((uint32_t)d << 16)) & 0x07E0F81F, ss = (s | ((uint32_t)s << 16)) & 0x07E0F81F;
    uint32_t r = ((((ss - dd) * a) >> 5) + dd) & 0x07E0F81F;
    return r | (r >> 16);
}
#define mix r3d_mix

static void helper_task(void *arg);

void r3d_init(void)
{
    bin = heap_caps_malloc(NBAND * NBIN * sizeof *bin, MALLOC_CAP_SPIRAM);
    ptext = heap_caps_malloc(NTEXT * sizeof *ptext, MALLOC_CAP_SPIRAM);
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
}

void r3d_invalidate(void) { full[0] = full[1] = full[2] = true; }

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

static void stroke(float x0, float y0, float x1, float y1, uint16_t c, int alpha, int kind)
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
void r3d_line(float x0, float y0, float x1, float y1, uint16_t c, int alpha) { stroke(x0, y0, x1, y1, c, alpha, P_LINE); }
void r3d_bold(float x0, float y0, float x1, float y1, uint16_t c, int alpha) { stroke(x0, y0, x1, y1, c, alpha, P_BOLD); }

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

void r3d_glow(float cx, float cy, int r, uint16_t col, int k)
{
    if (r < 1) r = 1;
    if (r > 12) r = 12;
    k &= ~1;
    if (k <= 0) return;
    prim_t *p = add_prim(P_GLOW, (int)cx - r, (int)cy - r, (int)cx + r + 1, (int)cy + r + 1);
    if (p) { p->a = lut_for(col, k); p->col = col; p->p[0] = Q((int)cx); p->p[1] = Q((int)cy); p->p[2] = Q(r); }
}

void r3d_halo(float cx, float cy, float rin, float rout, uint16_t col, float k)
{
    if (rout > 90) rout = 90;
    if (k > 1) k = 1;
    prim_t *p = add_prim(P_HALO, (int)(cx - rout), (int)(cy - rout), (int)(cx + rout) + 1, (int)(cy + rout) + 1);
    if (p) { p->a = (int)(k * 24); p->col = col; p->p[0] = Q(cx); p->p[1] = Q(cy); p->p[2] = Q(rin); p->p[3] = Q(rout); }
}

void r3d_sphere(float cx, float cy, float r, uint16_t col)
{
    prim_t *p = add_prim(P_SPHERE, (int)(cx - r - 1), (int)(cy - r - 1), (int)(cx + r + 2), (int)(cy + r + 2));
    if (p) { p->col = col; p->p[0] = Q(cx); p->p[1] = Q(cy); p->p[2] = Q(r); }
}

void r3d_text(int x, int y, const font_t *f, const char *str, uint16_t col)
{
    if (ntext >= NTEXT || !str[0]) return;
    prim_t *p = add_prim(P_TEXT, x, y - 2, x + gfx_text_w(f, str) + 2, y + f->line_h + 2);
    if (!p) return;
    strlcpy(ptext[ntext], str, sizeof ptext[0]);
    pfont[ntext] = f;
    p->col = col; p->a = ntext++; p->p[0] = x; p->p[1] = y;
}
void r3d_text_c(int cx, int y, const font_t *f, const char *str, uint16_t col) { r3d_text(cx - gfx_text_w(f, str) / 2, y, f, str, col); }

void r3d_arch(float xa, float ya, float xb, float yb, float h, uint16_t c, int alpha)
{
    if (xb < xa) { float t = xa; xa = xb; xb = t; t = ya; ya = yb; yb = t; }
    if (xb - xa < 2 || xb - xa > 2000 || h < 1) return;
    float top = fminf(ya, yb) - h, bot = fmaxf(ya, yb);
    prim_t *p = add_prim(P_ARCH, (int)xa - 1, (int)top - 1, (int)xb + 2, (int)bot + 2);
    if (p) { p->col = c; p->a = alpha > 32 ? 32 : alpha; p->p[0] = Q(xa); p->p[1] = Q(ya); p->p[2] = Q(xb); p->p[3] = Q(yb); p->p[4] = Q(h); }
}

void r3d_rect(int x, int y, int w, int h, uint16_t c, int alpha)
{
    prim_t *p = add_prim(P_RECT, x, y, x + w, y + h);
    if (p) { p->col = c; p->a = alpha > 32 ? 32 : alpha; p->p[0] = x; p->p[1] = y; p->p[2] = w; p->p[3] = h; }
}

/* ---- composing (both cores, internal RAM) ---- */
static inline uint16_t add565(uint16_t d, uint16_t s)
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


static IRAM_ATTR void r_arch(const band_t *b, const prim_t *q)
{
    float xa = q->p[0] * 0.25f, ya = q->p[1] * 0.25f, xb = q->p[2] * 0.25f, yb = q->p[3] * 0.25f, h = q->p[4] * 0.25f;
    float inv = 1.0f / (xb - xa);
    int x0 = (int)xa, x1 = (int)xb;
    if (x0 < 0) x0 = 0;
    if (x1 >= vw) x1 = vw - 1;
    uint32_t ss = wide565(q->col);
    int a = q->a, step = (a << 16) / FADE;
    for (int x = x0; x <= x1; x++) {
        float t = (x - xa) * inv;
        if (t < 0 || t > 1) continue;
        int base = (int)(ya + (yb - ya) * t), top = base - (int)(h * 4 * t * (1 - t));
        int y = top < b->y0 ? b->y0 : top, end = base < b->y1 ? base : b->y1;
        int fade_end = top + FADE < end ? top + FADE : end;
        uint16_t *p = b->buf + (y - b->y0) * LCD_W + x;
        for (; y < fade_end; y++, p += LCD_W) blend(p, ss, a - (((y - top) * step) >> 16));
        if (!(x & 7))                                             /* faint ribs down to the floor */
            for (; y < end; y++, p += LCD_W) blend(p, ss, a >> 3);
    }
}

static IRAM_ATTR void r_rect(const band_t *b, const prim_t *q)
{
    int x0 = q->p[0], y0 = q->p[1], x1 = x0 + q->p[2], y1 = y0 + q->p[3];
    int ya = y0 < b->y0 ? b->y0 : y0, yb = y1 > b->y1 ? b->y1 : y1;
    uint32_t ss = wide565(q->col);
    for (int y = ya; y < yb; y++) {
        int cut = q->p[2] < 24 || q->p[3] < 24 ? 0 : y - y0 < 8 ? 8 - (y - y0) : y1 - 1 - y < 8 ? 8 - (y1 - 1 - y) : 0;
        cut = cut > 6 ? cut - 3 : cut / 2;                       /* rounded corners */
        int xa = x0 + cut < 0 ? 0 : x0 + cut, xe = x1 - cut > vw ? vw : x1 - cut;
        uint16_t *p = ROW(b, y);
        for (int x = xa; x < xe; x++) blend(p + x, ss, q->a);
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
            case P_ARCH: r_arch(&b, q); break;
            case P_RECT: r_rect(&b, q); break;
            default:
                gfx_text_band(b.buf, b.y0, b.y1, vw, q->p[0] + 1, q->p[1] + 1, pfont[q->a], ptext[q->a], 0);
                gfx_text_band(b.buf, b.y0, b.y1, vw, q->p[0], q->p[1], pfont[q->a], ptext[q->a], q->col);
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

void r3d_begin(int width)
{
    if (width != vw) { vw = width; r3d_invalidate(); }
    nprim = ntext = nlut = 0;
    memset(nbin, 0, sizeof nbin);
    memset(now_mask, 0, sizeof now_mask);
}

void r3d_end(uint16_t *f, int fbi) { fb = f; render(fbi); }

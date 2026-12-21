#include <math.h>
#include <string.h>
#include "esp_heap_caps.h"
#include <stdbool.h>
#include "gfx.h"

static uint16_t *fb;

void gfx_target(uint16_t *f) { fb = f; }

static inline uint16_t blend(uint16_t d, uint16_t s, int a)      /* a: 0..255 */
{
    int dr = d >> 11, dg = (d >> 5) & 63, db = d & 31;
    int sr = s >> 11, sg = (s >> 5) & 63, sb = s & 31;
    a += a >> 7;                                                  /* 0..256 */
    dr += ((sr - dr) * a) >> 8;
    dg += ((sg - dg) * a) >> 8;
    db += ((sb - db) * a) >> 8;
    return (uint16_t)((dr << 11) | (dg << 5) | db);
}

static inline void px(int x, int y, uint16_t c, int a)
{
    if (x < 0 || y < 0 || x >= LCD_W || y >= LCD_H || a <= 0) return;
    uint16_t *p = fb + (size_t)y * LCD_W + x;
    *p = a >= 250 ? c : blend(*p, c, a);
}

void gfx_fill(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    if (w <= 0 || h <= 0) return;
    uint32_t cc = ((uint32_t)c << 16) | c;
    for (int j = 0; j < h; j++) {
        uint16_t *p = fb + (size_t)(y + j) * LCD_W + x;
        int n = w;
        if ((uintptr_t)p & 2) { *p++ = c; n--; }
        uint32_t *q = (uint32_t *)p;
        for (int i = n >> 1; i; i--) *q++ = cc;
        if (n & 1) *(uint16_t *)q = c;
    }
}

void gfx_round(int x, int y, int w, int h, int r, uint16_t c)
{
    if (r * 2 > h) r = h / 2;
    if (r * 2 > w) r = w / 2;
    gfx_fill(x, y + r, w, h - 2 * r, c);
    for (int j = 0; j < r; j++) {
        float dy = r - j - 0.5f;
        float ex = r - sqrtf((float)r * r - dy * dy);             /* how far the curve cuts in on this row */
        int in = (int)ex;
        int a = (int)((1.0f - (ex - in)) * 255);
        for (int side = 0; side < 2; side++) {
            int yy = side ? y + h - 1 - j : y + j;
            gfx_fill(x + in + 1, yy, w - 2 * (in + 1), 1, c);
            px(x + in, yy, c, a);
            px(x + w - 1 - in, yy, c, a);
        }
    }
}

/* ---- text ---- */
static int utf8_next(const char **pp)
{
    const unsigned char *p = (const unsigned char *)*pp;
    int c = *p++, extra = 0;
    if (c >= 0xF0) { c &= 0x07; extra = 3; }
    else if (c >= 0xE0) { c &= 0x0F; extra = 2; }
    else if (c >= 0xC0) { c &= 0x1F; extra = 1; }
    else if (c >= 0x80) c = '?';
    while (extra-- > 0) {
        if ((*p & 0xC0) != 0x80) { c = '?'; break; }
        c = (c << 6) | (*p++ & 0x3F);
    }
    *pp = (const char *)p;
    return c;
}

static const glyph_t *find(const font_t *f, int cp)
{
    int lo = 0, hi = f->n - 1;                                    /* glyphs are sorted by code point */
    while (lo <= hi) {
        int m = (lo + hi) / 2;
        if (f->g[m].cp == cp) return &f->g[m];
        if (f->g[m].cp < cp) lo = m + 1; else hi = m - 1;
    }
    return NULL;
}

static const glyph_t *glyph_or_q(const font_t *f, int cp)
{
    const glyph_t *g = find(f, cp);
    return g ? g : find(f, '?');
}

int gfx_text_w(const font_t *f, const char *t)
{
    int n = 0;
    while (*t) { const glyph_t *g = glyph_or_q(f, utf8_next(&t)); if (g) n += g->adv; }
    return n;
}

static void draw_glyph(int x, int y, const font_t *f, const glyph_t *g, uint16_t c)
{
    const uint8_t *src = f->d + g->off;
    int gx = x + g->xoff, gy = y + g->yoff;
    for (int r = 0; r < g->h; r++, src += g->w) {
        int yy = gy + r;
        if (yy < 0 || yy >= LCD_H) continue;
        uint16_t *row = fb + (size_t)yy * LCD_W;
        for (int i = 0; i < g->w; i++) {
            int a = src[i], xx = gx + i;
            if (!a || xx < 0 || xx >= LCD_W) continue;
            row[xx] = a >= 250 ? c : blend(row[xx], c, a);
        }
    }
}

int gfx_text(int x, int y, const font_t *f, const char *t, uint16_t c)
{
    int x0 = x;
    while (*t) {
        const glyph_t *g = glyph_or_q(f, utf8_next(&t));
        if (!g) continue;
        draw_glyph(x, y, f, g, c);
        x += g->adv;
    }
    return x - x0;
}

void gfx_text_r(int xr, int y, const font_t *f, const char *t, uint16_t c) { gfx_text(xr - gfx_text_w(f, t), y, f, t, c); }
void gfx_text_c(int cx, int y, const font_t *f, const char *t, uint16_t c) { gfx_text(cx - gfx_text_w(f, t) / 2, y, f, t, c); }

int gfx_text_fit(int x, int y, int maxw, const font_t *f, const char *t, uint16_t c)
{
    if (gfx_text_w(f, t) <= maxw) return gfx_text(x, y, f, t, c);
    const glyph_t *dot = find(f, '.');
    int limit = maxw - (dot ? 3 * dot->adv : 0), used = 0;
    while (*t) {
        const glyph_t *g = glyph_or_q(f, utf8_next(&t));
        if (!g) continue;
        if (used + g->adv > limit) break;
        draw_glyph(x + used, y, f, g, c);
        used += g->adv;
    }
    return used + gfx_text(x + used, y, f, "...", c);
}

/* text into a buffer holding the screen rows y0..y1-1; safe to call from both cores */
void gfx_text_band(uint16_t *buf, int y0, int y1, int xmax, int x, int y, const font_t *f, const char *t, uint16_t c)
{
    while (*t) {
        const glyph_t *g = glyph_or_q(f, utf8_next(&t));
        if (!g) continue;
        const uint8_t *src = f->d + g->off;
        int gx = x + g->xoff, gy = y + g->yoff;
        for (int r = 0; r < g->h; r++, src += g->w) {
            int yy = gy + r;
            if (yy < y0 || yy >= y1) continue;
            uint16_t *row = buf + (yy - y0) * LCD_W;
            for (int i = 0; i < g->w; i++) {
                int a = src[i], xx = gx + i;
                if (!a || xx < 0 || xx >= xmax) continue;
                row[xx] = a >= 250 ? c : blend(row[xx], c, a);
            }
        }
        x += g->adv;
    }
}

/* ---- gauges ---- */
static inline float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

typedef struct { int32_t off; uint16_t ang; uint8_t cov; } ringpx_t;
typedef struct { int r_out, r_in, n; ringpx_t *p; } ringtab_t;

/* per pixel: position, angle (1/100 degree from the start of the arc) and coverage - computed once per size */
static const ringtab_t *ring_table(int r_out, int r_in)
{
    static ringtab_t tab[3];
    ringtab_t *t = NULL;
    for (int i = 0; i < 3; i++) {
        if (tab[i].r_out == r_out && tab[i].r_in == r_in) return &tab[i];
        if (!t && !tab[i].p) t = &tab[i];
    }
    if (!t) return NULL;
    int side = 2 * r_out + 2;
    ringpx_t *p = heap_caps_malloc(side * side * sizeof *p, MALLOC_CAP_SPIRAM);
    if (!p) return NULL;
    int n = 0;
    for (int dy = -r_out - 1; dy <= r_out; dy++) {
        float fy = dy + 0.5f;
        for (int dx = -r_out - 1; dx <= r_out; dx++) {
            float fx = dx + 0.5f, d = sqrtf(fx * fx + fy * fy);
            float cov = clamp01(r_out - d + 0.5f) * clamp01(d - r_in + 0.5f);
            if (cov <= 0) continue;
            float a = atan2f(fy, fx) * 57.29578f - 135.0f;        /* 0 at bottom left, clockwise */
            if (a < 0) a += 360.0f;
            if (a > 270.0f) continue;
            p[n++] = (ringpx_t){ dy * LCD_W + dx, (uint16_t)(a * 100), (uint8_t)(cov * 255) };
        }
    }
    *t = (ringtab_t){ r_out, r_in, n, p };
    return t;
}

void gfx_ring(int cx, int cy, int r_out, int r_in, float frac, uint16_t c, uint16_t track, uint16_t bg)
{
    const ringtab_t *t = ring_table(r_out, r_in);
    if (!t) return;
    int end = (int)(clamp01(frac) * 27000.0f);
    uint16_t *base = fb + (size_t)cy * LCD_W + cx;
    for (int i = 0; i < t->n; i++) {
        const ringpx_t *p = &t->p[i];
        uint16_t col = p->ang <= end ? c : track;
        base[p->off] = p->cov >= 250 ? col : blend(bg, col, p->cov);
    }
}

void gfx_bar(int x, int y, int w, int h, float frac, uint16_t c, uint16_t track)
{
    gfx_round(x, y, w, h, h / 2, track);
    int fw = (int)(clamp01(frac) * w + 0.5f);
    if (fw > 0) gfx_round(x, y, fw < h ? h : fw, h, h / 2, c);
}

void gfx_graph(int x, int y, int w, int h, const float *v, int n, int cap, float max, uint16_t c, int bg)
{
    static int16_t top[LCD_W], lo[LCD_W], hi[LCD_W];
    if (w > LCD_W) w = LCD_W;
    float per_col = (float)cap / w;                               /* samples per pixel column */
    int prev = -1;
    for (int col = 0; col < w; col++) {
        /* average the samples that fall on this column; the newest sample is at the right edge */
        float back0 = (w - 1 - col) * per_col, back1 = back0 + per_col;
        int i1 = n - 1 - (int)back0, i0 = n - (int)back1;
        if (i0 > i1) i0 = i1;
        if (i1 < 0 || n < 2 || max <= 0) { top[col] = h; lo[col] = h; hi[col] = -1; prev = -1; continue; }
        if (i0 < 0) i0 = 0;
        float sum = 0;
        for (int i = i0; i <= i1; i++) sum += v[i];
        int yy = h - 1 - (int)(clamp01(sum / (i1 - i0 + 1) / max) * (h - 1));
        int a = prev < 0 ? yy : prev;
        top[col] = yy;
        lo[col] = a < yy ? a : yy;
        hi[col] = (a < yy ? yy : a) + 1;
        prev = yy;
    }
    for (int j = 0; j < h; j++) {
        uint16_t *p = fb + (size_t)(y + j) * LCD_W + x;
        bool grid = j == 0 || j == (h - 1) / 2 || j == h - 1;       /* 0 / 50 / 100 % lines */
        uint16_t back = grid ? RGB565(45, 54, 72) : (uint16_t)bg, area = blend(back, c, 55);
        for (int col = 0; col < w; col++) {
            if (j >= lo[col] && j <= hi[col]) p[col] = c;
            else if (bg >= 0) p[col] = j > top[col] ? area : back;
        }
    }
}

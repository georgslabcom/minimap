#define _POSIX_C_SOURCE 199309L
/* render a view into a PPM image (lines), print labels and timing; for tests on the PC */
#include <math.h>
#include <string.h>

#include <time.h>
#include "host_io.h"

#define W 900
#define H 700
static uint8_t img[H][W][3];
static const uint8_t fill[15][3] = {{232,146,162},{249,178,156},{252,214,164},{247,250,191},{255,255,255},
    {232,146,162},{249,178,156},{252,214,164},{247,250,191},{255,255,255},{255,255,255},{255,255,255},
    {237,237,237},{255,255,255},{221,221,221}};
static const uint8_t casing[15][3] = {{194,78,107},{200,78,47},{160,107,0},{112,125,5},{143,143,143},
    {194,78,107},{200,78,47},{160,107,0},{112,125,5},{143,143,143},{181,181,181},{181,181,181},
    {196,196,196},{196,196,196},{170,170,170}};

static void dot(int x, int y, int r, const uint8_t *c)
{
    for (int yy = y - r; yy <= y + r; yy++)
        for (int xx = x - r; xx <= x + r; xx++)
            if (xx >= 0 && yy >= 0 && xx < W && yy < H && (xx - x) * (xx - x) + (yy - y) * (yy - y) <= r * r + r)
                memcpy(img[yy][xx], c, 3);
}

static int nodraw;
static void line(void *u, int16_t x0, int16_t y0, int16_t x1, int16_t y1, const mm_style *st)
{
    (void)u;
    if (nodraw) return;
    const uint8_t *c = st->pass == MM_PASS_CASING ? casing[st->cls] : st->pass == MM_PASS_THIN ? casing[st->cls] : fill[st->cls];
    int r = (int)(st->width / 2);
    int dx = abs(x1 - x0), dy = -abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx + dy;
    for (;;) {
        dot(x0, y0, r, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static FILE *labels_out;
static void text(void *u, const char *t, int16_t x, int16_t y, float ang, const mm_style *st)
{
    (void)u; (void)st;
    fprintf(labels_out, "%d\t%d\t%.1f\t%s\n", x, y, ang, t);
}

int main(int argc, char **argv)
{
    if (argc < 6) { fprintf(stderr, "usage: mm_render_ppm out.ppm labels.txt lon lat zoom file.mmap [more.mmap]\n"); return 1; }
    static mm_map maps[8];
    mm_map *mp[8];
    int n = 0;
    for (int i = 6; i < argc && n < 8; i++, n++) {
        int e = host_open(&maps[n], argv[i], 1);
        if (e) { fprintf(stderr, "open %s failed %d\n", argv[i], e); return 1; }
        mp[n] = &maps[n];
    }
    labels_out = fopen(argv[2], "w");
    mm_view v = {atof(argv[3]), atof(argv[4]), (float)atof(argv[5]), W, H, -1};
    mm_draw d = {line, text, NULL, 1, 6, 10};
    static mm_render_mem mem;
    mm_render_stats st;
    /* MM_CACHE_KB=n: render through a tile cache; MM_FRAMES=k: render k times (warm cache) */
    static mm_cache cache;
    mm_cache *cp = NULL;
    if (getenv("MM_CACHE_KB")) {
        uint32_t kb = (uint32_t)atoi(getenv("MM_CACHE_KB"));
        mm_cache_init(&cache, malloc(kb * 1024u), kb * 1024u);
        cp = &cache;
    }
    int frames = getenv("MM_FRAMES") ? atoi(getenv("MM_FRAMES")) : 1;
    nodraw = getenv("MM_NODRAW") != NULL;      /* measure the driver alone */
    int e = 0;
    double ms = 0;
    for (int f = 0; f < frames; f++) {
        memset(img, 0xf0, sizeof img);
        if (labels_out) { fclose(labels_out); labels_out = fopen(argv[2], "w"); }
        struct timespec a, b;
        clock_gettime(CLOCK_MONOTONIC, &a);
        e = mm_render_cached(mp, n, &v, &d, &mem, &st, cp);
        clock_gettime(CLOCK_MONOTONIC, &b);
        ms = (b.tv_sec - a.tv_sec) * 1000.0 + (b.tv_nsec - a.tv_nsec) / 1e6;   /* last frame */
    }
    if (cp)
        fprintf(stderr, "cache: %u hits, %u misses, %u fallbacks, %u tiles, %u bytes\n", (unsigned)cp->hits,
                (unsigned)cp->misses, (unsigned)cp->fallbacks, (unsigned)cp->n, (unsigned)cp->used);
    /* decode-only timing (no drawing): render again with an empty line callback */
    mm_draw nd = d; nd.line = (void (*)(void *, int16_t, int16_t, int16_t, int16_t, const mm_style *))0;
    (void)nd;
    static const char *const how[4] = {"no cache", "through the cache", "cache not used: too many tiles",
                                       "cache too small for the frame"};
    printf("render %d: %u tiles, %u pieces, %u lines, %u labels, %.1f ms (incl. pixel drawing), %.2f m/px; "
           "last frame: %u tile decodes, %s\n",
           e, st.tiles, st.pieces, st.lines, st.labels, ms, mm_view_mpp(&v), st.decodes, how[st.cache & 3]);
    FILE *f = fopen(argv[1], "wb");
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    fwrite(img, 1, sizeof img, f);
    fclose(f);
    fclose(labels_out);
    return e;
}

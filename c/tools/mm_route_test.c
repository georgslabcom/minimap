#define _POSIX_C_SOURCE 199309L
/* route test: reads "lon0 lat0 lon1 lat1" lines from stdin, prints one result line each.
 *   mm_route_test cache_kb file.mmap [more.mmap]      (work memory: half of the cache) */
#include <string.h>
#include <time.h>
#include "host_io.h"

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: mm_route_test cache_kb map.mmap [...]\n"); return 1; }
    static mm_map maps[8];
    mm_map *mp[8];
    int n = 0;
    for (int i = 2; i < argc && n < 8; i++) {
        if (host_open(&maps[n], argv[i], 1)) { fprintf(stderr, "open %s failed\n", argv[i]); return 1; }
        mp[n] = &maps[n];
        n++;
    }
    uint32_t kb = (uint32_t)atoi(argv[1]);
    uint32_t work_kb = getenv("MM_WORK_KB") ? (uint32_t)atoi(getenv("MM_WORK_KB")) : 0;
    int cold = getenv("MM_COLD") != NULL;      /* empty cache before each route */
    static mm_cache cache;
    mm_cache_init(&cache, malloc(kb * 1024u), kb * 1024u);
    static mm_route_pt pts[20000];
    mm_route r;
    r.pt = pts;
    r.cap = 20000;
    double a, b, c, d;
    while (scanf("%lf %lf %lf %lf", &a, &b, &c, &d) == 4) {
        struct timespec t0, t1;
        if (cold) mm_cache_clear(&cache);
        clock_gettime(CLOCK_MONOTONIC, &t0);
        uint32_t h0 = cache.hits, m0 = cache.misses;
        mm_route_opts opt = {NULL, 0, 0, 0, 0, 0, NULL, NULL};
        if (getenv("MM_FAR_M")) opt.far_m = (float)atof(getenv("MM_FAR_M"));
        if (getenv("MM_MID_M")) opt.mid_m = (float)atof(getenv("MM_MID_M"));
        if (getenv("MM_WEIGHT")) opt.weight = (float)atof(getenv("MM_WEIGHT"));
        int e = mm_route_find(mp, n, a, b, c, d, &opt, &cache, NULL, work_kb * 1024u, &r);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        double ms = (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
        printf("%d %.3f %.1f %u %u %u %u %u %u %.2f", e, r.time_s, r.length_m, r.n, r.nodes, r.node_cap,
               r.expanded, r.tile_visits, r.attempts, ms);
        printf(" | %u %u", cache.hits - h0, cache.misses - m0);
        if (r.n)
            printf(" | %d %d %d %d", pts[0].x, pts[0].y, pts[r.n - 1].x, pts[r.n - 1].y);
        printf("\n");
        fflush(stdout);
    }
    fprintf(stderr, "cache %u hits %u misses %u fallbacks, ctx %u bytes\n", cache.hits, cache.misses,
            cache.fallbacks, mm_route_static_size());
    return 0;
}

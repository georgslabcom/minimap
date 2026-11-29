#define _POSIX_C_SOURCE 199309L
/* route test: reads "lon0 lat0 lon1 lat1 [course]" lines from stdin, prints one result line each.
 *   mm_route_test cache_kb file.mmap [more.mmap]
 * Work memory and the route itself live in the cache (MM_WORK_KB=n limits the work memory).
 * With a course (direction of travel at the start, degrees clockwise from north) the start
 * is first put on a road that runs that way, as for a route requested while driving, and
 * handed to the search (mm_route_opts.start). MM_START_M = radius for that in metres
 * (default 50), MM_UTURN_S = mm_route_opts.uturn_s. MM_SPEED = km/h per road class
 * (mm_route_opts.speed_kmh), comma separated; 0 or left out = the class is not used.
 * Output: error time_s length_m points nodes node_cap expanded tile_visits attempts ms |
 *         cache hits misses | first and last point (x y x y) | 1 if the route begins with a
 *         turn-around (these two groups only if there is a route) | hierarchy of the last
 *         attempt: times widened, times narrowed (always the last two values)
 * MM_NEAR_M, MM_MID_M, MM_FAR_M set the hierarchy the search starts with, MM_WEIGHT the
 * search weight, MM_COLD=1 empties the cache before each route. */
#include <math.h>
#include <string.h>
#include <time.h>
#include "host_io.h"
#include "../minimap_route.h"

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
    double start_m = getenv("MM_START_M") ? atof(getenv("MM_START_M")) : 50.0;
    static mm_cache cache;
    mm_cache_init(&cache, malloc(kb * 1024u), kb * 1024u);
    mm_route r;
    char line[256];
    while (fgets(line, sizeof line, stdin)) {
        double a, b, c, d;
        float course = -1.0f;
        if (sscanf(line, "%lf %lf %lf %lf %f", &a, &b, &c, &d, &course) < 4)
            continue;
        struct timespec t0, t1;
        if (cold) mm_cache_clear(&cache);
        clock_gettime(CLOCK_MONOTONIC, &t0);
        uint32_t h0 = cache.hits, m0 = cache.misses;
        mm_route_opts opt = {NULL, 0, 0, 0, 0, 0, NULL, NULL, work_kb * 1024u, NULL, 0};
        if (getenv("MM_NEAR_M")) opt.near_m = (float)atof(getenv("MM_NEAR_M"));
        if (getenv("MM_FAR_M")) opt.far_m = (float)atof(getenv("MM_FAR_M"));
        if (getenv("MM_MID_M")) opt.mid_m = (float)atof(getenv("MM_MID_M"));
        if (getenv("MM_WEIGHT")) opt.weight = (float)atof(getenv("MM_WEIGHT"));
        if (getenv("MM_UTURN_S")) opt.uturn_s = (float)atof(getenv("MM_UTURN_S"));
        uint8_t speed[MM_CLASS_COUNT] = {0};
        if (getenv("MM_SPEED")) {
            const char *p = getenv("MM_SPEED");
            for (int i = 0; i < MM_CLASS_COUNT && p; i++) {
                speed[i] = (uint8_t)atoi(p);
                p = strchr(p, ',');
                if (p) p++;
            }
            opt.speed_kmh = speed;
        }
        mm_road_pt start;
        int e = MM_OK;
        memset(&r, 0, sizeof r);
        if (course >= 0.0f) {
            /* the start with its direction of travel onto the road, in file units */
            int bits = maps[0].h.coord_bits;
            double unit_m = 40075016.686 * cos(b * 3.14159265358979 / 180.0) / (double)(1u << bits);
            float rad = course * 3.14159265f / 180.0f;
            mm_snap_opts so = {0, sinf(rad), -cosf(rad), 0.0f};
            uint32_t wx, wy;
            mm_lonlat_to_world(a, b, &wx, &wy);
            e = mm_snap(mp, n, (int32_t)(wx >> (32 - bits)), (int32_t)(wy >> (32 - bits)), (float)(start_m / unit_m), &so,
                        &cache, &start);
            opt.start = &start;
        }
        if (!e)
            e = mm_route_find(mp, n, a, b, c, d, &opt, &cache, &r);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        double ms = (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
        printf("%d %.3f %.1f %u %u %u %u %u %u %.2f", e, r.time_s, r.length_m, r.n, r.nodes, r.node_cap,
               r.expanded, r.tile_visits, r.attempts, ms);
        printf(" | %u %u", cache.hits - h0, cache.misses - m0);
        if (r.n)
            printf(" | %d %d %d %d | %u", r.pt[0].x, r.pt[0].y, r.pt[r.n - 1].x, r.pt[r.n - 1].y, r.uturn);
        printf(" | %u %u\n", r.widened, r.narrowed);
        fflush(stdout);
    }
    fprintf(stderr, "cache %u hits %u misses %u fallbacks, ctx %u bytes\n", cache.hits, cache.misses,
            cache.fallbacks, mm_route_static_size());
    return 0;
}

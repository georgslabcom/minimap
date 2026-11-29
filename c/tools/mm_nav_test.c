#define _POSIX_C_SOURCE 199309L
/* navigation test: reads lines from stdin and prints one result line for each fix.
 *   mm_nav_test cache_kb file.mmap [more.mmap]          cache_kb 0 = without a tile cache
 *
 * Input lines:
 *   lon lat speed course [time_ms]       a GPS fix (speed m/s, course degrees, -1 = not known)
 *   route lon0 lat0 lon1 lat1            search a route (needs a cache) and follow it with the
 *                                        fixes after this line; prints "R error points length_m
 *                                        time_s" and one "P x y sagitta" line per route point
 *   restart                              follow the route from its start again, as after a new search
 *   route off                            back to placing each fix on the road
 *
 * Output per fix, placing it on the road (mm_nav_snap):
 *   error flags lon lat dist_m bearing | class oneway name along |
 *   map tx ty piece element t x y | ax ay bx by la lb
 * Output per fix, following a route (mm_nav_route_follow):
 *   F error flags lon lat dist_m bearing | index done_m left_m left_s
 *
 * Options from the environment: MM_NAV_RADIUS (metres), MM_NAV_SPEED (lowest speed with a
 * usable course, m/s), MM_NAV_ANGLE (degrees), MM_NAV_OFF_M, MM_NAV_OFF_S, MM_NAV_ARRIVE_M. */
#include <string.h>
#include <time.h>
#include "host_io.h"
#include "../minimap_nav.h"

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: mm_nav_test cache_kb map.mmap [...]\n"); return 1; }
    static mm_map maps[16];
    mm_map *mp[16];
    int n = 0;
    for (int i = 2; i < argc && n < 16; i++) {
        if (host_open(&maps[n], argv[i], 1)) { fprintf(stderr, "open %s failed\n", argv[i]); return 1; }
        mp[n] = &maps[n];
        n++;
    }
    uint32_t kb = (uint32_t)atoi(argv[1]);
    static mm_cache cache;
    if (kb)
        mm_cache_init(&cache, malloc(kb * 1024u), kb * 1024u);
    mm_nav_opts opt = {0, 0, 0, 0, 0, 0, 0};
    if (getenv("MM_NAV_RADIUS")) opt.radius_m = (float)atof(getenv("MM_NAV_RADIUS"));
    if (getenv("MM_NAV_SPEED")) opt.min_speed = (float)atof(getenv("MM_NAV_SPEED"));
    if (getenv("MM_NAV_ANGLE")) opt.max_angle = (float)atof(getenv("MM_NAV_ANGLE"));
    if (getenv("MM_NAV_OFF_M")) opt.off_route_m = (float)atof(getenv("MM_NAV_OFF_M"));
    if (getenv("MM_NAV_OFF_S")) opt.off_route_s = (float)atof(getenv("MM_NAV_OFF_S"));
    if (getenv("MM_NAV_ARRIVE_M")) opt.arrive_m = (float)atof(getenv("MM_NAV_ARRIVE_M"));
    static mm_route route;
    static mm_nav_route nav;
    int following = 0;
    char line[256];
    double total_ms = 0;
    unsigned fixes = 0;
    while (fgets(line, sizeof line, stdin)) {
        if (!strncmp(line, "route off", 9)) {
            following = 0;
            continue;
        }
        if (!strncmp(line, "restart", 7)) {
            mm_nav_route_start(&nav, &route);
            continue;
        }
        if (!strncmp(line, "route ", 6)) {
            double a, b, c, d;
            int e = sscanf(line + 6, "%lf %lf %lf %lf", &a, &b, &c, &d) == 4 && kb ?
                    mm_route_find(mp, n, a, b, c, d, NULL, &cache, &route) : MM_E_LIMIT;
            printf("R %d %u %.3f %.3f\n", e, e ? 0 : route.n, e ? 0.0 : (double)route.length_m, e ? 0.0 : (double)route.time_s);
            for (uint32_t i = 0; !e && i < route.n; i++)
                printf("P %d %d %.9g\n", route.pt[i].x, route.pt[i].y, (double)route.pt[i].s);
            following = !e && mm_nav_route_start(&nav, &route) == MM_OK;
            continue;
        }
        mm_nav_fix fix = {0, 0, -1.0f, -1.0f, 0};
        unsigned long long t = 0;
        if (sscanf(line, "%lf %lf %f %f %llu", &fix.lon, &fix.lat, &fix.speed, &fix.course, &t) < 4)
            continue;
        fix.time_ms = t;
        struct timespec t0, t1;
        if (following) {
            mm_nav_progress g;
            clock_gettime(CLOCK_MONOTONIC, &t0);
            int e = mm_nav_route_follow(&nav, &route, &fix, &opt, &g);
            clock_gettime(CLOCK_MONOTONIC, &t1);
            total_ms += (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
            fixes++;
            if (e)
                printf("F %d\n", e);
            else
                printf("F 0 %u %.8f %.8f %.3f %.3f | %u %.2f %.2f %.2f\n", g.flags, g.lon, g.lat, (double)g.dist_m,
                       (double)g.bearing, g.index, (double)g.done_m, (double)g.left_m, (double)g.left_s);
            continue;
        }
        mm_nav_pos p;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        int e = mm_nav_snap(mp, n, &fix, &opt, kb ? &cache : NULL, &p);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        total_ms += (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
        fixes++;
        if (e) {
            printf("%d\n", e);
            continue;
        }
        const mm_road_pt *r = &p.road;
        int mi = 0;
        while (mi < n && mp[mi] != r->map)
            mi++;
        printf("0 %u %.8f %.8f %.3f %.3f | %u %u %d %d | %d %d %d %u %u %.6f %d %d | %d %d %d %d %.3f %.3f\n",
               p.flags, p.lon, p.lat, (double)p.dist_m, (double)p.bearing, r->cls, r->oneway, r->name, r->along,
               mi, r->tx, r->ty, r->piece, r->element, (double)r->t, r->x, r->y, r->ax, r->ay, r->bx, r->by,
               (double)r->la, (double)r->lb);
    }
    fprintf(stderr, "%u fixes, %.2f us per fix", fixes, fixes ? total_ms * 1e3 / fixes : 0.0);
    if (kb)
        fprintf(stderr, ", cache %u hits %u misses %u fallbacks", cache.hits, cache.misses, cache.fallbacks);
    fprintf(stderr, "\n");
    return 0;
}

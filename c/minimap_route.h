/*
 * minimap route search (optional module): the interface of minimap_route.c
 *
 * Needs minimap.h / minimap.c. The driver does not need this module: leave
 * minimap_route.c out of the build and everything else works as before.
 */
#ifndef MINIMAP_ROUTE_H
#define MINIMAP_ROUTE_H

#include "minimap.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- route search
 * Shortest travel time by car between two points, searched at run time on the road data
 * (FORMAT.md 4.1); files need flags bit 1 (encoder option --routing). Travel times come from
 * a speed per road class. Far from start and goal only major roads are searched (road
 * hierarchy), which keeps memory small; if that finds no route or runs out of memory, the
 * search is repeated with other limits.
 * Memory: all of it comes from the tile cache, so the cache's buffer is the one RAM budget
 * of map drawing and routing, and a cache is required.
 *  - While it runs, the search borrows work memory from the cache, about 22 bytes per
 *    junction it visits; the cache keeps working with the rest.
 *  - The route it found (12 bytes per point; about 2-5 points per km) stays in the cache
 *    buffer, at its top end: the cache is that much smaller until mm_route_release() or the
 *    next search. Everything else goes back to the cache.
 * A cache holds one route. A new search gives up the old route first, also if it then
 * fails. mm_route.pt points into the cache buffer: it is valid until the next
 * mm_route_find() with that cache, mm_route_release() or mm_cache_init(). */
#define MM_ROUTE_CLASS MM_CLASS_COUNT   /* mm_style.cls used by mm_route_draw */
#ifndef MM_ROUTE_WEIGHT
#define MM_ROUTE_WEIGHT 1.5f            /* default of mm_route_opts.weight */
#endif
#ifndef MM_ROUTE_UTURN_S
#define MM_ROUTE_UTURN_S 60.0f          /* default of mm_route_opts.uturn_s, seconds */
#endif

typedef struct {
    int32_t x, y;              /* file units */
    float s;                   /* sagitta of the arc from the previous point (0 = line) */
} mm_route_pt;

typedef struct {
    const uint8_t *speed_kmh;  /* per road class (MM_CLASS_COUNT entries), NULL = defaults.
                                * 0 = roads of that class are not used: not by the route,
                                * and not for its start or goal */
    float near_m, mid_m, far_m;/* all roads within near_m of start/goal, up to tertiary within
                                * mid_m, up to secondary within far_m, beyond only motorway,
                                * trunk, primary and their links; 0 = 1500 / 6000 / 20000.
                                * Where the search starts: it widens them if that connects
                                * start and goal, and narrows them if the memory runs out
                                * (mm_route.widened, narrowed) */
    float snap_m;              /* start/goal at most this far from a road; 0 = 300 */
    float weight;              /* search estimate factor (weighted A*): larger = fewer junctions in
                                * memory and fewer tile reads, routes may get longer in time (at
                                * most by this factor, in practice a few %). 1 = best route;
                                * 0 = MM_ROUTE_WEIGHT (1.5) */
    /* called regularly during a long search (every 64 junctions), e.g. to let an RTOS run
     * other tasks or feed a watchdog; NULL = not used */
    void (*yield)(void *user);
    void *yield_user;
    uint32_t work_max;         /* most bytes the search may borrow from the cache as work memory;
                                * 0 = three quarters of it, more than the cache = all of it.
                                * A third of that is borrowed first, more only if the search
                                * runs out of it. */
    /* A start that is already on a road, for a route requested while driving: the result of
     * mm_snap (or of mm_nav_snap, its 'road'), found with the direction of travel. The route
     * then begins exactly at that point, and lon0/lat0 of mm_route_find are not used.
     * If start->along is 1 or -1 (the direction of travel is known) and the road is two-way,
     * the route leaves the start in that direction; leaving the other way means turning
     * around on the spot and costs uturn_s. Nor does the route come straight back over that
     * stretch of road from its next connection point. NULL = lon0/lat0 are put on the
     * nearest road and the route may leave it either way. The position must come from the
     * same maps. */
    const mm_road_pt *start;
    float uturn_s;             /* seconds a turn-around at the start counts as: it is taken only
                                * if every other way is slower by more than this.
                                * 0 = MM_ROUTE_UTURN_S (60), negative = only if there is no
                                * other way (a start that faces a dead end) */
} mm_route_opts;

typedef struct {
    mm_route_pt *pt;           /* the route's points, in the cache buffer (set by mm_route_find;
                                * NULL = no route) */
    uint32_t n;                /* points in the route (first = start on the road) */
    uint8_t coord_bits;
    uint8_t uturn;             /* 1 = the route begins against the direction of travel given
                                * with mm_route_opts.start: turn around first */
    /* The road hierarchy of the last attempt, as steps from mm_route_opts.near_m / mid_m /
     * far_m. widened: the three distances were tripled this many times, because start and
     * goal were not connected with fewer roads. narrowed: far_m was halved this many times
     * (down to 3 km at least; mid_m and near_m never above it), because the work memory ran
     * out: such a route can be slower than the best one. */
    uint8_t widened, narrowed;
    float length_m, time_s;    /* time_s is driving time: it does not include uturn_s */
    /* after MM_E_LIMIT: cache bytes that were missing to store the route's points (a close
     * guide, not exact: a larger cache changes the search a little). 0 = the search itself
     * ran out of work memory (junctions) before it had a route. */
    uint32_t missing_bytes;
    /* statistics */
    uint32_t nodes, node_cap;  /* junctions held at the end / capacity of the work memory */
    uint32_t work_bytes;       /* work memory the search had borrowed */
    uint32_t expanded, tile_visits, attempts;
    uint32_t passed;           /* pass-through points followed without storing them */
} mm_route;

/* Search a route and store it in the cache (see above). r needs no preparation.
 * Returns MM_OK, MM_E_NOROAD, MM_E_NOROUTE, MM_E_LIMIT (no cache, or the cache is too small
 * for the search or for the route: see mm_route.missing_bytes), or a storage/format error.
 * On any error there is no route: r->pt is NULL, r->n is 0, and the cache has all of its
 * buffer back. */
int mm_route_find(mm_map *const *maps, int n_maps, double lon0, double lat0, double lon1, double lat1,
                  const mm_route_opts *opt, mm_cache *cache, mm_route *r);

/* give the route's memory back to the cache when the route is no longer needed; r->pt
 * becomes NULL. Harmless if r holds no route (any more). */
void mm_route_release(mm_route *r, mm_cache *cache);

/* static RAM used by the route search (its context; the work buffer comes on top) */
uint32_t mm_route_static_size(void);

/* draw the route over a map view (same view as mm_render), style cls = MM_ROUTE_CLASS */
void mm_route_draw(const mm_route *r, const mm_view *v, const mm_draw *d);

#ifdef __cplusplus
}
#endif
#endif

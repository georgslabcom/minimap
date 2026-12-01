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
 *  - The route it found (12 bytes per point, about 2-5 points per km; behind the points its
 *    roads, 12 bytes each, and two bits per point for its junctions) stays in the cache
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
#ifndef MM_ROUTE_ATTEMPTS
#define MM_ROUTE_ATTEMPTS 8             /* default of mm_route_opts.max_attempts */
#endif
#ifndef MM_ROUTE_FORK_DEG
#define MM_ROUTE_FORK_DEG 45.0f         /* default of mm_route_opts.fork_deg, degrees */
#endif

typedef struct {
    int32_t x, y;              /* file units */
    float s;                   /* sagitta of the arc from the previous point (0 = line) */
} mm_route_pt;

/* The route as a list of roads: one entry for every stretch on which the name, the class and
 * the attributes of the road stay the same, in the order of travel. */
typedef struct {
    uint32_t pt;               /* the stretch begins at route point pt and ends where the next
                                * one begins (the last one at the route's last point) */
    int32_t name;              /* label index of the road in its map file (mm_name), -1 = none */
    uint8_t map;               /* that file: its index in the maps given to mm_route_find */
    uint8_t cls;               /* road class */
    uint8_t attr;              /* MM_ATTR_... of the road (roundabout, no through traffic, tunnel) */
    uint8_t flags;             /* MM_ROUTE_SAME_NAME */
} mm_route_road;

/* mm_route_road.flags: the road has the name of the road before it in the list, or both
 * have none (only class or attributes change, or the road goes on in another map file,
 * where the name has another index). Never set for the first road. */
#define MM_ROUTE_SAME_NAME 0x01

/* mm_route.restricted */
#define MM_ROUTE_START_RESTRICTED 0x01   /* the start lies on a road without through traffic */
#define MM_ROUTE_GOAL_RESTRICTED 0x02    /* the goal does */
/* The roads without through traffic around the start (the goal) are more than the search
 * keeps a list of (MM_ROUTE_ZONE points, or further than 23 km away at 0.7 m per unit):
 * there it uses every such road within mm_route_opts.near_m of the start (the goal). */
#define MM_ROUTE_START_WIDE 0x04
#define MM_ROUTE_GOAL_WIDE 0x08
/* There was no way without passing through roads that are not open to through traffic (a
 * place that can only be reached over one): the search was repeated with all of them as
 * roads like any other, and the route may pass through such roads anywhere. */
#define MM_ROUTE_THROUGH 0x10
#ifndef MM_ROUTE_ZONE
#define MM_ROUTE_ZONE 32                 /* 4 bytes of static RAM each, for start and for goal */
#endif
#if MM_ROUTE_ZONE < 2 || MM_ROUTE_ZONE > 255
#error "MM_ROUTE_ZONE must be 2..255"
#endif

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
    uint8_t max_attempts;      /* most searches for one request; 0 = MM_ROUTE_ATTEMPTS (8).
                                * A request is searched again with more work memory (twice at
                                * most), then with fewer roads if the memory still runs out
                                * (three steps), and with more roads if start and goal are
                                * not connected. A lower limit bounds the time of a request
                                * that fails in the end; a route that needs the later
                                * searches is then not found (MM_E_LIMIT). With a cache of
                                * 200 KiB or more, 4 found every test route that 8 found; with
                                * less the later searches are needed more often. Below 3 the
                                * search does not get all of its work memory. */
    uint8_t use_restricted;    /* Roads that the map marks as not open to through traffic
                                * (MM_ATTR_NO_THROUGH): 0 = the route uses them only to leave
                                * the place of the start and to reach the goal: those that
                                * are connected to the start's or the goal's road over such
                                * roads alone. It passes through others only if there is no
                                * way without (mm_route.restricted says so). 1 = they are
                                * roads like any other. Maps without attributes have no
                                * such roads. */
    float fork_deg;            /* a junction of the route is noted as a fork if another road
                                * leaves it within this angle of the road the route takes
                                * (MM_ROUTE_JUNCTION); 0 = MM_ROUTE_FORK_DEG (45), at most 89 */
} mm_route_opts;

typedef struct {
    mm_route_pt *pt;           /* the route's points, in the cache buffer (set by mm_route_find;
                                * NULL = no route) */
    uint32_t n;                /* points in the route (first = start on the road) */
    /* What the route runs on, kept behind the points in the cache buffer and valid as long
     * as they are: for turn directions (minimap_nav) and for showing the road's name. */
    const mm_route_road *road; /* its roads in the order of travel, n_road of them */
    uint32_t n_road;
    const uint8_t *junction;   /* two bits per route point, see MM_ROUTE_JUNCTION */
    uint8_t coord_bits;
    uint8_t uturn;             /* 1 = the route begins against the direction of travel given
                                * with mm_route_opts.start: turn around first */
    /* The road hierarchy of the last attempt, as steps from mm_route_opts.near_m / mid_m /
     * far_m. widened: the three distances were tripled this many times, because start and
     * goal were not connected with fewer roads. narrowed: far_m was halved this many times
     * (down to 3 km at least; mid_m and near_m never above it), because the work memory ran
     * out: such a route can be slower than the best one. */
    uint8_t widened, narrowed;
    uint8_t restricted;        /* MM_ROUTE_START_RESTRICTED, ... MM_ROUTE_THROUGH: what the search
                                * did about roads without through traffic, in its last attempt */
    float length_m, time_s;    /* time_s is driving time: it does not include uturn_s */
    /* after MM_E_LIMIT: cache bytes that were missing to store the route (a close
     * guide, not exact: a larger cache changes the search a little). 0 = the search itself
     * ran out of work memory (junctions) before it had a route. */
    uint32_t missing_bytes;
    /* statistics */
    uint32_t nodes, node_cap;  /* junctions held at the end / capacity of the work memory */
    uint32_t work_bytes;       /* work memory the search had borrowed */
    uint32_t expanded, tile_visits, attempts;
    uint32_t passed;           /* pass-through points followed without storing them */
} mm_route;

/* What leaves at route point i (0 .. r->n - 1) besides the road the route goes on with:
 * 0 if nothing does. Otherwise a road that the search could have taken there and that leads
 * somewhere else than straight back to the junction the route came from:
 *   MM_ROUTE_JUNCTION_PLAIN  such roads leave, none of them close to the route's direction
 *   MM_ROUTE_JUNCTION_LEFT   a fork: one leaves within mm_route_opts.fork_deg of the direction
 *                            in which the route goes on, to the left of the route (of several
 *                            the one nearest to that direction counts)
 *   MM_ROUTE_JUNCTION_RIGHT  the same, to the right of the route
 * Far from start and goal the search looks at main roads only, so a minor road that leaves
 * there does not count. Where the route arrives on a roundabout every road that is driven
 * counts, whatever its class: these points are the exits of the roundabout. Always 0 for
 * the first and the last point. */
#define MM_ROUTE_JUNCTION_PLAIN 1
#define MM_ROUTE_JUNCTION_LEFT 2
#define MM_ROUTE_JUNCTION_RIGHT 3
#define MM_ROUTE_JUNCTION(r, i) (((r)->junction[(i) >> 2] >> (((i) & 3) * 2)) & 3)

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

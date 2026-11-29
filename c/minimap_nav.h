/*
 * minimap navigation (optional module): GPS fixes on the roads of a map.
 *
 * Built on the public interface of minimap.h alone. The driver does not need this module:
 * leave minimap_nav.c out of the build and everything else works as before.
 *
 *  - no dynamic memory and no static state
 *  - independent of the GPS receiver: a fix is a plain structure in fixed units, and
 *    nothing depends on how often fixes arrive
 *  - not thread-safe, like the rest of the driver: call it from the task that owns the
 *    maps and the tile cache, and hand the fixes over from the task that reads the receiver
 */
#ifndef MINIMAP_NAV_H
#define MINIMAP_NAV_H

#include "minimap.h"
#include "minimap_route.h"      /* the type of a route (mm_route); minimap_route.c is not needed */

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- configuration */
#ifndef MM_NAV_RADIUS_M
#define MM_NAV_RADIUS_M 50.0f       /* default of mm_nav_opts.radius_m */
#endif
#ifndef MM_NAV_MIN_SPEED
#define MM_NAV_MIN_SPEED 2.0f       /* default of mm_nav_opts.min_speed, m/s */
#endif
#ifndef MM_NAV_MAX_ANGLE
#define MM_NAV_MAX_ANGLE 45.0f      /* default of mm_nav_opts.max_angle, degrees */
#endif
#ifndef MM_NAV_OFF_ROUTE_M
#define MM_NAV_OFF_ROUTE_M 25.0f    /* default of mm_nav_opts.off_route_m */
#endif
#ifndef MM_NAV_OFF_ROUTE_S
#define MM_NAV_OFF_ROUTE_S 5.0f     /* default of mm_nav_opts.off_route_s */
#endif
#ifndef MM_NAV_ARRIVE_M
#define MM_NAV_ARRIVE_M 30.0f       /* default of mm_nav_opts.arrive_m */
#endif

/* ---------------------------------------------------------------- a GPS fix */
typedef struct {
    double lon, lat;           /* WGS84, degrees */
    float speed;               /* metres per second; negative = not known */
    float course;              /* direction of travel over ground, degrees clockwise from north
                                * (0 = north, 90 = east); negative = not known */
    uint64_t time_ms;          /* UNIX time of the fix, milliseconds */
} mm_nav_fix;

typedef struct {
    float radius_m;            /* roads further from the fix than this are not considered;
                                * 0 = MM_NAV_RADIUS_M (50) */
    float min_speed;           /* below this speed the course of a fix is not used: a receiver
                                * that barely moves reports a random course;
                                * 0 = MM_NAV_MIN_SPEED (2 m/s) */
    float max_angle;           /* a road fits the course if it runs within this angle of it,
                                * degrees, at most 90; 0 = MM_NAV_MAX_ANGLE (45) */
    uint16_t classes;          /* road classes to consider, bit n = class n; 0 = all */
    /* following a route (mm_nav_route_follow) */
    float off_route_m;         /* a fix further from the route than this is not on it;
                                * 0 = MM_NAV_OFF_ROUTE_M (25) */
    float off_route_s;         /* the route counts as left when the fixes have been off it for
                                * this long, seconds; 0 = MM_NAV_OFF_ROUTE_S (5) */
    float arrive_m;            /* arrived = on the route with at most this much of it left;
                                * 0 = MM_NAV_ARRIVE_M (30) */
} mm_nav_opts;

/* ---------------------------------------------------------------- a position on a road */
#define MM_NAV_COURSE 1        /* the road was chosen with the course of the fix: it runs the
                                * way the vehicle travels */
#define MM_NAV_MISFIT 2        /* the fix had a usable course, but no road within the radius
                                * fits it: this is the nearest road of any direction */

typedef struct {
    double lon, lat;           /* the position on the road */
    float dist_m;              /* distance from the fix to it, metres */
    float bearing;             /* direction of the road at the position, degrees clockwise from
                                * north: the direction of travel with MM_NAV_COURSE, else the
                                * drawing direction of the road piece */
    uint8_t flags;             /* MM_NAV_COURSE, MM_NAV_MISFIT */
    uint64_t time_ms;          /* time of the fix */
    mm_road_pt road;           /* the road: class, name index (mm_name), one-way, where the
                                * position lies on its piece and the connection points before
                                * and after it (see minimap.h) */
} mm_nav_pos;

/* Put one fix on the road. Each call stands alone: nothing is remembered between fixes.
 *
 * With a usable course (known, and the speed is not known to be below min_speed) the
 * nearest road that runs within max_angle of the course is taken, a one-way road only in
 * its own direction; this keeps the position on the right carriageway and off roads that
 * cross. If no such road lies within the radius, the nearest road of any direction is
 * taken and MM_NAV_MISFIT is set. Without a usable course the nearest road is taken.
 *
 * maps: all with the same coord_bits. opt may be NULL (defaults). Tiles are read through
 * the cache if one is given (cache may be NULL: slower, see mm_snap).
 * Returns MM_OK, MM_E_NOROAD (no road within the radius, or the fix lies outside the
 * projection: beyond 85 degrees of latitude or 180 of longitude), MM_E_LIMIT (radius too
 * large), MM_E_FORMAT or a storage error; *out is only valid after MM_OK. */
int mm_nav_snap(mm_map *const *maps, int n_maps, const mm_nav_fix *fix, const mm_nav_opts *opt,
                mm_cache *cache, mm_nav_pos *out);

/* ---------------------------------------------------------------- following a route
 * Where on a stored route (mm_route, from mm_route_find) is the vehicle, how much of the
 * route is left, and has the vehicle left it? Works on the route's points alone: no map,
 * no tile cache, a few route elements per fix.
 *
 *     mm_nav_route nav;
 *     mm_nav_route_start(&nav, &route);                  after every mm_route_find
 *     ...
 *     mm_nav_progress p;                                 for every fix
 *     mm_nav_route_follow(&nav, &route, &fix, NULL, &p);
 *     if (p.flags & MM_NAV_OFF_ROUTE) {
 *         the route was left: mm_nav_snap() gives the road the vehicle is on now, and
 *         mm_route_find() with mm_route_opts.start a new route from there
 *     }
 *
 * The route must stay valid while it is followed (see mm_route). */

/* the state of following one route; owned by the caller, set up by mm_nav_route_start */
typedef struct {
    const mm_route_pt *pt;     /* the route this state belongs to */
    uint32_t n;
    float length_m;
    float total;               /* length of the route, file units */
    uint32_t seg;              /* the last position on the route: on the element that ends at */
    float t;                   /*   route point 'seg', at this fraction of its length, */
    float base;                /*   with this much of the route before the element, file units */
    uint64_t time_ms;          /* time of the last fix that was on the route, 0 = none yet */
    uint64_t off_since_ms;     /* time of the first fix of the present run of fixes off the route */
    uint8_t off;               /* 1 = the last fix was off the route */
    uint8_t joined;            /* 1 = a fix has been on the route */
} mm_nav_route;

#define MM_NAV_ON_ROUTE 0x10   /* the fix lies within off_route_m of the route, on a part that
                                * runs the way of its course */
#define MM_NAV_OFF_ROUTE 0x20  /* the route was left: the fixes have been off it for
                                * off_route_s, after at least one fix on it. Neither flag: off
                                * the route for a shorter time, or not on it yet. */
#define MM_NAV_ARRIVED 0x40    /* on the route, and at most arrive_m of it are left */

typedef struct {
    double lon, lat;           /* the point of the route nearest to the fix: with
                                * MM_NAV_ON_ROUTE the position of the vehicle on the route */
    float dist_m;              /* distance from the fix to it, metres */
    float bearing;             /* direction of the route there, degrees clockwise from north */
    uint32_t index;            /* it lies between the route points index - 1 and index */
    float done_m, left_m;      /* length of the route behind and ahead of the vehicle: of the
                                * position with MM_NAV_ON_ROUTE, else of the last position that
                                * was on the route */
    float left_s;              /* driving time ahead, in proportion to the length (an estimate:
                                * the route does not know how fast each part is) */
    uint8_t flags;             /* MM_NAV_ON_ROUTE, MM_NAV_OFF_ROUTE, MM_NAV_ARRIVED */
    uint64_t time_ms;          /* time of the fix */
} mm_nav_progress;

/* Begin to follow a route: at its start, with no fix seen. Measures the length of the route
 * once (one pass over its points). Returns MM_OK, or MM_E_NOROUTE if r holds no route. */
int mm_nav_route_start(mm_nav_route *nav, const mm_route *r);

/* Place one fix on the route.
 *
 * The part of the route the vehicle can have reached since the last fix on it is searched
 * first (from the time between the two fixes), so the position moves along the route and
 * does not jump to another part that happens to pass nearby; if the fix is not on the route
 * there, the whole route is searched. With a usable course (see mm_nav_snap) only parts of
 * the route that run within max_angle of it count as "on the route": driving a road of the
 * route the wrong way is off the route.
 *
 * Time comes from the fixes alone (time_ms), so the fix rate does not matter. A state that
 * belongs to another route is started again by itself.
 * Returns MM_OK, MM_E_NOROUTE (r holds no route), MM_E_NOROAD (the fix lies outside the
 * projection) or MM_E_FORMAT; *out is only valid after MM_OK. opt may be NULL. */
int mm_nav_route_follow(mm_nav_route *nav, const mm_route *r, const mm_nav_fix *fix,
                        const mm_nav_opts *opt, mm_nav_progress *out);

#ifdef __cplusplus
}
#endif
#endif

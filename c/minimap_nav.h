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
#ifndef MM_NAV_TURN_DEG
#define MM_NAV_TURN_DEG 25.0f       /* default of mm_nav_opts.turn_deg */
#endif
#ifndef MM_NAV_SLIGHT_DEG
#define MM_NAV_SLIGHT_DEG 45.0f     /* default of mm_nav_opts.slight_deg */
#endif
#ifndef MM_NAV_SHARP_DEG
#define MM_NAV_SHARP_DEG 120.0f     /* default of mm_nav_opts.sharp_deg */
#endif
#ifndef MM_NAV_TURN_MERGE_M
#define MM_NAV_TURN_MERGE_M 40.0f   /* turns to the same side at junctions no further apart than
                                     * this are one turn (a corner cut short, a turn across a
                                     * road with two carriageways), metres */
#endif
#ifndef MM_NAV_TURN_LOOK_M
#define MM_NAV_TURN_LOOK_M 10.0f    /* the route's direction before and after a junction is that
                                     * of this length of route, metres */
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
    /* the next manoeuvre (mm_nav_progress.next). A change takes effect with the next
     * manoeuvre that is looked for, not with the one already announced. */
    float turn_deg;            /* the route turns at a junction if its direction changes there
                                * by this angle or more; 0 = MM_NAV_TURN_DEG (25) */
    float slight_deg;          /* a turn below this angle is a slight one;
                                * 0 = MM_NAV_SLIGHT_DEG (45) */
    float sharp_deg;           /* a turn of this angle or more is a sharp one;
                                * 0 = MM_NAV_SHARP_DEG (120) */
    uint16_t skip;             /* manoeuvres that are not wanted: bit n = type n (for example
                                * 1 << MM_NAV_NAME). The one after is reported instead. */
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
 * route is left, what is the next manoeuvre, and has the vehicle left the route? Works on
 * what the route carries alone (points, roads, junctions): no map, no tile cache, a few
 * route elements per fix.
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

/* The next manoeuvre: what the driver has to do next and how far ahead. The driver gives a
 * type and numbers, no words: the text and its language are the application's, and so is the
 * decision how far ahead of a manoeuvre it is announced. It needs a map with road attributes
 * (MM_FLAG_ATTRIBUTES) for roundabouts.
 *
 * A manoeuvre is where the route does something at a junction that the road does not make
 * plain by itself. Where the route follows a road that bends, and at junctions that it
 * crosses straight on its own road, there is none. */
#define MM_NAV_NONE 0          /* not known: the route carries no roads (mm_route.road) */
#define MM_NAV_ARRIVE 1        /* the goal; nothing else is ahead */
#define MM_NAV_TURN_SLIGHT 2   /* turn at a junction to 'side': by less than slight_deg, */
#define MM_NAV_TURN 3          /*   by more, */
#define MM_NAV_TURN_SHARP 4    /*   by sharp_deg or more */
#define MM_NAV_KEEP 5          /* a fork: keep to 'side'. The route goes nearly straight on, and
                                * so does another road on the other side; reported where the
                                * road changes its name or class there, and on ramps */
#define MM_NAV_EXIT 6          /* leave the motorway or trunk road by the ramp on 'side' */
#define MM_NAV_JOIN 7          /* the ramp ends: onto the motorway or trunk road */
#define MM_NAV_ROUNDABOUT 8    /* enter the roundabout and leave it at exit number 'exit'
                                * (0 = the goal lies on the roundabout) */
#define MM_NAV_ROUNDABOUT_EXIT 9 /* on the roundabout: leave it at exit number 'exit', counted
                                * from the vehicle (1 = the next one) */
#define MM_NAV_NAME 10         /* no turn: the road goes on under another name */

typedef struct {
    float dist_m;              /* from the vehicle to the manoeuvre, along the route */
    uint32_t index;            /* the route point where it happens */
    int32_t name;              /* the road after it: label index (mm_name) in the map file */
    uint8_t map;               /*   maps[map] of mm_route_find; name -1 = that road has no
                                *   name. After a roundabout: the road of the exit. */
    uint8_t type;              /* MM_NAV_ARRIVE ... MM_NAV_NAME */
    int8_t side;               /* -1 = left, 1 = right, 0 = neither (or not known) */
    uint8_t exit;              /* roundabouts: the number of the exit */
    int16_t angle;             /* turns, forks and exits: change of the route's direction at
                                * the junction, degrees, to the right positive */
} mm_nav_manoeuvre;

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
    uint8_t looked;            /* 1 = 'man' holds */
    /* the next manoeuvre: looked for once and kept while the position stays in front of it */
    mm_nav_manoeuvre man;      /* (its dist_m is not used) */
    uint32_t man_from, man_to; /* it holds while 'seg' lies within these */
    float man_base;            /* length of the route before point man.index, file units */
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
    uint32_t road;             /* the road at that position: its index in mm_route.road (name,
                                * class, tunnel ...); mm_route.n_road if the route has none */
    mm_nav_manoeuvre next;     /* the next manoeuvre ahead of that position */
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

/* ---------------------------------------------------------------- closed and slow roads
 * The route search takes closed and slow roads as road segments of this map (mm_route_event,
 * mm_route_edge in minimap_route.h). A traffic message has them as a line of positions,
 * drawn on another map. These functions are the way from one to the other. */
#define MM_NAV_MATCH_RADIUS_M 30.0f /* default of mm_nav_match_opts.radius_m */

typedef struct {
    float radius_m;            /* a road is taken for the line's if it lies within this
                                * distance of it; 0 = MM_NAV_MATCH_RADIUS_M */
    float max_angle;           /* and runs within this angle of the line, in its direction
                                * (a one-way road only in its own); 0 = MM_NAV_MAX_ANGLE */
    uint16_t classes;          /* road classes to look at, bit n = class n: the kind of road
                                * the message is about, if it says; 0 = all */
    float min_part;            /* The line's first and last segment are taken if the line
                                * covers at least this part of their length. 0 = any part:
                                * right for a closure, which closes its road from junction
                                * to junction. 0.5 fits a slow stretch. */
} mm_nav_match_opts;

typedef struct {
    float line_m;              /* length of the line */
    float matched_m;           /* how much of it runs along the segments found */
    uint16_t n;                /* segments found (more than max_edge: the list was too short) */
    uint16_t gaps;             /* places where two segments in a row do not share a
                                * connection point: a part of the line found no road */
} mm_nav_match;

/* The road segments along a line: lonlat holds n_pts positions as lon, lat pairs, in the
 * direction of travel that the message is about. The line is followed from segment to
 * segment, one mm_snap per segment where line and roads agree, in the line's direction, so
 * that the other carriageway and crossing roads are not taken.
 *
 * edge receives up to max_edge segments in the order of travel, each from its first
 * connection point to its second (both = 0). For a message about both directions, match the
 * line once more with its positions in reverse order: on a road with two carriageways that
 * finds the other one. ev (may be NULL) gets the box around the segments and their number;
 * its 'first' and 'speed_pct' are the caller's to set. res (may be NULL) tells how good the
 * match is: a message whose line runs mostly beside the roads of this map is better left out.
 *
 * maps: all with the same coord_bits. opt may be NULL. Tiles are read through the cache if
 * one is given. Returns MM_OK (also when no road was found: res->n is 0), MM_E_LIMIT (more
 * than max_edge segments: the first max_edge are in edge), MM_E_FORMAT or a storage error. */
int mm_nav_match_line(mm_map *const *maps, int n_maps, const double *lonlat, int n_pts,
                      const mm_nav_match_opts *opt, mm_cache *cache,
                      mm_route_edge *edge, int max_edge, mm_route_event *ev, mm_nav_match *res);

/* What lies on the route ahead of the vehicle: the closed and the slow roads of a list that
 * is newer than the route. */
typedef struct {
    float closed_m;            /* along the route from the vehicle to the first closed road
                                * ahead (0 = the vehicle is on it); negative = none */
    float slow_m;              /* the same for the first slow road ahead; negative = none */
    float slow_len_m;          /* how much of the route ahead lies on slow roads */
    float delay_s;             /* the time that these add to the route ahead */
    uint16_t closed_event;     /* the event of that closed road, its index in ev */
    uint16_t slow_event;       /* the event of that first slow road */
} mm_nav_ahead;

/* Look along the route from the position that mm_nav_route_follow found last. An
 * application calls this when its list of closed and slow roads has changed, and every few
 * seconds while it follows a route; it decides itself what to do then, for example to
 * search again from the vehicle (mm_route_find with mm_route_opts.start and the list) when
 * a road ahead is closed or the delay is large. A new search that comes back with the same
 * road through the slow stretch has found no faster way round.
 *
 * Works on the route's points and roads alone: no map, no tile cache. A segment of the list
 * is on the route where the route passes its two connection points one after the other
 * over its length. Not seen: an event on the road that the route starts on or ends on,
 * between the start (the goal) and the next junction; the route search itself knows it.
 * speed_kmh: per road class as in mm_route_opts, NULL = the defaults; for delay_s.
 * Returns MM_OK, or MM_E_NOROUTE if r holds no route or nav follows another one. */
int mm_nav_route_ahead(const mm_nav_route *nav, const mm_route *r,
                       const mm_route_event *ev, int n_ev, const mm_route_edge *edge, int n_edge,
                       const uint8_t *speed_kmh, mm_nav_ahead *out);

#ifdef __cplusplus
}
#endif
#endif

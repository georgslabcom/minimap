/*
 * minimap navigation: GPS fixes on the roads of a map and on a route (see minimap_nav.h)
 *
 * Road geometry is handled by mm_snap() of the driver; this module turns a fix into the
 * driver's units, decides whether its course can be trusted, and turns the result back into
 * a position. A route is followed on its own points. Floating point is used a few times per
 * fix and for the few route elements near it, never per road.
 */
#include <math.h>
#include <string.h>

#include "minimap_nav.h"

#define NAV_PI 3.14159265358979323846
#define NAV_EARTH_M 40075016.686           /* equator, metres: the width of the map's world */

/* ---------------------------------------------------------------- a fix in file units */
typedef struct {
    int32_t x, y;              /* position, file units */
    int sh;                    /* file units -> 2^32 world */
    double unit_m;             /* metres per file unit at the latitude of the fix */
    int use_course;
    float dir_x, dir_y;        /* the course as a unit vector (x east, y south) */
    float dir_cos;             /* cosine of the largest angle between course and road */
} nav_fix;

static int fix_units(const mm_nav_fix *fix, const mm_nav_opts *opt, int bits, nav_fix *f)
{
    /* outside the projection (this also catches values that are not numbers) */
    if (!(fix->lat > -85.0 && fix->lat < 85.0) || !(fix->lon >= -180.0 && fix->lon <= 180.0))
        return MM_E_NOROAD;
    if (bits < 1 || bits > 31)
        return MM_E_FORMAT;                    /* positions must fit the int32 of the driver */
    float min_speed = opt && opt->min_speed > 0.0f ? opt->min_speed : MM_NAV_MIN_SPEED;
    float max_angle = opt && opt->max_angle > 0.0f ? opt->max_angle : MM_NAV_MAX_ANGLE;
    f->sh = 32 - bits;
    f->unit_m = NAV_EARTH_M * cos(fix->lat * NAV_PI / 180.0) / (double)(1u << bits);
    uint32_t wx, wy;
    mm_lonlat_to_world(fix->lon, fix->lat, &wx, &wy);
    f->x = (int32_t)(wx >> f->sh);
    f->y = (int32_t)(wy >> f->sh);
    /* The course counts unless the receiver says that it hardly moves. A fix without a
     * speed keeps its course: the caller then has no better knowledge either. */
    f->use_course = fix->course >= 0.0f && fix->course < 1e6f && !(fix->speed >= 0.0f && fix->speed < min_speed);
    f->dir_x = f->dir_y = f->dir_cos = 0.0f;
    if (f->use_course) {
        float c = fix->course * (float)(NAV_PI / 180.0);
        float lim = cosf((max_angle < 90.0f ? max_angle : 90.0f) * (float)(NAV_PI / 180.0));
        f->dir_x = sinf(c);                    /* east */
        f->dir_y = -cosf(c);                   /* the map's y grows to the south */
        f->dir_cos = lim > 1e-6f ? lim : 1e-6f;
    }
    return MM_OK;
}

/* direction (x east, y south) -> degrees clockwise from north, 0 if there is none */
static float bearing_of(float dx, float dy)
{
    if (dx == 0.0f && dy == 0.0f)
        return 0.0f;
    float b = atan2f(dx, -dy) * (float)(180.0 / NAV_PI);    /* east over north */
    if (b < 0.0f)
        b += 360.0f;
    return b < 360.0f ? b : 0.0f;
}

/* ---------------------------------------------------------------- one fix onto the road */
int mm_nav_snap(mm_map *const *maps, int n_maps, const mm_nav_fix *fix, const mm_nav_opts *opt,
                mm_cache *cache, mm_nav_pos *out)
{
    memset(out, 0, sizeof(*out));
    if (n_maps < 1)
        return MM_E_FORMAT;
    nav_fix f;
    int e = fix_units(fix, opt, maps[0]->h.coord_bits, &f);
    if (e)
        return e;
    float radius_m = opt && opt->radius_m > 0.0f ? opt->radius_m : MM_NAV_RADIUS_M;
    float radius = (float)(radius_m / f.unit_m);

    mm_snap_opts so = {opt ? opt->classes : 0, f.dir_x, f.dir_y, f.dir_cos};
    e = mm_snap(maps, n_maps, f.x, f.y, radius, &so, cache, &out->road);
    if (e == MM_E_NOROAD && f.use_course) {
        /* no road runs that way here: better the nearest road, marked, than none */
        so.dir_x = so.dir_y = 0.0f;
        e = mm_snap(maps, n_maps, f.x, f.y, radius, &so, cache, &out->road);
        if (!e)
            out->flags = MM_NAV_MISFIT;
    } else if (!e && f.use_course) {
        out->flags = MM_NAV_COURSE;
    }
    if (e)
        return e;

    const mm_road_pt *p = &out->road;
    mm_world_to_lonlat((uint32_t)p->x << f.sh, (uint32_t)p->y << f.sh, &out->lon, &out->lat);
    out->dist_m = (float)(sqrtf(p->d2) * f.unit_m);
    out->bearing = p->along < 0 ? bearing_of(-p->dir_x, -p->dir_y) : bearing_of(p->dir_x, p->dir_y);
    out->time_ms = fix->time_ms;
    return MM_OK;
}

/* ---------------------------------------------------------------- following a route */
#define FOLLOW_AHEAD_M 150.0f      /* the search around the last position reaches this far ahead, */
#define FOLLOW_SPEED 60.0f         /*   plus this many metres per second since the last fix on the */
#define FOLLOW_BACK_M 50.0f        /*   route, and this far back                                   */
#define FAR 1000000000             /* "no limit" for the whole-number tests, file units */

/* a point of the route near the fix */
typedef struct {
    uint32_t i;                /* on the element that ends at route point i */
    float t;                   /* at this fraction of its length */
    float d2;                  /* squared distance to the fix */
    float qx, qy;              /* the point, relative to the fix */
    float dx, dy;              /* direction of the route there */
} rpoint;

/* the search: the nearest point that runs the way of the course, and the nearest of all */
typedef struct {
    int32_t px, py;            /* the fix */
    int32_t cap;               /* points that fit the course matter only up to this distance */
    int32_t lim_fit, lim_any;  /* an element further away than both cannot improve either result */
    float ux, uy, c2;          /* the course: unit vector, squared cosine limit */
    uint8_t dir;               /* 1 = the course is used */
    uint8_t has_fit, has_any;
    uint32_t cur;              /* element being tested */
    rpoint fit, any;
} rsearch;

/* one straight stretch A->B of the route, relative to the fix; it covers the fractions
 * t0..t1 of its element */
static void rt_try(rsearch *s, float ax, float ay, float bx, float by, float t0, float t1)
{
    float dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    float t = l2 > 0.0f ? -(ax * dx + ay * dy) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    float qx = ax + t * dx, qy = ay + t * dy, d2 = qx * qx + qy * qy;
    int better_any = !s->has_any || d2 < s->any.d2;
    float dot = dx * s->ux + dy * s->uy;       /* the route is driven from A to B only */
    int fits = !s->dir || (dot > 0.0f && dot * dot >= s->c2 * l2);
    int better_fit = fits && (!s->has_fit || d2 < s->fit.d2);
    if (!better_any && !better_fit)
        return;
    rpoint p = {s->cur, t0 + t * (t1 - t0), d2, qx, qy, dx, dy};
    /* two units of margin on the limits cover the rounding */
    float d = sqrtf(d2);
    int32_t lim = d < (float)FAR ? (int32_t)d + 2 : FAR;
    if (better_any) {
        s->any = p;
        s->has_any = 1;
        s->lim_any = lim;
    }
    if (better_fit) {
        s->fit = p;
        s->has_fit = 1;
        if (lim < s->lim_fit)
            s->lim_fit = lim;
    }
}

typedef struct { rsearch *s; float ox, oy, lx, ly, step; int i; } rt_flat;

static void rt_count_pt(void *user, float x, float y)
{
    (void)x; (void)y;
    (*(int *)user)++;
}

static void rt_flat_pt(void *user, float x, float y)
{
    rt_flat *a = (rt_flat *)user;          /* x, y relative to the element start */
    x += a->ox;
    y += a->oy;
    rt_try(a->s, a->lx, a->ly, x, y, a->step * (float)a->i, a->step * (float)(a->i + 1));
    a->lx = x;
    a->ly = y;
    a->i++;
}

/* test the route element that ends at point i (i >= 1) */
static void rt_element(rsearch *s, const mm_route_pt *pt, uint32_t i)
{
    const mm_route_pt *a = &pt[i - 1], *b = &pt[i];
    /* whole numbers first: the box around the element, grown by the bulge of an arc */
    int32_t x0 = a->x, x1 = b->x, y0 = a->y, y1 = b->y, v;
    if (x0 > x1) { v = x0; x0 = x1; x1 = v; }
    if (y0 > y1) { v = y0; y0 = y1; y1 = v; }
    int32_t lim = s->lim_any > s->lim_fit ? s->lim_any : s->lim_fit;
    if (b->s != 0.0f) {
        float bulge = fabsf(b->s);
        lim += bulge < 1e6f ? (int32_t)bulge + 1 : 1000000;
    }
    if (x0 - s->px > lim || s->px - x1 > lim || y0 - s->py > lim || s->py - y1 > lim)
        return;
    s->cur = i;
    float ax = (float)(a->x - s->px), ay = (float)(a->y - s->py);
    if (b->s == 0.0f) {
        rt_try(s, ax, ay, (float)(b->x - s->px), (float)(b->y - s->py), 0.0f, 1.0f);
    } else {
        /* the flattened points are spread evenly along the arc (equal halves) */
        float dx = (float)(b->x - a->x), dy = (float)(b->y - a->y);
        int n = 0;
        mm_arc_flatten(dx, dy, b->s, 0.5f, rt_count_pt, &n);
        rt_flat f = {s, ax, ay, ax, ay, 1.0f / (float)(n ? n : 1), 0};
        mm_arc_flatten(dx, dy, b->s, 0.5f, rt_flat_pt, &f);
    }
}

/* length of the route element that ends at point i, file units */
static float rt_length(const mm_route_pt *pt, uint32_t i)
{
    mm_element el = {(uint8_t)(pt[i].s != 0.0f), pt[i - 1].x, pt[i - 1].y, pt[i].x, pt[i].y, pt[i].s, 0};
    return mm_element_length(&el);
}

/* a lower bound of that length in whole numbers: enough to end a walk along the route */
static int32_t rt_span(const mm_route_pt *pt, uint32_t i)
{
    int32_t dx = pt[i].x - pt[i - 1].x, dy = pt[i].y - pt[i - 1].y;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    return dx > dy ? dx : dy;
}

int mm_nav_route_start(mm_nav_route *nav, const mm_route *r)
{
    memset(nav, 0, sizeof(*nav));
    if (!r->pt || r->n < 1)
        return MM_E_NOROUTE;
    nav->pt = r->pt;
    nav->n = r->n;
    nav->length_m = r->length_m;
    for (uint32_t i = 1; i < r->n; i++)
        nav->total += rt_length(r->pt, i);
    nav->seg = r->n > 1 ? 1 : 0;
    return MM_OK;
}

int mm_nav_route_follow(mm_nav_route *nav, const mm_route *r, const mm_nav_fix *fix,
                        const mm_nav_opts *opt, mm_nav_progress *out)
{
    memset(out, 0, sizeof(*out));
    if (!r->pt || r->n < 1)
        return MM_E_NOROUTE;
    nav_fix f;
    int e = fix_units(fix, opt, r->coord_bits, &f);
    if (e)
        return e;
    if (nav->pt != r->pt || nav->n != r->n || nav->length_m != r->length_m)
        mm_nav_route_start(nav, r);            /* the state is that of another route */
    float off_m = opt && opt->off_route_m > 0.0f ? opt->off_route_m : MM_NAV_OFF_ROUTE_M;
    float off_s = opt && opt->off_route_s > 0.0f ? opt->off_route_s : MM_NAV_OFF_ROUTE_S;
    float arrive_m = opt && opt->arrive_m > 0.0f ? opt->arrive_m : MM_NAV_ARRIVE_M;
    float off_u = (float)(off_m / f.unit_m);
    const mm_route_pt *pt = r->pt;
    uint32_t n = r->n;

    rsearch s;
    memset(&s, 0, sizeof s);
    s.px = f.x;
    s.py = f.y;
    s.cap = s.lim_fit = off_u < (float)FAR ? (int32_t)off_u + 1 : FAR;
    s.lim_any = FAR;
    s.dir = (uint8_t)f.use_course;
    s.ux = f.dir_x;
    s.uy = f.dir_y;
    s.c2 = f.dir_cos * f.dir_cos;

    int on = 0;
    if (n == 1) {
        /* a route of one point: the vehicle is at the goal or it is not */
        float dx = (float)(pt[0].x - f.x), dy = (float)(pt[0].y - f.y);
        rpoint p = {0, 0.0f, dx * dx + dy * dy, dx, dy, 0.0f, 0.0f};
        s.any = s.fit = p;
        s.has_any = s.has_fit = 1;
    } else {
        /* 1. where the vehicle can be since the last fix on the route: from a little behind
         * that position to as far ahead as the time allows */
        uint64_t dt_ms = nav->time_ms && fix->time_ms > nav->time_ms ? fix->time_ms - nav->time_ms : 0;
        float dt = dt_ms < 3600000u ? (float)dt_ms * 0.001f : 3600.0f;
        float ahead = (float)((FOLLOW_AHEAD_M + FOLLOW_SPEED * dt) / f.unit_m);
        float back = (float)(FOLLOW_BACK_M / f.unit_m);
        uint32_t i = nav->seg, lo = nav->seg, hi = nav->seg;
        float here = nav->t * (float)rt_span(pt, nav->seg);    /* the position within its element */
        float left = ahead + here;
        for (; i < n && left >= 0.0f; i++) {
            rt_element(&s, pt, i);
            left -= (float)rt_span(pt, i);
            hi = i;
        }
        left = back - here;
        for (i = nav->seg; i > 1 && left >= 0.0f; i--) {
            rt_element(&s, pt, i - 1);
            left -= (float)rt_span(pt, i - 1);
            lo = i - 1;
        }
        on = s.has_fit && s.fit.d2 <= off_u * off_u;
        /* 2. not there: the whole route, for another part of it that the vehicle is on, and
         * for the nearest point of the route if it is on none */
        if (!on) {
            for (i = 1; i < n; i++)
                if (i < lo || i > hi)
                    rt_element(&s, pt, i);
        }
    }
    on = s.has_fit && s.fit.d2 <= off_u * off_u;

    const rpoint *p = on ? &s.fit : &s.any;
    if (on) {
        /* the route length before the element of the new position, from that of the old one */
        float base = nav->base;
        for (uint32_t i = nav->seg; i < p->i; i++)
            base += rt_length(pt, i);
        for (uint32_t i = nav->seg; i > p->i; i--)
            base -= rt_length(pt, i - 1);
        nav->base = base > 0.0f ? base : 0.0f;
        nav->seg = p->i;
        nav->t = p->t;
        nav->time_ms = fix->time_ms;
        nav->off = 0;
        nav->joined = 1;
        out->flags = MM_NAV_ON_ROUTE;
    } else {
        if (!nav->off || fix->time_ms < nav->off_since_ms) {
            nav->off = 1;                      /* (a clock that was set back starts the count again) */
            nav->off_since_ms = fix->time_ms;
        }
        /* a route can only be left after it was joined: a vehicle that still stands beside
         * the road where the route begins has not left anything */
        if (nav->joined && (float)(fix->time_ms - nav->off_since_ms) >= off_s * 1000.0f)
            out->flags = MM_NAV_OFF_ROUTE;
    }

    /* progress: that of the last position on the route */
    float done = nav->base + (nav->seg ? nav->t * rt_length(pt, nav->seg) : 0.0f);
    float part = nav->total > 0.0f ? done / nav->total : 1.0f;
    if (part > 1.0f)
        part = 1.0f;
    out->done_m = r->length_m * part;
    out->left_m = r->length_m - out->done_m;
    out->left_s = r->time_s * (1.0f - part);
    if (on && out->left_m <= arrive_m)
        out->flags |= MM_NAV_ARRIVED;

    mm_world_to_lonlat((uint32_t)(f.x + (int32_t)lroundf(p->qx)) << f.sh, (uint32_t)(f.y + (int32_t)lroundf(p->qy)) << f.sh,
                       &out->lon, &out->lat);
    out->dist_m = (float)(sqrtf(p->d2) * f.unit_m);
    out->bearing = bearing_of(p->dx, p->dy);
    out->index = p->i;
    out->time_ms = fix->time_ms;
    return MM_OK;
}

/*
 * minimap navigation: GPS fixes on the roads of a map and on a route (see minimap_nav.h)
 *
 * Road geometry is handled by mm_snap() of the driver; this module turns a fix into the
 * driver's units, decides whether its course can be trusted, and turns the result back into
 * a position. A route is followed on its own points, and its next manoeuvre is decided from
 * what the route carries beside them: its roads and its junctions. Floating point is used a
 * few times per fix and for the few route elements near it, never per road.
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

/* ---------------------------------------------------------------- the next manoeuvre
 * What the route carries decides: its roads (name, class, roundabout), its junctions with
 * the side of a fork's other road, and its own change of direction at a junction. */
typedef struct { float ox, oy, lx, ly, left; } rt_walk;

/* one more straight bit of the route, up to (x, y) relative to the start of its element */
static void rt_walk_pt(void *user, float x, float y)
{
    rt_walk *w = (rt_walk *)user;
    if (w->left <= 0.0f)
        return;
    x += w->ox;
    y += w->oy;
    float dx = x - w->lx, dy = y - w->ly, d = sqrtf(dx * dx + dy * dy);
    if (d >= w->left) {                        /* the walk ends within this bit */
        float k = d > 0.0f ? w->left / d : 0.0f;
        x = w->lx + dx * k;
        y = w->ly + dy * k;
        d = w->left;
    }
    w->left = d < w->left ? w->left - d : 0.0f;
    w->lx = x;
    w->ly = y;
}

/* Where the route is 'look' file units behind point i (dir 1), or was that far before it
 * (dir -1), relative to the point: the route's direction at a junction is taken over a
 * length, because the first bit of a road at a junction is often short and askew. */
static void rt_look(const mm_route_pt *pt, uint32_t n, uint32_t i, int dir, float look, float *x, float *y)
{
    rt_walk w = {0.0f, 0.0f, 0.0f, 0.0f, look};
    for (uint32_t j = i; w.left > 0.0f && (dir > 0 ? j + 1 < n : j > 0); j = dir > 0 ? j + 1 : j - 1) {
        const mm_route_pt *a = &pt[j], *b = dir > 0 ? &pt[j + 1] : &pt[j - 1];
        float s = dir > 0 ? b->s : -a->s;     /* against the route an arc bulges to the other side */
        float dx = (float)(b->x - a->x), dy = (float)(b->y - a->y);
        w.ox = (float)(a->x - pt[i].x);
        w.oy = (float)(a->y - pt[i].y);
        if (s == 0.0f)
            rt_walk_pt(&w, dx, dy);
        else
            mm_arc_flatten(dx, dy, s, 0.5f, rt_walk_pt, &w);
    }
    *x = w.lx;
    *y = w.ly;
}

/* the change of the route's direction from before point i to behind point j (i <= j),
 * degrees, to the right positive */
static float rt_turn(const mm_route_pt *pt, uint32_t n, uint32_t i, uint32_t j, float look)
{
    float ax, ay, bx, by;
    rt_look(pt, n, i, -1, look, &ax, &ay);    /* it came from a: its direction was -a */
    rt_look(pt, n, j, 1, look, &bx, &by);
    float cross = ay * bx - ax * by, dot = -(ax * bx + ay * by);    /* (y points south) */
    if (cross == 0.0f && dot == 0.0f)
        return 0.0f;
    return atan2f(cross, dot) * (float)(180.0 / NAV_PI);
}

static int is_link(unsigned cls)
{
    return cls >= MM_MOTORWAY_LINK && cls <= MM_TERTIARY_LINK;
}

static int is_fast(unsigned cls)
{
    return cls == MM_MOTORWAY || cls == MM_TRUNK;
}

/* the road of the route's element that ends at point seg: the last one that begins before
 * that point */
static uint32_t rt_road(const mm_route *r, uint32_t seg)
{
    uint32_t k = 0, hi = r->n_road;
    while (hi - k > 1) {
        uint32_t mid = k + (hi - k) / 2;
        if (r->road[mid].pt < seg)
            k = mid;
        else
            hi = mid;
    }
    return k;
}

/* The angle by which the route turns at point i, 0 if it does not: no junction, less than
 * 'turn' degrees, or a junction that is another manoeuvre whatever its angle (on a
 * roundabout, into one, from a motorway onto a ramp). */
static float rt_turn_at(const mm_route *r, uint32_t i, float look, float turn)
{
    if (!MM_ROUTE_JUNCTION(r, i))
        return 0.0f;
    const mm_route_road *a = &r->road[rt_road(r, i)];
    if (a->attr & MM_ATTR_ROUNDABOUT)
        return 0.0f;
    if (a + 1 < r->road + r->n_road && a[1].pt == i &&
        ((a[1].attr & MM_ATTR_ROUNDABOUT) || (is_fast(a->cls) && is_link(a[1].cls))))
        return 0.0f;
    float an = rt_turn(r->pt, r->n, i, i, look);
    return fabsf(an) >= turn ? an : 0.0f;
}

/* the nearest point after point i (dir 1) or before it (dir -1), within 'reach' file units
 * of route, at which the route turns, and by how much; 0 = none */
static uint32_t rt_turn_near(const mm_route *r, uint32_t i, int dir, float reach, float look, float turn, float *an)
{
    for (uint32_t j = i; dir > 0 ? j + 2 < r->n : j > 1;) {
        reach -= rt_length(r->pt, dir > 0 ? j + 1 : j);
        if (reach < 0.0f)
            break;
        j = dir > 0 ? j + 1 : j - 1;
        *an = rt_turn_at(r, j, look, turn);
        if (*an != 0.0f)
            return j;
    }
    return 0;
}

/* Road k of the route is part of a roundabout: the first road after it that is not, which
 * begins at the point where the route leaves the roundabout (n_road: it ends on it). */
static uint32_t ring_end(const mm_route *r, uint32_t k)
{
    while (k < r->n_road && (r->road[k].attr & MM_ATTR_ROUNDABOUT))
        k++;
    return k;
}

/* the junctions of the route from point a to point b: on a roundabout its exits */
static unsigned exits(const mm_route *r, uint32_t a, uint32_t b)
{
    unsigned c = 0;
    for (uint32_t i = a; i <= b; i++)
        c += MM_ROUTE_JUNCTION(r, i) != 0;
    return c > 255 ? 255 : c;
}

/* Look for the next manoeuvre ahead of the position (nav->seg, base) and keep it in the
 * state. look: the length over which a direction is taken, file units. */
static void rt_next(mm_nav_route *nav, const mm_route *r, const mm_nav_opts *opt, float look, float merge)
{
    float turn = opt && opt->turn_deg > 0.0f ? opt->turn_deg : MM_NAV_TURN_DEG;
    float slight = opt && opt->slight_deg > 0.0f ? opt->slight_deg : MM_NAV_SLIGHT_DEG;
    float sharp = opt && opt->sharp_deg > 0.0f ? opt->sharp_deg : MM_NAV_SHARP_DEG;
    unsigned skip = opt ? opt->skip : 0;
    const mm_route_road *road = r->road;
    uint32_t n = r->n, nr = r->n_road, seg = nav->seg;
    mm_nav_manoeuvre *m = &nav->man;
    memset(m, 0, sizeof *m);
    m->name = -1;
    nav->looked = 1;
    nav->man_from = seg;
    nav->man_to = n - 1;
    nav->man_base = nav->total;
    if (!road || !nr || !r->junction)
        return;                               /* a route without these: nothing can be said */

    uint32_t k = rt_road(r, seg);             /* the road the vehicle is on */
    uint32_t at = n - 1, after = nr;          /* nothing on the way: the goal */
    unsigned type = MM_NAV_ARRIVE, exit = 0;
    int side = 0;
    float ang = 0.0f;
    if (seg && (road[k].attr & MM_ATTR_ROUNDABOUT)) {
        /* on a roundabout: the exits pass one by one, so this holds for one element */
        uint32_t j = ring_end(r, k);
        if (j < nr && !((skip >> MM_NAV_ROUNDABOUT_EXIT) & 1)) {
            type = MM_NAV_ROUNDABOUT_EXIT;
            at = road[j].pt;
            after = j;
            exit = exits(r, seg, at);
            nav->man_to = seg;
        }
    } else {
        for (uint32_t i = seg ? seg : 1; i + 1 < n; i++) {
            while (k + 1 < nr && road[k + 1].pt < i)
                k++;
            int chg = k + 1 < nr && road[k + 1].pt == i;      /* another road begins here */
            unsigned jn = MM_ROUTE_JUNCTION(r, i), t = 0;
            if (!chg && !jn)
                continue;
            const mm_route_road *a = &road[k], *b = chg ? a + 1 : a;
            uint32_t next = chg ? k + 1 : k, end = i;
            unsigned ex = 0;
            int sd = 0;
            float an = 0.0f;
            if (b->attr & MM_ATTR_ROUNDABOUT) {
                /* into a roundabout: one manoeuvre up to the point where the route leaves it */
                next = ring_end(r, k + 1);
                end = next < nr ? road[next].pt : n - 1;
                ex = next < nr ? exits(r, i + 1, end) : 0;
                t = MM_NAV_ROUNDABOUT;
            } else {
                int renamed = chg && !(b->flags & MM_ROUTE_SAME_NAME);
                float tn = rt_turn_at(r, i, look, turn), qn;
                uint32_t q;
                if (tn != 0.0f && (q = rt_turn_near(r, i, -1, merge, look, turn, &qn)) != 0 && (qn < 0.0f) == (tn < 0.0f)) {
                    /* the route has just turned this way: this junction is the end of that
                     * turn, which was announced as a whole */
                    jn = 0;
                    tn = 0.0f;
                }
                if (jn) {
                    an = rt_turn(r->pt, n, i, i, look);
                    /* the side: away from a fork's other road, else that of the route's bend */
                    sd = jn == MM_ROUTE_JUNCTION_LEFT ? 1 : jn == MM_ROUTE_JUNCTION_RIGHT ? -1 : (an > 0.0f) - (an < 0.0f);
                }
                if (chg && is_fast(a->cls) && is_link(b->cls)) {
                    t = MM_NAV_EXIT;
                } else if (tn != 0.0f) {
                    /* with the turns to the same side that follow closely: one turn, from
                     * the direction before the first to the direction after the last */
                    uint32_t last = i;
                    while ((q = rt_turn_near(r, last, 1, merge, look, turn, &qn)) != 0 && (qn < 0.0f) == (tn < 0.0f))
                        last = q;
                    if (last != i) {
                        an = rt_turn(r->pt, n, i, last, look);
                        if ((an < 0.0f) != (tn < 0.0f))       /* more than half a circle */
                            an = tn < 0.0f ? -180.0f : 180.0f;
                        next = rt_road(r, last + 1);
                    }
                    float aa = fabsf(an);
                    t = aa < slight ? MM_NAV_TURN_SLIGHT : aa < sharp ? MM_NAV_TURN : MM_NAV_TURN_SHARP;
                    sd = tn < 0.0f ? -1 : 1;
                } else if (jn >= MM_ROUTE_JUNCTION_LEFT && ((chg && (renamed || a->cls != b->cls)) || is_link(a->cls))) {
                    t = MM_NAV_KEEP;
                } else if (chg && is_link(a->cls) && is_fast(b->cls)) {
                    t = MM_NAV_JOIN;
                } else if (renamed && b->name >= 0) {
                    t = MM_NAV_NAME;
                }
                if (t == MM_NAV_JOIN || t == MM_NAV_NAME) {
                    sd = 0;
                    an = 0.0f;
                }
            }
            if (t && !((skip >> t) & 1)) {
                type = t;
                at = i;
                after = next;
                exit = ex;
                side = sd;
                ang = an;
                break;
            }
            if (t == MM_NAV_ROUNDABOUT)       /* not wanted: on from where the route leaves it */
                i = end;
        }
    }
    if ((skip >> type) & 1)                   /* (the goal, not wanted) */
        return;
    m->type = (uint8_t)type;
    m->index = at;
    m->side = (int8_t)side;
    m->exit = (uint8_t)exit;
    m->angle = (int16_t)lroundf(ang);
    if (after < nr) {
        m->name = road[after].name;
        m->map = road[after].map;
    }
    if (type != MM_NAV_ROUNDABOUT_EXIT)
        nav->man_to = at;
    float base = nav->base;
    for (uint32_t j = seg ? seg : 1; j <= at; j++)
        base += rt_length(r->pt, j);
    nav->man_base = base;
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

    /* the next manoeuvre: looked for again when the position has passed it (or lies before
     * the place it was looked for from) */
    if (!nav->looked || nav->seg < nav->man_from || nav->seg > nav->man_to)
        rt_next(nav, r, opt, (float)(MM_NAV_TURN_LOOK_M / f.unit_m), (float)(MM_NAV_TURN_MERGE_M / f.unit_m));
    out->road = r->road && r->n_road ? rt_road(r, nav->seg) : r->n_road;
    out->next = nav->man;
    float ahead = nav->man_base - done;
    out->next.dist_m = nav->total > 0.0f && ahead > 0.0f ? r->length_m * (ahead / nav->total) : 0.0f;

    mm_world_to_lonlat((uint32_t)(f.x + (int32_t)lroundf(p->qx)) << f.sh, (uint32_t)(f.y + (int32_t)lroundf(p->qy)) << f.sh,
                       &out->lon, &out->lat);
    out->dist_m = (float)(sqrtf(p->d2) * f.unit_m);
    out->bearing = bearing_of(p->dx, p->dy);
    out->index = p->i;
    out->time_ms = fix->time_ms;
    return MM_OK;
}

/* ---------------------------------------------------------------- a line onto the roads */
#define MATCH_EPS_M 2.0f           /* a road that the line only touches at an end is not the line's */
#define MATCH_GAP_M 20.0f          /* step along the line where it finds no road */
#define MATCH_STEPS 100000         /* most steps along one line */
/* How far behind the end of a segment the next one is looked for, metres. Far first: two
 * roads that leave a junction side by side (a slip road begins along its road) have parted
 * there, and the nearer one is the line's. Closer for the roads that are shorter. */
static const float match_probe_m[] = {45.0f, 20.0f, 8.0f, 2.0f, 0.7f};
/* beside the line: where the nearest road is not the line's, the next one to the left or to
 * the right may be (a line a few metres off its road, at a fork) */
static const float match_side_m[] = {0.0f, 10.0f, -10.0f};

/* a position on the line: on its part from point i to point i + 1 */
typedef struct {
    const double *ll;
    int n_pts, sh, i;
    int32_t ax, ay;                /* point i, file units */
    float dx, dy, len;             /* direction (unit vector) and length of the part */
    float t;                       /* distance from point i */
    float s;                       /* distance from the start of the line */
} mline;

static void ml_part(mline *m)
{
    uint32_t wx, wy;
    mm_lonlat_to_world(m->ll[2 * m->i], m->ll[2 * m->i + 1], &wx, &wy);
    m->ax = (int32_t)(wx >> m->sh);
    m->ay = (int32_t)(wy >> m->sh);
    mm_lonlat_to_world(m->ll[2 * m->i + 2], m->ll[2 * m->i + 3], &wx, &wy);
    float dx = (float)((int32_t)(wx >> m->sh) - m->ax), dy = (float)((int32_t)(wy >> m->sh) - m->ay);
    m->len = sqrtf(dx * dx + dy * dy);
    if (m->len > 0.0f) {                       /* (a part without length keeps the direction before it) */
        m->dx = dx / m->len;
        m->dy = dy / m->len;
    }
    m->t = 0.0f;
}

/* forward by d; 0 = the end of the line is reached */
static int ml_move(mline *m, float d)
{
    for (;;) {
        float rest = m->len - m->t;
        if (d < rest) {
            m->t += d;
            m->s += d;
            return 1;
        }
        d -= rest;
        m->s += rest;
        m->t = m->len;
        if (m->i + 2 >= m->n_pts)
            return 0;
        m->i++;
        ml_part(m);
    }
}

/* How near the line comes to (x, y) between the position m and 'reach' further on.
 * *at: how far from m that nearest point lies. */
static float ml_near(const mline *m, float reach, int32_t x, int32_t y, float *at)
{
    mline p = *m;
    float best = -1.0f, done = 0.0f;
    *at = 0.0f;
    for (;;) {
        float hi = p.len - p.t < reach - done ? p.len : p.t + (reach - done);
        float px = (float)(x - p.ax), py = (float)(y - p.ay);
        float u = px * p.dx + py * p.dy;       /* the point's place along this part */
        u = u < p.t ? p.t : (u > hi ? hi : u);
        float ex = px - p.dx * u, ey = py - p.dy * u, d = ex * ex + ey * ey;
        if (best < 0.0f || d < best) {
            best = d;
            *at = done + (u - p.t);
        }
        done += hi - p.t;
        if (done >= reach || p.i + 2 >= p.n_pts)
            break;
        p.i++;
        ml_part(&p);
    }
    return sqrtf(best);
}

/* a road segment under the line, in the line's direction */
typedef struct {
    int32_t ax, ay, bx, by;        /* from A to B */
    float len, rem;                /* its length; what is left of it from the place it was found */
    uint8_t cls;
} mseg;

typedef struct {
    mm_map *const *maps;
    int n_maps;
    mm_cache *cache;
    mm_snap_opts so;
    float radius;
    int err;
} mctx;

/* the segment under the position p, or 'side' units to the right of it: 1 = there is one
 * within the radius */
static int match_at(mctx *c, const mline *p, float side, uint16_t classes, mseg *g)
{
    mm_road_pt rp;
    c->so.classes = classes;
    c->so.dir_x = p->dx;
    c->so.dir_y = p->dy;
    int e = mm_snap(c->maps, c->n_maps, p->ax + (int32_t)lroundf(p->dx * p->t - p->dy * side),
                    p->ay + (int32_t)lroundf(p->dy * p->t + p->dx * side), c->radius, &c->so, c->cache, &rp);
    if (e) {
        if (e != MM_E_NOROAD)
            c->err = e;
        return 0;
    }
    int fw = rp.along >= 0;
    g->ax = fw ? rp.ax : rp.bx;
    g->ay = fw ? rp.ay : rp.by;
    g->bx = fw ? rp.bx : rp.ax;
    g->by = fw ? rp.by : rp.ay;
    g->len = rp.la + rp.lb;
    g->rem = fw ? rp.lb : rp.la;
    g->cls = rp.cls;
    return 1;
}

static int same_seg(const mseg *a, const mseg *b)
{
    return a->ax == b->ax && a->ay == b->ay && a->bx == b->bx && a->by == b->by && fabsf(a->len - b->len) <= 0.01f * b->len + 2.0f;
}

/* Does the line go on along a road that begins where g ends? p: the line where it passes
 * that end. A road that only leaves the last junction the same way as the line's does not
 * lead to the roads the line runs on next. 1 = yes, or nothing there says no. */
static int match_goes_on(mctx *c, const mline *p, float total, float unit_m, uint16_t classes, const mseg *g)
{
    static const float ahead_m[] = {2.0f, 20.0f};
    int seen = 0;
    for (int k = 0; k < 2 && !c->err; k++) {
        mline r = *p;
        mseg q;
        if (r.s + ahead_m[k] / unit_m >= total)
            break;
        ml_move(&r, ahead_m[k] / unit_m);
        if (!match_at(c, &r, 0.0f, classes, &q))
            continue;
        if (same_seg(&q, g) || (q.ax == g->bx && q.ay == g->by))
            return 1;
        seen = 1;
    }
    return !seen;
}

/* How much of a first or last segment of the length len must lie under the line: the part
 * asked for, and in any case more than the line touches of a road that only begins or ends
 * where the line does. */
static float match_need(float min_part, float len, float eps)
{
    float need = min_part * len, touch = 2.0f * eps < 0.5f * len ? 2.0f * eps : 0.5f * len;
    return need > touch ? need : touch;
}

int mm_nav_match_line(mm_map *const *maps, int n_maps, const double *lonlat, int n_pts,
                      const mm_nav_match_opts *opt, mm_cache *cache,
                      mm_route_edge *edge, int max_edge, mm_route_event *ev, mm_nav_match *res)
{
    mm_nav_match out = {0.0f, 0.0f, 0, 0};
    int n = 0;                                 /* segments found; the first max_edge are stored */
    mctx c;
    memset(&c, 0, sizeof c);
    if (ev)
        ev->n = 0;
    if (n_pts >= 2 && n_maps > 0 && lonlat) {
        int bits = maps[0]->h.coord_bits;
        if (bits < 1 || bits > 31)
            return MM_E_FORMAT;
        for (int i = 0; i < n_pts; i++)        /* outside the projection, or not numbers */
            if (!(lonlat[2 * i + 1] > -85.0 && lonlat[2 * i + 1] < 85.0) || !(lonlat[2 * i] >= -180.0 && lonlat[2 * i] <= 180.0))
                return MM_E_NOROAD;
        float unit_m = (float)(NAV_EARTH_M * cos(lonlat[1] * NAV_PI / 180.0) / (double)(1u << bits));
        float angle = opt && opt->max_angle > 0.0f ? opt->max_angle : MM_NAV_MAX_ANGLE;
        float eps = MATCH_EPS_M / unit_m, min_part = opt ? opt->min_part : 0.0f;
        uint16_t classes = opt ? opt->classes : 0;
        c.maps = maps;
        c.n_maps = n_maps;
        c.cache = cache;
        c.radius = (opt && opt->radius_m > 0.0f ? opt->radius_m : MM_NAV_MATCH_RADIUS_M) / unit_m;
        c.so.dir_cos = cosf((angle < 90.0f ? angle : 90.0f) * (float)(NAV_PI / 180.0));
        mline m;
        memset(&m, 0, sizeof m);
        m.ll = lonlat;
        m.n_pts = n_pts;
        m.sh = 32 - bits;
        m.dx = 1.0f;
        ml_part(&m);
        mline end = m;                         /* the length of the line */
        ml_move(&end, 1e30f);
        float total = end.s;
        mseg last;                             /* the segment the line is on, if 'have' */
        int have = 0;
        for (int step = 0; total - m.s > eps && !c.err; step++) {
            if (step >= MATCH_STEPS) {
                c.err = MM_E_LIMIT;
                break;
            }
            /* The next segment: looked for at several places ahead. It must begin where the
             * last one ends, and the line must pass its far end, unless the line ends on it:
             * near a junction the nearest road is often one that only leaves it the same
             * way. Failing that, the road found furthest ahead is taken, with a gap. */
            mseg g, loose;
            memset(&g, 0, sizeof g);           /* (set whenever they are read: 'got', 'any') */
            memset(&loose, 0, sizeof loose);
            float at = 0.0f;                   /* from m to where the line passes the end of g */
            float loose_d = 0.0f, still_d = 0.0f;   /* from m to where 'loose' was found; to the end of 'last' */
            int got = 0, any = 0, on = 0;      /* got: 1 = it fits, 2 = and the line goes on from it */
            const unsigned n_probe = sizeof match_probe_m / sizeof match_probe_m[0];
            for (unsigned j = 0; j < n_probe && got < 2 && !c.err; j++) {
                /* without a segment to go on from (the start of the line, or behind a part
                 * without roads) the nearest place first: nothing may be skipped there */
                unsigned k = have ? j : n_probe - 1 - j;
                float d = match_probe_m[k] / unit_m;
                if (m.s + d >= total) {
                    if (k + 1 < n_probe)
                        continue;
                    d = 0.5f * (total - m.s);  /* (the line ends before the nearest probe) */
                }
                mline p = m;
                ml_move(&p, d);
                for (unsigned w = 0; w < sizeof match_side_m / sizeof match_side_m[0] && got < 2 && !c.err; w++) {
                    uint16_t mask = classes;
                    for (int turn = 0; turn < 2 && got < 2; turn++) {
                        mseg q;
                        if (!match_at(&c, &p, match_side_m[w] / unit_m, mask, &q))
                            break;
                        if (have && same_seg(&q, &last)) {
                            if (!w) {          /* not yet past the end of the last one */
                                still_d = p.s - m.s + q.rem;
                                on = 1;
                            }
                            break;
                        }
                        int joins = !have || (q.ax == last.bx && q.ay == last.by);
                        int ends_on = total - p.s < q.rem - c.radius;
                        float a = 0.0f;        /* from m to where the line passes its end */
                        if (joins && (ends_on || ml_near(&m, p.s - m.s + q.rem + 2.0f * c.radius, q.bx, q.by, &a) <= 0.5f * c.radius)) {
                            mline e = m;
                            if (ends_on)
                                a = total - m.s;
                            int on_end = !ml_move(&e, a);
                            int fits = on_end || match_goes_on(&c, &e, total, unit_m, classes, &q) ? 2 : 1;
                            if (fits > got) {
                                g = q;
                                at = a;
                                got = fits;
                            }
                            break;
                        }
                        if (!any && !w) {      /* (the one furthest ahead is kept) */
                            loose = q;
                            loose_d = p.s - m.s;
                            any = 1;
                        }
                        /* another road of the same kind may hide the right one: once more
                         * without this one's class (a ramp beside its motorway) */
                        mask = (uint16_t)((mask ? mask : 0x7FFF) & ~(1u << q.cls));
                        if (!mask)
                            break;
                    }
                }
            }
            if (c.err)
                break;
            if (!got && on && !any) {          /* still on the last segment: to its end */
                if (!ml_move(&m, still_d + eps))
                    break;
                continue;
            }
            if (!got && !any) {                /* no road here */
                if (!ml_move(&m, MATCH_GAP_M / unit_m))
                    break;
                have = 0;
                continue;
            }
            /* What of it lies under the line. A segment that fits begins where the line is
             * (or before it, at the line's start): the line up to its end. One that does not
             * join: from the place it was found back to its start and on to its end. */
            float under = at < g.len ? at : g.len;
            if (!got) {
                g = loose;
                float back = g.len - g.rem < loose_d ? g.len - g.rem : loose_d;
                float fore = g.rem < total - m.s - loose_d ? g.rem : total - m.s - loose_d;
                under = back + fore;
                at = loose_d + fore;
                if (have)
                    out.gaps++;
            }
            if (under >= match_need(min_part, g.len, eps)) {
                if (n < max_edge) {
                    edge[n].ax = g.ax; edge[n].ay = g.ay; edge[n].bx = g.bx; edge[n].by = g.by;
                    edge[n].len = g.len;
                    edge[n].both = 0;
                }
                n++;
                out.matched_m += under;
            }
            last = g;
            have = 1;
            float before = m.s;
            ml_move(&m, at);                   /* to where the line passes its end */
            if (m.s <= before + 0.5f && !ml_move(&m, eps))
                break;
        }
        out.line_m = total * unit_m;
        out.matched_m = (out.matched_m < total ? out.matched_m : total) * unit_m;
    }
    int stored = n < max_edge ? n : max_edge;
    if (ev && stored > 0) {
        ev->box.x0 = ev->box.x1 = edge[0].ax;
        ev->box.y0 = ev->box.y1 = edge[0].ay;
        for (int k = 0; k < stored; k++) {
            const int32_t px[2] = {edge[k].ax, edge[k].bx}, py[2] = {edge[k].ay, edge[k].by};
            for (int j = 0; j < 2; j++) {
                if (px[j] < ev->box.x0) ev->box.x0 = px[j];
                if (px[j] > ev->box.x1) ev->box.x1 = px[j];
                if (py[j] < ev->box.y0) ev->box.y0 = py[j];
                if (py[j] > ev->box.y1) ev->box.y1 = py[j];
            }
        }
        ev->n = (uint16_t)stored;
    }
    out.n = (uint16_t)(n > 0xFFFF ? 0xFFFF : n);
    if (res)
        *res = out;
    return c.err ? c.err : (n > max_edge ? MM_E_LIMIT : MM_OK);
}

/* ---------------------------------------------------------------- events on the route ahead */
int mm_nav_route_ahead(const mm_nav_route *nav, const mm_route *r,
                       const mm_route_event *ev, int n_ev, const mm_route_edge *edge, int n_edge,
                       const uint8_t *speed_kmh, mm_nav_ahead *out)
{
    static const uint8_t defaults[MM_CLASS_COUNT] = MM_ROUTE_SPEED_KMH;
    memset(out, 0, sizeof *out);
    out->closed_m = out->slow_m = -1.0f;
    if (!r->pt || r->n < 2 || nav->pt != r->pt || nav->n != r->n || nav->seg >= r->n)
        return MM_E_NOROUTE;
    if (!ev || !edge || n_ev <= 0 || n_edge <= 0 || !(nav->total > 0.0f))
        return MM_OK;
    if (!speed_kmh)
        speed_kmh = defaults;
    const mm_route_pt *pt = r->pt;
    float unit_m = r->length_m / nav->total;
    float done = nav->base + (nav->seg ? nav->t * rt_length(pt, nav->seg) : 0.0f);
    float s = 0.0f;                            /* length of the route before point i */
    for (uint32_t i = 0; i + 1 < r->n; i++) {
        if (i)
            s += rt_length(pt, i);
        /* Does a listed segment begin at this point, and does the route run over it: to its
         * other connection point, over its length? Of several the slowest counts. */
        unsigned pct = 100;
        float len = 0.0f;
        int which = 0;
        for (int k = 0; k < n_ev && pct; k++) {
            const mm_rect *b = &ev[k].box;
            if (ev[k].speed_pct >= pct || pt[i].x < b->x0 || pt[i].x > b->x1 || pt[i].y < b->y0 || pt[i].y > b->y1)
                continue;
            int end = ev[k].first + ev[k].n < n_edge ? ev[k].first + ev[k].n : n_edge;
            for (int q = ev[k].first; q < end; q++) {
                const mm_route_edge *e = &edge[q];
                int fw = e->ax == pt[i].x && e->ay == pt[i].y;
                if (!fw && !(e->both && e->bx == pt[i].x && e->by == pt[i].y))
                    continue;
                int32_t tx = fw ? e->bx : e->ax, ty = fw ? e->by : e->ay;
                float lim = 0.01f * e->len + 2.0f, acc = 0.0f;
                uint32_t j = i;
                while (++j < r->n) {
                    acc += rt_length(pt, j);
                    if ((pt[j].x == tx && pt[j].y == ty) || acc > e->len + lim)
                        break;
                }
                if (j < r->n && pt[j].x == tx && pt[j].y == ty && fabsf(acc - e->len) <= lim) {
                    pct = ev[k].speed_pct;
                    len = acc;
                    which = k;
                    break;
                }
            }
        }
        if (pct >= 100 || s + len <= done)
            continue;                          /* not listed, or behind the vehicle */
        float from = s > done ? (s - done) * unit_m : 0.0f;
        float part = (s > done ? len : s + len - done) * unit_m;       /* what of it is ahead */
        if (!pct) {
            if (out->closed_m < 0.0f) {
                out->closed_m = from;
                out->closed_event = (uint16_t)which;
            }
            continue;
        }
        if (out->slow_m < 0.0f) {
            out->slow_m = from;
            out->slow_event = (uint16_t)which;
        }
        out->slow_len_m += part;
        unsigned cls = r->n_road ? r->road[rt_road(r, i + 1)].cls : MM_CLASS_COUNT;
        if (cls < MM_CLASS_COUNT && speed_kmh[cls])
            out->delay_s += part * 3.6f / (float)speed_kmh[cls] * (100.0f / (float)pct - 1.0f);
    }
    return MM_OK;
}

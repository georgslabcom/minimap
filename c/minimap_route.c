/*
 * minimap route search (see minimap.h and FORMAT.md 4.1)
 *
 * A* over the connection points of the road pieces. Nothing is precomputed: when a junction
 * is expanded, the pieces through it are read from the tiles around it (through the tile
 * cache, filtered by the pieces' bounding boxes). Junctions are matched by their exact
 * coordinates, also across tiles and region files.
 *
 * Work memory, per junction: node 16 bytes + heap slot 2 + hash slots ~4.
 *
 * The route that is found is written out from the tiles once more (store_route): its points,
 * the roads it runs on and its junctions, which is all that the navigation module reads.
 */
#include <math.h>
#include <string.h>

#include "minimap_route.h"
#ifdef MM_ROUTE_DEBUG
#include <stdio.h>
#endif

#define EMPTY 0xFFFFu
#define CLOSED 0xFFFEu
#define START 0u
#define GOAL 1u
#define EXT_SLOTS 64

static const uint8_t default_speed[MM_CLASS_COUNT] = MM_ROUTE_SPEED_KMH;

typedef struct {
    int32_t x, y;
    float f;             /* g + h */
    uint16_t parent;
    uint16_t hpos;       /* position in the heap, CLOSED, or EMPTY */
} rnode;

typedef struct {
    const mm_map *m;
    int32_t tx, ty;
    mm_rect r;
    uint8_t valid, has;
} ext_slot;

/* a road from the current point to a neighbouring connection point */
typedef struct {
    int32_t x, y;
    float cost;                   /* seconds */
} edge_t;

#define MAX_EDGES 32              /* roads leaving one junction (real data: < 16) */

/* The roads without through traffic that belong to the start (or to the goal): the
 * connection points that are reached from its road over such roads alone, as offsets from
 * the point on the road. 'wide': they are too many or too far for the list. */
typedef struct {
    uint8_t n, wide;
    int16_t dx[MM_ROUTE_ZONE], dy[MM_ROUTE_ZONE];
} zone_t;
#define FORK_ROADS 8              /* other roads at a junction whose directions are compared */
#define MAX_PASS 4096             /* longest run of pass-through points followed at once */

typedef struct {
    mm_map *const *maps;
    int n_maps;
    mm_cache *cache;
    rnode *node;
    uint16_t *heap, *hash;
    uint32_t cap, n, nheap, hmask;
    float kcls[MM_CLASS_COUNT];   /* seconds per unit, per class */
    uint16_t usable;              /* bit per class: it has a speed, so it is driven */
    float kh;                     /* heuristic: seconds per unit at top speed */
    int32_t gx, gy, sx, sy;
    float near2, mid2, far2;      /* squared radii, units */
    mm_road_pt s0, s1;            /* start and goal on their roads (mm_snap) */
    float turn_fw, turn_bw;       /* seconds added for leaving the start towards B / towards A when
                                   * that is against the direction of travel, else 0 */
    int full;                     /* out of nodes */
    ext_slot ext[EXT_SLOTS];
    uint32_t expanded, tile_visits, work_bytes;
    void (*yield)(void *user);
    void *yield_user;
    /* expansion state */
    uint16_t u;
    int32_t ux, uy;
    float gu;
    uint32_t passed;              /* pass-through points skipped */
    uint16_t *path;               /* the path found: node numbers, goal first (path_list) */
    uint32_t path_len;
    /* gather: the roads leaving point (qx, qy) */
    int32_t qx, qy;
    edge_t *gout;
    int gn, gover;
    int cached_only, missed;      /* follow(): do not read tiles, only use cached ones */
    edge_t e1[MAX_EDGES], e2[MAX_EDGES];
    /* piece walk */
    int32_t lx, ly;               /* last connection point */
    int after_q;
    uint8_t pcls, pow_;
    uint8_t pshut;                /* the piece is a road without through traffic */
    /* roads without through traffic */
    uint8_t use_restricted;       /* 1 = they are roads like any other; 2 = outside the zones
                                   * they are taken at 'dear' times their time */
    uint8_t blocked;              /* the search left one aside that it would have taken */
    float dear;                   /* mm_route_opts.through_cost */
    float dear_s;                 /* seconds that it added to the route (build_geometry) */
    /* closed and slow roads (mm_route_opts.event, edge) */
    const mm_route_event *event;
    const mm_route_edge *edge;
    uint16_t n_event, n_edge;     /* n_edge 0 = none: nothing is looked up */
    mm_rect ebox;                 /* around all events */
    /* smaller roads around closed and very slow roads (class_ok, tile_cls) */
    uint8_t area;                 /* there are such events */
    uint8_t area_pct;             /* mm_route_opts.area_pct */
    mm_rect abox;                 /* around all of them */
    int32_t area_r[3];            /* near, mid, far around an event's box, units */
    float shut_cost;              /* mm_route_opts.closed_cost */
    uint16_t open[2];             /* closed events that are driven at that price: the start's
                                   * and the goal's (NO_EVENT = none) */
    uint16_t hit;                 /* the event that made edge_mult answer SHUT last */
    uint8_t open_all;             /* the last attempt: every closed road is driven at the price */
    uint8_t shut_seen;            /* the search left a closed road aside */
    uint8_t closed;               /* MM_ROUTE_START_CLOSED, MM_ROUTE_GOAL_CLOSED of this attempt */
    uint8_t shut_passed;          /* the route runs over a closed road (build_geometry) */
    /* the start's and the goal's own road, [0] driven from A to B, [1] from B to A (own_road) */
    float s_m[2];                 /* edge_mult of the start's */
    float s_c[2], g_c[2];         /* cost of the part between the point and its end, or SHUT */
    float s_sp[2][2], g_sp[2][2]; /* of that cost: [0] the seconds that a slow road adds,
                                   * [1] what the price of a closed road adds */
    float slow_s;                 /* seconds that slow roads add to the route (build_geometry) */
    uint8_t zmode;                /* gather collects such roads only, in both directions */
    zone_t zone[2];               /* of the start, of the goal */
    /* the route's roads and junctions, noted while its points are written (build_geometry) */
    mm_route_road *road_end;      /* road k is road_end[-1 - k]: they grow down towards the points */
    uint32_t n_road;
    mm_map *road_map;       /* the road of the last stretch: a new entry when one differs */
    int32_t road_name;
    uint8_t road_cls, road_attr;
    uint8_t *junc;                /* a bit per route point, for junc_cap points */
    uint32_t junc_cap;
    int32_t jpx, jpy;             /* the connection point before the route's last point */
    float fork_tan;               /* tangent of mm_route_opts.fork_deg */
    uint8_t allroads;             /* gather takes every road that is driven, whatever the
                                   * hierarchy and the rule for through traffic say */
    int err;                      /* storage or format error met while reading roads: ends the search */
} rctx_t;

/* ---------------------------------------------------------------- helpers */
#define elem_len mm_element_length

/* Roads of a class with speed 0 do not exist for the search. Tested per piece, before
 * anything is computed for it (and with whole numbers: this runs for every piece read). */
static int usable(const rctx_t *r, int cls)
{
    return cls < MM_CLASS_COUNT && ((r->usable >> cls) & 1);
}

/* The gap between two boxes along the axis where it is wider, 0 if they touch or overlap
 * (a point is a box without size). Whole numbers: this is asked for every minor road. */
static int32_t box_gap(const mm_rect *a, const mm_rect *b)
{
    int32_t gx = a->x0 > b->x1 ? a->x0 - b->x1 : (b->x0 > a->x1 ? b->x0 - a->x1 : 0);
    int32_t gy = a->y0 > b->y1 ? a->y0 - b->y1 : (b->y0 > a->y1 ? b->y0 - a->y1 : 0);
    return gx > gy ? gx : gy;
}

/* an event with smaller roads around it: a closed road, or a very slow one */
static int has_area(const rctx_t *r, const mm_route_event *ev)
{
    return ev->speed_pct <= r->area_pct && ev->n && ev->first < r->n_edge;
}

/* Which roads the events let in at q, a point or a tile: 0 = every class (q lies within
 * 'near' of an event's box), 1 = up to tertiary, 2 = up to secondary, 3 = none of them. */
static int area_level(const rctx_t *r, const mm_rect *q)
{
    int lvl = 3;
    if (!r->area || box_gap(&r->abox, q) > r->area_r[2])
        return lvl;
    for (unsigned i = 0; i < r->n_event && lvl; i++) {
        if (!has_area(r, &r->event[i]))
            continue;
        int32_t g = box_gap(&r->event[i].box, q);
        while (lvl && g <= r->area_r[lvl - 1])
            lvl--;
    }
    return lvl;
}

/* road hierarchy: all roads near start and goal, fewer further away
 *   near:  every class          mid: up to tertiary (+ links)
 *   far:   up to secondary      beyond: motorway, trunk, primary (+ links)
 * and the same around closed and very slow roads, measured from the event's box */
static int class_ok(const rctx_t *r, int cls, int32_t x, int32_t y)
{
    if (cls <= MM_PRIMARY || (cls >= MM_MOTORWAY_LINK && cls <= MM_PRIMARY_LINK))
        return 1;
    float ax = (float)(x - r->sx), ay = (float)(y - r->sy);
    float bx = (float)(x - r->gx), by = (float)(y - r->gy);
    float d = ax * ax + ay * ay, e = bx * bx + by * by;
    if (e < d)
        d = e;
    /* 0 = every class is let in up to 'near', 1 = tertiary up to 'mid', 2 = secondary up to 'far' */
    int lvl = cls >= MM_UNCLASSIFIED ? 0 : (cls == MM_TERTIARY || cls == MM_TERTIARY_LINK ? 1 : 2);
    if (d <= (lvl == 0 ? r->near2 : (lvl == 1 ? r->mid2 : r->far2)))
        return 1;
    if (!r->area)
        return 0;
    mm_rect q = {x, y, x, y};
    return area_level(r, &q) <= lvl;
}

static float rect_d2(const mm_rect *e, int32_t x, int32_t y)
{
    float dx = (float)(x < e->x0 ? e->x0 - x : (x > e->x1 ? x - e->x1 : 0));
    float dy = (float)(y < e->y0 ? e->y0 - y : (y > e->y1 ? y - e->y1 : 0));
    return dx * dx + dy * dy;
}

/* highest class that class_ok can accept anywhere in the tile */
static int tile_cls(const rctx_t *r, const mm_rect *ext)
{
    float d = rect_d2(ext, r->sx, r->sy), e = rect_d2(ext, r->gx, r->gy);
    if (e < d)
        d = e;
    int lvl = d <= r->near2 ? 0 : (d <= r->mid2 ? 1 : (d <= r->far2 ? 2 : 3));
    if (lvl && r->area) {
        int a = area_level(r, ext);
        if (a < lvl)
            lvl = a;
    }
    return lvl == 0 ? 255 : (lvl == 1 ? MM_TERTIARY_LINK : (lvl == 2 ? MM_SECONDARY_LINK : MM_PRIMARY_LINK));
}

static float heur(const rctx_t *r, int32_t x, int32_t y)
{
    float dx = (float)(x - r->gx), dy = (float)(y - r->gy);
    return sqrtf(dx * dx + dy * dy) * r->kh;
}

/* tile extent through a small cache (one flash read per tile and search): 1 = the tile has
 * roads, 0 = it has none, or its extent could not be read: then r->err is set */
static int tile_reach(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, mm_rect *out)
{
    uint32_t h = ((uint32_t)tx * 31u + (uint32_t)ty * 17u + (uint32_t)(uintptr_t)m) % EXT_SLOTS;
    ext_slot *s = &r->ext[h];
    if (!s->valid || s->m != m || s->tx != tx || s->ty != ty) {
        s->valid = 0;
        int e = mm_tile_extent(m, tx, ty, &s->r);
        if (e && e != MM_E_NOTILE) {
            r->err = e;                       /* not "no roads here": the search must end */
            return 0;
        }
        s->valid = 1;
        s->m = m;
        s->tx = tx;
        s->ty = ty;
        s->has = e == MM_OK;
    }
    *out = s->r;
    return s->has;
}

/* call visit(tile) for every tile of every map whose roads can reach the rectangle */
typedef int (*tile_fn)(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, const mm_rect *q,
                       const mm_rect *ext, void *arg);

static int for_tiles(rctx_t *r, const mm_rect *q, tile_fn fn, void *arg)
{
    for (int mi = 0; mi < r->n_maps; mi++) {
        mm_map *m = r->maps[mi];
        int sh = m->h.coord_bits - m->h.tile_level, ov = m->h.max_overhang;
        int32_t tx0 = (q->x0 >> sh) - ov, tx1 = (q->x1 >> sh) + ov;
        int32_t ty0 = (q->y0 >> sh) - ov, ty1 = (q->y1 >> sh) + ov;
        for (int32_t ty = ty0; ty <= ty1; ty++)
            for (int32_t tx = tx0; tx <= tx1; tx++) {
                mm_rect e;
                if (!tile_reach(r, m, tx, ty, &e)) {
                    if (r->err)
                        return r->err;
                    continue;
                }
                if (e.x1 < q->x0 || e.x0 > q->x1 || e.y1 < q->y0 || e.y0 > q->y1)
                    continue;
                int err = fn(r, m, tx, ty, q, &e, arg);
                if (err)
                    return err;
            }
    }
    return MM_OK;
}

/* ---------------------------------------------------------------- nodes, hash, heap */
static uint32_t hkey(int32_t x, int32_t y)
{
    return ((uint32_t)x * 0x9E3779B1u) ^ ((uint32_t)y * 0x85EBCA77u);
}

static int hash_find(rctx_t *r, int32_t x, int32_t y, int insert)
{
    uint32_t i = (hkey(x, y) >> 7) & r->hmask;
    for (;;) {
        uint16_t k = r->hash[i];
        if (k == EMPTY) {
            if (!insert)
                return -1;
            if (r->n >= r->cap) {
                r->full = 1;
                return -1;
            }
            k = (uint16_t)r->n++;
            r->hash[i] = k;
            r->node[k].x = x;
            r->node[k].y = y;
            r->node[k].hpos = EMPTY;
            return k;
        }
        if (r->node[k].x == x && r->node[k].y == y)
            return k;
        i = (i + 1) & r->hmask;
    }
}

static void heap_set(rctx_t *r, uint32_t pos, uint16_t k)
{
    r->heap[pos] = k;
    r->node[k].hpos = (uint16_t)pos;
}

static void heap_up(rctx_t *r, uint32_t pos)
{
    uint16_t k = r->heap[pos];
    float f = r->node[k].f;
    while (pos > 0) {
        uint32_t p = (pos - 1) / 2;
        if (r->node[r->heap[p]].f <= f)
            break;
        heap_set(r, pos, r->heap[p]);
        pos = p;
    }
    heap_set(r, pos, k);
}

static uint16_t heap_pop(rctx_t *r)
{
    uint16_t top = r->heap[0];
    uint16_t k = r->heap[--r->nheap];
    uint32_t pos = 0, n = r->nheap;
    if (n) {
        float f = r->node[k].f;
        for (;;) {
            uint32_t c = 2 * pos + 1;
            if (c >= n)
                break;
            if (c + 1 < n && r->node[r->heap[c + 1]].f < r->node[r->heap[c]].f)
                c++;
            if (r->node[r->heap[c]].f >= f)
                break;
            heap_set(r, pos, r->heap[c]);
            pos = c;
        }
        heap_set(r, pos, k);
    }
    r->node[top].hpos = CLOSED;
    return top;
}

/* reach node k (already known) with travel time g from node 'from' */
static void relax_k(rctx_t *r, uint16_t k, float g, uint16_t from, int32_t x, int32_t y)
{
    rnode *v = &r->node[k];
    if (v->hpos == CLOSED)
        return;
    float f = g + heur(r, x, y);
    if (v->hpos == EMPTY) {
        v->f = f;
        v->parent = from;
        heap_set(r, r->nheap++, k);
        heap_up(r, v->hpos);
    } else if (f < v->f) {
        v->f = f;
        v->parent = from;
        heap_up(r, v->hpos);
    }
}

static void relax(rctx_t *r, int32_t x, int32_t y, float cost)
{
    int k = hash_find(r, x, y, 1);
    if (k < 0)
        return;
    relax_k(r, (uint16_t)k, r->gu + cost, r->u, x, y);
}

/* ---------------------------------------------------------------- roads without through traffic */
/* May a road without through traffic be taken at (x, y) like any other road? Only where it
 * belongs to the start or to the goal: at a point of their zones, or, for a zone too large
 * to list, within the all-roads distance of the start (the goal). This is the one test of
 * the rule: the search, follow() and the geometry must take the same roads at the same
 * cost, or the route cannot be rebuilt. Where the answer is no, the road is left aside, or,
 * in the search that has to pass through such roads (use_restricted 2), it is dear. */
static int zone_has(const rctx_t *r, int32_t x, int32_t y)
{
    if (r->use_restricted == 1)
        return 1;
    for (int side = 0; side < 2; side++) {
        const zone_t *z = &r->zone[side];
        const mm_road_pt *s = side ? &r->s1 : &r->s0;
        int32_t dx = x - s->x, dy = y - s->y;
        if (z->wide) {
            if ((float)dx * (float)dx + (float)dy * (float)dy <= r->near2)
                return 1;
            continue;
        }
        for (int i = 0; i < z->n; i++)
            if (z->dx[i] == dx && z->dy[i] == dy)
                return 1;
    }
    return 0;
}

static void zone_add(zone_t *z, const mm_road_pt *s, int32_t x, int32_t y)
{
    int32_t dx = x - s->x, dy = y - s->y;
    if (z->wide)
        return;
    if (dx < -32767 || dx > 32767 || dy < -32767 || dy > 32767) {
        z->wide = 1;
        return;
    }
    for (int i = 0; i < z->n; i++)
        if (z->dx[i] == dx && z->dy[i] == dy)
            return;
    if (z->n >= MM_ROUTE_ZONE) {
        z->wide = 1;
        return;
    }
    z->dx[z->n] = (int16_t)dx;
    z->dy[z->n] = (int16_t)dy;
    z->n++;
}

/* ---------------------------------------------------------------- the roads at a point */
static int ex_piece(void *user, uint8_t cls, uint8_t oneway, uint8_t attr, int32_t sx, int32_t sy)
{
    rctx_t *r = (rctx_t *)user;
    r->lx = sx;
    r->ly = sy;
    r->pcls = cls;
    r->pow_ = oneway;
    r->pshut = 0;
    r->after_q = (sx == r->qx && sy == r->qy);
    if (r->zmode) {
        /* a zone: only the roads without through traffic, whatever their direction */
        r->pow_ = 0;
        return !usable(r, cls) || !(attr & MM_ATTR_NO_THROUGH);
    }
    r->pshut = (attr & MM_ATTR_NO_THROUGH) != 0;      /* decided per road at q, in take_edge */
    return !usable(r, cls);
}

static void add_edge(rctx_t *r, int32_t x, int32_t y, float cost)
{
    if (r->gn >= MAX_EDGES) {
        r->gover = 1;
        return;
    }
    r->gout[r->gn].x = x;
    r->gout[r->gn].y = y;
    r->gout[r->gn].cost = cost;
    r->gn++;
}

/* ---------------------------------------------------------------- closed and slow roads */
/* The cost of a closed road in a list of roads at a point. It stays in the list, because it
 * is a road at that junction, but nothing drives it: every reader of such a list tests for
 * it before it uses the cost. */
#define SHUT (-1.0f)
/* edge_mult: the road is closed, but driven at the price (the start's or the goal's event,
 * or the last attempt) */
#define OPENED (-2.0f)
#define NO_EVENT 0xFFFFu

/* both ends of a road lie in the box */
static int in_box(const mm_rect *b, int32_t ax, int32_t ay, int32_t bx, int32_t by)
{
    return ax >= b->x0 && ax <= b->x1 && ay >= b->y0 && ay <= b->y1 &&
           bx >= b->x0 && bx <= b->x1 && by >= b->y0 && by <= b->y1;
}

/* What the road of length len from the connection point (ax, ay) to the next one (bx, by)
 * costs against its own time: 1 = no event lists it, more = it is slow, SHUT = closed,
 * OPENED = closed and driven at the price.
 * Whole numbers decide whether a road can be listed at all: a search far from every event
 * pays the first test, a road inside an event's box a scan of that event's segments. */
static float edge_mult(rctx_t *r, int32_t ax, int32_t ay, int32_t bx, int32_t by, float len)
{
    if (!in_box(&r->ebox, ax, ay, bx, by))
        return 1.0f;
    unsigned pct = 100;
    int opened = 0;
    for (unsigned i = 0; i < r->n_event; i++) {
        const mm_route_event *ev = &r->event[i];
        if (ev->speed_pct >= pct || !in_box(&ev->box, ax, ay, bx, by))
            continue;
        uint32_t end = (uint32_t)ev->first + ev->n;
        if (end > r->n_edge)
            end = r->n_edge;
        uint32_t k = ev->first;
        for (; k < end; k++) {
            const mm_route_edge *e = &r->edge[k];
            if (!((e->ax == ax && e->ay == ay && e->bx == bx && e->by == by) ||
                  (e->both && e->ax == bx && e->ay == by && e->bx == ax && e->by == ay)))
                continue;
            /* the road graph rounds lengths to half units, and a length measured along the
             * geometry differs a little from both */
            if (fabsf(len - e->len) <= 0.01f * e->len + 2.0f)
                break;
        }
        if (k == end)
            continue;                         /* not a road of this event */
        if (ev->speed_pct) {
            pct = ev->speed_pct;
        } else if (r->open_all || i == r->open[0] || i == r->open[1]) {
            opened = 1;
        } else {
            r->hit = (uint16_t)i;
            return SHUT;
        }
    }
    if (opened)
        return OPENED;
    return pct >= 100 ? 1.0f : 100.0f / (float)pct;
}

/* the road of the piece from q to (x, y), of length len, if the hierarchy admits it there
 * and through traffic may take it at q */
static void take_edge(rctx_t *r, int32_t x, int32_t y, float len)
{
    float cost = len * r->kcls[r->pcls];
    if (r->allroads) {
        add_edge(r, x, y, cost);
        return;
    }
    if (!class_ok(r, r->pcls, x, y))
        return;
    if (r->pshut && !zone_has(r, r->qx, r->qy)) {
        if (!r->use_restricted) {
            r->blocked = 1;
            return;
        }
        cost *= r->dear;                      /* costs only grow: the estimate stays a lower bound */
    }
    if (r->n_edge && !r->zmode) {             /* (a zone is where such roads lead, open or not) */
        float m = edge_mult(r, r->qx, r->qy, x, y, len);
        if (m == SHUT) {
            r->shut_seen = 1;
            cost = SHUT;
        } else {
            cost *= m < 0.0f ? r->shut_cost : m;
        }
    }
    add_edge(r, x, y, cost);
}

static void ex_node(void *user, int32_t x, int32_t y, float len)
{
    rctx_t *r = (rctx_t *)user;
    if (r->after_q) {                         /* q -> this point, in drawing direction */
        take_edge(r, x, y, len);
        r->after_q = 0;
    }
    if (x == r->qx && y == r->qy) {
        if (!r->pow_)                         /* q -> previous point, against it */
            take_edge(r, r->lx, r->ly, len);
        r->after_q = 1;
    }
    r->lx = x;
    r->ly = y;
}

static int ex_tile(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, const mm_rect *q,
                   const mm_rect *ext, void *arg)
{
    (void)arg;
    mm_graph_cb cb = {ex_piece, ex_node, r};
    /* classes by the tile's distance (not the junction's): a tile is always read with the
     * same classes, so the cache never has to decode it again */
    int cls = r->allroads ? 255 : tile_cls(r, ext);
    if (r->cached_only && !mm_cache_has_graph(r->cache, m, tx, ty, cls)) {
        r->missed = 1;                        /* would need reading: let the search decide */
        return MM_OK;
    }
    r->tile_visits++;
    int e = mm_tile_graph(m, r->cache, tx, ty, cls, q, &cb);
    return e == MM_E_NOTILE ? MM_OK : e;
}

/* the usable roads leaving point (x, y): into out[], returns how many or an mm_err */
static int gather(rctx_t *r, int32_t x, int32_t y, edge_t *out)
{
    r->qx = x;
    r->qy = y;
    r->gout = out;
    r->gn = 0;
    r->gover = 0;
    mm_rect q = {x, y, x, y};
    int e = for_tiles(r, &q, ex_tile, NULL);
    if (e)
        return e;
    return r->gover ? MM_E_LIMIT : r->gn;
}

/* The zone of the start (side 0) or of the goal (side 1), for the hierarchy as it stands:
 * empty unless it lies on a road without through traffic. From the two ends of its stretch
 * of road, every connection point that such roads lead to, and on from those. */
static int zone_fill(rctx_t *r, int side)
{
    const mm_road_pt *s = side ? &r->s1 : &r->s0;
    zone_t *z = &r->zone[side];
    z->n = z->wide = 0;
    if (!(s->attr & MM_ATTR_NO_THROUGH) || r->use_restricted == 1)
        return MM_OK;
    zone_add(z, s, s->ax, s->ay);
    zone_add(z, s, s->bx, s->by);
    r->zmode = 1;
    int e = MM_OK;
    for (int i = 0; i < z->n && !z->wide; i++) {
        int n = gather(r, s->x + z->dx[i], s->y + z->dy[i], r->e2);
        if (n == MM_E_LIMIT) {
            z->wide = 1;                      /* more roads at one point than gather holds */
        } else if (n < 0) {
            e = n;
            break;
        }
        for (int k = 0; k < n; k++)
            zone_add(z, s, r->e2[k].x, r->e2[k].y);
    }
    r->zmode = 0;
    return e;
}

static int is_goal_end(const rctx_t *r, int32_t x, int32_t y)
{
    return (x == r->s1.ax && y == r->s1.ay) || (x == r->s1.bx && y == r->s1.by);
}

/* Follow the road from 'from' to (x, y) on through pass-through points: points where the
 * road just continues (no other usable road leaves; the road back is not counted). Only the
 * point where something happens (a junction, the goal's road) becomes a node of the search;
 * dead ends are dropped. This keeps the junctions in memory few: tile borders and side
 * roads that are not allowed at that distance cost nothing.
 * stop_x/y: reconstruction only, stop there. Returns the end point and its cost, or 0; 0
 * with r->err set if the roads at a point could not be read. */
static int follow(rctx_t *r, int32_t fx, int32_t fy, int32_t *x, int32_t *y, float *cost, int recon,
                  int32_t stop_x, int32_t stop_y)
{
    for (int step = 0; step < MAX_PASS; step++) {
        if (recon && *x == stop_x && *y == stop_y)
            return 1;
        if (is_goal_end(r, *x, *y) || (*x == r->ux && *y == r->uy))
            return 1;
        if (!recon && hash_find(r, *x, *y, 0) >= 0)
            return 1;                         /* already a node of the search */
        /* the search itself only looks at tiles already in the cache: following a road into
         * a tile that is not read yet would cost a decode the search may never need. Such a
         * point simply becomes a node. (Without a cache every tile is read anyway.) */
        r->cached_only = !recon && r->cache && r->cache->buf && r->cache->size;
        r->missed = 0;
        int n = gather(r, *x, *y, r->e2);
        r->cached_only = 0;
        if (r->missed)
            return 1;
        if (n == MM_E_LIMIT)
            return 1;                         /* too many roads to tell: keep the point */
        if (n < 0) {
            r->err = n;                       /* the roads could not be read: not a dead end */
            return 0;
        }
        int only = -1, cnt = 0;
        for (int i = 0; i < n; i++)
            if (r->e2[i].x != fx || r->e2[i].y != fy) {
                only = i;
                cnt++;
            }
        if (cnt != 1)
            return cnt > 1;                   /* junction: stop there; dead end: drop */
        if (r->e2[only].cost < 0.0f)
            return 0;                         /* the road goes on, but it is closed */
        fx = *x;
        fy = *y;
        *x = r->e2[only].x;
        *y = r->e2[only].y;
        *cost += r->e2[only].cost;
        if (!recon)
            r->passed++;
    }
    return 1;
}

/* The cost of a part of the start's or of the goal's own road, 'cost' at the road's own
 * speed, with the road's edge_mult m: SHUT = it is closed. A part without length is no
 * road: a start or goal at the very end of a closed road is at its junction. sp[0]: what a
 * slow road adds to the driving time of that part, sp[1]: what the price of a closed one
 * adds to its cost. */
static float part_cost(const rctx_t *r, float cost, float m, float *sp)
{
    sp[0] = sp[1] = 0.0f;
    if (cost == 0.0f)
        return 0.0f;
    if (m == SHUT)
        return SHUT;
    int priced = m < 0.0f;
    if (priced)
        m = r->shut_cost;
    sp[priced] = cost * m - cost;
    return cost * m;
}

/* The road that s lies on (the start's, the goal's), as events have it. m: its edge_mult,
 * [0] from A to B, [1] from B to A. c: the cost of the part of it that is driven in that
 * direction: from the start to B and to A, or (goal) from A and from B to the goal;
 * sp: per direction what part_cost gives. */
static void own_road(rctx_t *r, const mm_road_pt *s, int goal, float *m, float *c, float (*sp)[2])
{
    float k = r->kcls[s->cls];
    m[0] = m[1] = 1.0f;
    if (r->n_edge) {
        float len = s->la + s->lb;
        m[0] = edge_mult(r, s->ax, s->ay, s->bx, s->by, len);
        m[1] = edge_mult(r, s->bx, s->by, s->ax, s->ay, len);
    }
    c[0] = part_cost(r, (goal ? s->la : s->lb) * k, m[0], sp[0]);
    c[1] = part_cost(r, (goal ? s->lb : s->la) * k, m[1], sp[1]);
}

/* The start's and the goal's own road for this attempt. If the start has no open way off
 * its road, or the goal none onto its road, it lies on a closed road: the roads of that
 * event are then driven at the price (r->open), and both roads are looked at again, because
 * one event may hold both. */
static void own_roads(rctx_t *r)
{
    float gm[2];
    r->open[0] = r->open[1] = NO_EVENT;
    r->closed = 0;
    for (int pass = 0; pass < 2; pass++) {
        for (int side = 0; side < 2; side++) {
            const mm_road_pt *s = side ? &r->s1 : &r->s0;
            float *c = side ? r->g_c : r->s_c;
            r->hit = NO_EVENT;
            own_road(r, s, side, side ? gm : r->s_m, c, side ? r->g_sp : r->s_sp);
            /* the second direction: only on a two-way road, or from the very end of the road */
            int two = !s->oneway || (side ? (s->x == s->bx && s->y == s->by) : (s->x == s->ax && s->y == s->ay));
            if (!pass && c[0] < 0.0f && (!two || c[1] < 0.0f) && r->hit != NO_EVENT) {
                r->open[side] = r->hit;
                r->closed |= side ? MM_ROUTE_GOAL_CLOSED : MM_ROUTE_START_CLOSED;
            }
            if (c[0] < 0.0f || c[1] < 0.0f)
                r->shut_seen = 1;             /* (as a closed road that take_edge leaves aside) */
        }
        if (!r->closed)
            break;
    }
}

static void goal_edges(rctx_t *r)
{
    const mm_road_pt *g = &r->s1;
    if (r->ux == g->ax && r->uy == g->ay && r->g_c[0] >= 0.0f)
        relax_k(r, GOAL, r->gu + r->g_c[0], r->u, g->x, g->y);
    /* against the drawing direction only on two-way roads, or if the goal is B itself */
    if ((!g->oneway || (g->x == g->bx && g->y == g->by)) && r->ux == g->bx && r->uy == g->by && r->g_c[1] >= 0.0f)
        relax_k(r, GOAL, r->gu + r->g_c[1], r->u, g->x, g->y);
}

static int same_segment(const mm_road_pt *a, const mm_road_pt *b)
{
    return a->map == b->map && a->tx == b->tx && a->ty == b->ty && a->piece == b->piece &&
           a->ax == b->ax && a->ay == b->ay && a->bx == b->bx && a->by == b->by;
}

static int search(rctx_t *r)
{
    memset(r->hash, 0xFF, (r->hmask + 1) * sizeof(uint16_t));
    r->n = 2;
    r->nheap = 0;
    r->full = 0;
    r->node[START].x = r->s0.x;
    r->node[START].y = r->s0.y;
    r->node[GOAL].x = r->s1.x;
    r->node[GOAL].y = r->s1.y;
    r->node[GOAL].hpos = EMPTY;
    r->node[START].hpos = CLOSED;

    /* start: along its piece to the connection points before and after it */
    r->u = START;
    r->ux = r->s0.x;
    r->uy = r->s0.y;
    r->gu = 0.0f;
    float k0 = r->kcls[r->s0.cls];
    float tf = r->turn_fw, tb = r->turn_bw;   /* both 0 unless a direction of travel is known */
    /* the roads of start and goal themselves, which may be slow or closed */
    float c0, sp[2];
    own_roads(r);
    if (r->s_c[0] >= 0.0f)
        relax(r, r->s0.bx, r->s0.by, r->s_c[0] + tf);
    if ((!r->s0.oneway || (r->s0.x == r->s0.ax && r->s0.y == r->s0.ay)) && r->s_c[1] >= 0.0f)
        relax(r, r->s0.ax, r->s0.ay, r->s_c[1] + tb);
    if (same_segment(&r->s0, &r->s1)) {
        float d = r->s1.la - r->s0.la;        /* the goal lies towards B (>= 0) or towards A */
        int to_a = d < 0.0f;
        if ((!to_a || !r->s0.oneway) && (c0 = part_cost(r, fabsf(d) * k0, r->s_m[to_a], sp)) >= 0.0f)
            relax_k(r, GOAL, c0 + (to_a ? tb : tf), START, r->s1.x, r->s1.y);
    }
    while (r->nheap) {
        uint16_t u = heap_pop(r);
        if (u == GOAL)
            return MM_OK;
        rnode *n = &r->node[u];
        if (r->yield && (r->expanded & 63u) == 0)
            r->yield(r->yield_user);
        r->u = u;
        r->ux = n->x;
        r->uy = n->y;
        r->gu = n->f - heur(r, n->x, n->y);
        r->expanded++;
        int ne = gather(r, r->ux, r->uy, r->e1);
        if (ne < 0)
            return ne;
        /* With a direction of travel, the first point reached from the start does not lead
         * back over the start's own segment: that would be a turn-around without its
         * cost. (Turning around on the spot is offered at the start, at that cost.) */
        int back = 0;
        int32_t ox = 0, oy = 0;
        float seg = 0.0f, segk = k0;
        if ((tf != 0.0f || tb != 0.0f) && n->parent == START) {
            const mm_road_pt *s = &r->s0;
            int at_b = n->x == s->bx && n->y == s->by;
            if (at_b || (n->x == s->ax && n->y == s->ay)) {
                back = 1;
                ox = at_b ? s->ax : s->bx;
                oy = at_b ? s->ay : s->by;
                segk = k0 * r->s_m[at_b];        /* (as slow as the road back is) */
                seg = (s->la + s->lb) * segk;
            }
        }
        if (!(back && same_segment(&r->s0, &r->s1)))
            goal_edges(r);
        for (int i = 0; i < ne && !r->full; i++) {
            int32_t x = r->e1[i].x, y = r->e1[i].y;
            float c = r->e1[i].cost;
            if (c < 0.0f)
                continue;                     /* a closed road */
            /* the segment is known by its other end and its length (the road graph rounds
             * lengths to half units) */
            if (back && x == ox && y == oy && fabsf(c - seg) <= 0.01f * seg + 2.0f * segk)
                continue;
            if (follow(r, r->ux, r->uy, &x, &y, &c, 0, 0, 0))
                relax(r, x, y, c);
        }
        if (r->err)
            return r->err;
        if (r->full)
            return MM_E_LIMIT;
    }
    return MM_E_NOROUTE;
}

/* ---------------------------------------------------------------- geometry of the result */
/* where the route's points go: an array of 'cap' points, or nowhere (pt == NULL), which
 * only counts them */
typedef struct {
    mm_route_pt *pt;
    uint32_t n, cap;
} ptbuf;

typedef struct {
    rctx_t *r;
    ptbuf *out;
    /* edge search: pieces where u and v are consecutive connection points */
    int32_t ux, uy, vx, vy;
    float best;
    mm_map *bm;
    int32_t btx, bty;
    uint32_t bpiece, bk0, bk1;   /* elements bk0..bk1 (inclusive) form the edge */
    int bback;                   /* 1 = against drawing direction */
    int bcls;                    /* classes its tile was read with */
    /* walk */
    mm_map *m;
    int32_t tx, ty;
    int tcls;                    /* classes the tile is read with */
    uint32_t piece, k, kconn;    /* element after the last connection point */
    int32_t lx, ly;
    float acc;
    uint8_t cls, oneway;
    uint8_t zone;                /* roads without through traffic may be taken at u (zone_has) */
    uint8_t dear, bdear;         /* this piece, the best piece: taken at the dear cost */
    float bmult;                 /* edge_mult of the best piece's road from u to v */
    uint8_t bopen;               /* that road is closed and driven at the price */
    int found;
    /* the directions in which the other roads leave u, for the side of a fork */
    uint8_t fork;                /* 1 = wanted */
    uint8_t n_other;
    float sdx, sdy;              /* direction of the piece after its last connection point */
    float ox[FORK_ROADS], oy[FORK_ROADS];
} geoctx;

/* direction of an element at its start (end = 0) or at its end (end = 1), any length */
static void elem_dir(const mm_element *e, int end, float *dx, float *dy)
{
    float cx = (float)(e->x1 - e->x0), cy = (float)(e->y1 - e->y0);
    *dx = cx;
    *dy = cy;
    float c2 = cx * cx + cy * cy;
    if (e->s == 0.0f || c2 == 0.0f)
        return;
    /* an arc: its direction at an end makes twice the angle with the chord that the line
     * from that end to the middle of the arc makes, and that line has the slope t */
    float t = 2.0f * (end ? -e->s : e->s) / sqrtf(c2), a = 1.0f - t * t;
    t += t;
    *dx = a * cx - t * cy;
    *dy = a * cy + t * cx;
}

/* a road leaves u towards the connection point (fx, fy) in direction (dx, dy): kept if it
 * is another road than the route's own and the one back, and one that the search sees */
static void fork_road(geoctx *g, int32_t fx, int32_t fy, float dx, float dy)
{
    const rctx_t *r = g->r;
    if ((fx == g->vx && fy == g->vy) || (fx == r->jpx && fy == r->jpy))
        return;
    if (g->n_other < FORK_ROADS && class_ok(r, g->cls, fx, fy)) {
        g->ox[g->n_other] = dx;
        g->oy[g->n_other] = dy;
        g->n_other++;
    }
}

static int ed_piece(void *user, const mm_piece *p)
{
    geoctx *g = (geoctx *)user;
    g->piece = p->index;
    g->k = 0;
    g->kconn = 0;
    g->lx = p->sx;
    g->ly = p->sy;
    g->acc = 0.0f;
    g->cls = p->cls;
    g->oneway = p->oneway;
    g->dear = 0;
    if ((p->attr & MM_ATTR_NO_THROUGH) && !g->zone) {
        if (!g->r->use_restricted)
            return 1;                         /* as in take_edge: the search did not take it */
        g->dear = 1;                          /* or took it at that cost */
    }
    return !usable(g->r, p->cls);             /* not a road of the search */
}

static void ed_element(void *user, const mm_piece *p, const mm_element *e)
{
    geoctx *g = (geoctx *)user;
    (void)p;
    if (g->fork && g->k == g->kconn)
        elem_dir(e, 0, &g->sdx, &g->sdy);
    g->acc += elem_len(e);
    if (e->node) {
        if (g->fork) {
            if (g->lx == g->ux && g->ly == g->uy)
                fork_road(g, e->x1, e->y1, g->sdx, g->sdy);
            if (!g->oneway && e->x1 == g->ux && e->y1 == g->uy) {
                float dx, dy;
                elem_dir(e, 1, &dx, &dy);
                fork_road(g, g->lx, g->ly, -dx, -dy);
            }
        }
        float c = g->acc * g->r->kcls[g->cls];
        if (g->dear)
            c *= g->r->dear;
        int fw = g->lx == g->ux && g->ly == g->uy && e->x1 == g->vx && e->y1 == g->vy;
        int bw = !g->oneway && g->lx == g->vx && g->ly == g->vy && e->x1 == g->ux && e->y1 == g->uy;
        float m = 1.0f;
        int open = 0;
        if ((fw || bw) && g->r->n_edge) {     /* as in take_edge: slow, closed and not taken, or at the price */
            m = edge_mult(g->r, g->ux, g->uy, g->vx, g->vy, g->acc);
            if (m == SHUT) {
                fw = bw = 0;
            } else if (m < 0.0f) {
                open = 1;
                m = 1.0f;
                c *= g->r->shut_cost;
            } else {
                c *= m;
            }
        }
        if ((fw || bw) && (!g->found || c < g->best)) {
            g->found = 1;
            g->best = c;
            g->bm = g->m;
            g->btx = g->tx;
            g->bty = g->ty;
            g->bpiece = g->piece;
            g->bk0 = g->kconn;
            g->bk1 = g->k;
            g->bback = !fw;
            g->bcls = g->tcls;
            g->bdear = g->dear;
            g->bmult = m;
            g->bopen = (uint8_t)open;
        }
        g->lx = e->x1;
        g->ly = e->y1;
        g->acc = 0.0f;
        g->kconn = g->k + 1;
    }
    g->k++;
}

static int ed_tile(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, const mm_rect *q,
                   const mm_rect *ext, void *arg)
{
    geoctx *g = (geoctx *)arg;
    g->m = m;
    g->tx = tx;
    g->ty = ty;
    /* the classes the search read this tile with (ex_tile): it used no road of another
     * class here, and far from start and goal those few classes are a fraction of the tile */
    g->tcls = tile_cls(r, ext);
    mm_tile_cb cb = {ed_piece, ed_element, NULL, g};
    int e = mm_tile_visit(m, r->cache, tx, ty, g->tcls, q, &cb);
    return e == MM_E_NOTILE ? MM_OK : e;
}

static int put(ptbuf *o, int32_t x, int32_t y, float s)
{
    if (!o->pt) {
        o->n++;                               /* counting: every call, so never too few */
        return MM_OK;
    }
    if (o->n && o->pt[o->n - 1].x == x && o->pt[o->n - 1].y == y)
        return MM_OK;                         /* zero-length step */
    if (o->n >= o->cap) {
        o->pt = NULL;                         /* no room: only count from here on */
        o->n++;
        return MM_OK;
    }
    o->pt[o->n].x = x;
    o->pt[o->n].y = y;
    o->pt[o->n].s = s;
    o->n++;
    return MM_OK;
}

/* sub-arc of element e between fractions t0 < t1 of its length: end points (relative to the
 * element start) and sagitta */
static void sub_arc(const mm_element *e, float t0, float t1, float *px, float *py, float *ps,
                    float *qx, float *qy, float *qs)
{
    float dx = (float)(e->x1 - e->x0), dy = (float)(e->y1 - e->y0);
    float c = sqrtf(dx * dx + dy * dy);
    /* all coordinates relative to P: absolute values do not fit a float's 24 bits */
    if (e->s == 0.0f || c == 0.0f) {
        *px = t0 * dx;
        *py = t0 * dy;
        *qx = t1 * dx;
        *qy = t1 * dy;
        *ps = *qs = 0.0f;
        return;
    }
    /* circle: half angle a = 2 atan(u); centre on the normal, angles measured from P */
    float u = 2.0f * e->s / c, a = 2.0f * atanf(u);         /* signed */
    float rad = c / (2.0f * sinf(a));                       /* signed radius */
    float ex = dx / c, ey = dy / c, nx = -ey, ny = ex;
    float mx = 0.5f * dx, my = 0.5f * dy;
    float cx = mx + nx * (e->s - rad), cy = my + ny * (e->s - rad);   /* centre */
    float vx = -cx, vy = -cy;                               /* centre -> P */
    float th = -2.0f * a;                                   /* sweep, sign gives direction */
    float c0 = cosf(th * t0), s0 = sinf(th * t0), c1 = cosf(th * t1), s1 = sinf(th * t1);
    *px = cx + vx * c0 - vy * s0;
    *py = cy + vx * s0 + vy * c0;
    *qx = cx + vx * c1 - vy * s1;
    *qy = cy + vx * s1 + vy * c1;
    float hs = fabsf(rad) * (1.0f - cosf(0.5f * th * (t1 - t0)));
    *ps = 0.0f;
    *qs = e->s > 0.0f ? hs : -hs;
}

/* emit elements of one piece in drawing direction: element range k0..k1, the first starting
 * at fraction t0 of element k0, the last ending at fraction t1 of element k1 */
typedef struct {
    geoctx *g;
    uint32_t piece, k0, k1, k;
    float t0, t1;
    int in;
    int err;
    int32_t name;                /* of the piece, once it is met */
    uint8_t cls, attr;
} emitctx;

static int em_piece(void *user, const mm_piece *p)
{
    emitctx *c = (emitctx *)user;
    c->in = p->index == c->piece;
    c->k = 0;
    if (c->in) {
        c->name = p->name;
        c->cls = p->cls;
        c->attr = p->attr;
        if (c->k0 == 0 && c->t0 == 0.0f && !c->err)
            c->err = put(c->g->out, p->sx, p->sy, 0.0f);
    }
    return !c->in;
}

static void em_element(void *user, const mm_piece *p, const mm_element *e)
{
    emitctx *c = (emitctx *)user;
    (void)p;
    uint32_t k = c->k++;
    if (k < c->k0 || k > c->k1 || c->err)
        return;
    float t0 = k == c->k0 ? c->t0 : 0.0f, t1 = k == c->k1 ? c->t1 : 1.0f;
    ptbuf *o = c->g->out;
    if (t0 == 0.0f && t1 == 1.0f) {
        if (k == c->k0)
            c->err = put(o, e->x0, e->y0, 0.0f);
        if (!c->err)
            c->err = put(o, e->x1, e->y1, e->s);
        return;
    }
    float px, py, ps, qx, qy, qs;
    sub_arc(e, t0, t1, &px, &py, &ps, &qx, &qy, &qs);
    if (k == c->k0)
        c->err = put(o, t0 == 0.0f ? e->x0 : e->x0 + (int32_t)lroundf(px),
                     t0 == 0.0f ? e->y0 : e->y0 + (int32_t)lroundf(py), 0.0f);
    if (!c->err)
        c->err = put(o, t1 == 1.0f ? e->x1 : e->x0 + (int32_t)lroundf(qx),
                     t1 == 1.0f ? e->y1 : e->y0 + (int32_t)lroundf(qy), qs);
}

/* reverse the points [from, n) in place: the arcs change direction */
static void reverse_pts(ptbuf *o, uint32_t from)
{
    uint32_t n = o->n - from;
    if (n < 2)
        return;
    mm_route_pt *p = o->pt + from;
    /* sagitta i belongs to the step (i-1 -> i); after reversal step (j-1 -> j) is the old
     * step (n-j -> n-j-1) reversed: its sagitta is -s[n-j] */
    float first = p[0].s;
    for (uint32_t i = 0; i < n / 2; i++) {
        mm_route_pt t = p[i];
        p[i] = p[n - 1 - i];
        p[n - 1 - i] = t;
    }
    /* now p[j] holds old point n-1-j with old sagitta s[n-1-j] (step n-2-j -> n-1-j);
     * the new step j-1 -> j is old step n-j -> n-1-j, whose sagitta is old s[n-j] = p[j-1].s */
    for (uint32_t j = n - 1; j >= 1; j--)
        p[j].s = -p[j - 1].s;
    p[0].s = first;
}

/* max_class: classes to read the tile with; the piece must be among them (piece indexes do
 * not depend on it) */
/* The stretch of the route that begins at point 'pt' lies on this road. A new entry of the
 * road list if the road is another one than before; the entries grow down from road_end
 * towards the points, and if they meet, the pass only counts from there on (as put() does). */
/* have two roads the same name? Within one map file that is the same label index */
static int same_name(mm_map *m0, int32_t n0, mm_map *m1, int32_t n1)
{
    if (m0 == m1 || n0 < 0 || n1 < 0)
        return n0 == n1;
    char a[MM_NAME_MAX], b[MM_NAME_MAX];
    return mm_name(m0, (uint32_t)n0, a, sizeof a) >= 0 && mm_name(m1, (uint32_t)n1, b, sizeof b) >= 0 &&
           !strcmp(a, b);
}

static void note_road(rctx_t *r, ptbuf *o, uint32_t pt, mm_map *m, int32_t name, uint8_t cls, uint8_t attr)
{
    if (r->n_road && r->road_map == m && r->road_name == name && r->road_cls == cls && r->road_attr == attr)
        return;
    r->road_map = m;
    r->road_name = name;
    r->road_cls = cls;
    r->road_attr = attr;
    mm_route_road *d = NULL;
    if (o->pt) {
        if (r->n_road && r->road_end[-(int32_t)r->n_road].pt == pt) {
            d = &r->road_end[-(int32_t)r->n_road];        /* the stretch before it has no length */
        } else if ((uint8_t *)(r->road_end - r->n_road - 1) >= (uint8_t *)(o->pt + o->n)) {
            d = r->road_end - ++r->n_road;
            o->cap = (uint32_t)((uint8_t *)d - (uint8_t *)o->pt) / (uint32_t)sizeof(mm_route_pt);
        } else {
            o->pt = NULL;                     /* no room: count */
        }
    }
    if (!d) {
        if (!o->pt)
            r->n_road++;
        return;
    }
    int mi = 0;
    while (mi < r->n_maps - 1 && r->maps[mi] != m)
        mi++;
    d->pt = pt;
    d->name = name;
    d->map = (uint8_t)(mi > 255 ? 255 : mi);
    d->cls = cls;
    d->attr = attr;
    d->flags = 0;
    if (r->n_road >= 2 && same_name(r->maps[d[1].map], d[1].name, m, name))    /* d[1]: the road before */
        d->flags = MM_ROUTE_SAME_NAME;
}

/* other roads leave at route point i: MM_ROUTE_JUNCTION_... (a fork stays a fork) */
static void note_junction(rctx_t *r, const ptbuf *o, uint32_t i, unsigned code)
{
    if (!o->pt || i >= r->junc_cap)
        return;
    unsigned sh = (i & 3u) * 2u, cur = (r->junc[i >> 2] >> sh) & 3u;
    if (code > cur)
        r->junc[i >> 2] = (uint8_t)((r->junc[i >> 2] & ~(3u << sh)) | (code << sh));
}

/* Route point i is a junction, g holds the other roads that leave it, and the route's next
 * point is stored: is one of those roads close to the direction the route takes? */
static void note_fork(rctx_t *r, const ptbuf *o, const geoctx *g, uint32_t i)
{
    unsigned code = MM_ROUTE_JUNCTION_PLAIN;
    if (o->pt && i + 1 < o->n) {
        const mm_route_pt *a = &o->pt[i], *b = &o->pt[i + 1];
        mm_element own = {(uint8_t)(b->s != 0.0f), a->x, a->y, b->x, b->y, b->s, 0};
        float dx, dy, bc = r->fork_tan, bd = 1.0f;       /* the nearest so far, as cross / dot */
        elem_dir(&own, 0, &dx, &dy);
        for (int k = 0; k < g->n_other; k++) {
            /* the angle between the two directions as its tangent, |cross| / dot */
            float dot = dx * g->ox[k] + dy * g->oy[k], cross = dx * g->oy[k] - dy * g->ox[k];
            float ac = cross < 0.0f ? -cross : cross;
            if (dot > 0.0f && ac * bd <= bc * dot) {
                bc = ac;
                bd = dot;                     /* (y points south: a positive cross product is to the right) */
                code = cross > 0.0f ? MM_ROUTE_JUNCTION_RIGHT : MM_ROUTE_JUNCTION_LEFT;
            }
        }
    }
    note_junction(r, o, i, code);
}

/* Of the n roads that leave the route's last point, does one more than the route's own
 * lead somewhere else than back to the connection point the route came from? This is how
 * follow() tells a junction from a point where the road just continues. */
static int other_road(const rctx_t *r, const edge_t *e, int n)
{
    int on = 0;
    for (int i = 0; i < n; i++)
        on += e[i].x != r->jpx || e[i].y != r->jpy;
    return on >= 2;
}

/* The route has reached the connection point (x, y). If it came there on a roundabout, the
 * junction is noted with every road that leaves it, not only with those the search looks
 * at so far from start and goal: the exits of a roundabout are counted, and a minor road is
 * an exit like any other. */
static int ring_junction(rctx_t *r, ptbuf *o, int32_t x, int32_t y)
{
    if (!(r->road_attr & MM_ATTR_ROUNDABOUT) || !o->pt)
        return MM_OK;
    r->allroads = 1;
    int n = gather(r, x, y, r->e1);
    r->allroads = 0;
    if (n < 0 && n != MM_E_LIMIT)
        return n;
    if (o->n && (n == MM_E_LIMIT || other_road(r, r->e1, n)))
        note_junction(r, o, o->n - 1, MM_ROUTE_JUNCTION_PLAIN);
    return MM_OK;
}

static int emit_span(rctx_t *r, ptbuf *o, mm_map *m, int32_t tx, int32_t ty, int max_class,
                     uint32_t piece, uint32_t k0, float t0, uint32_t k1, float t1, int back)
{
    geoctx g;
    memset(&g, 0, sizeof g);
    g.r = r;
    /* the span joins the route at its last point: emit it on its own into the free part of
     * the buffer (no de-duplication against the route), turn it round if needed, then append */
    uint32_t join = o->n;
    ptbuf tmp = {o->pt ? o->pt + join : NULL, 0, o->pt ? o->cap - join : 0};
    g.out = &tmp;
    emitctx c = {&g, piece, k0, k1, 0, t0, t1, 0, 0, -1, 0, 0};
    mm_tile_cb cb = {em_piece, em_element, NULL, &c};
    int e = mm_tile_visit(m, r->cache, tx, ty, max_class, NULL, &cb);
    if (e)
        return e;
    if (c.err)
        return c.err;
    if (!tmp.pt) {                            /* counting, or the room ended in this span */
        o->pt = NULL;
        o->n = join + tmp.n;
        note_road(r, o, 0, m, c.name, c.cls, c.attr);
        return MM_OK;
    }
    if (back)
        reverse_pts(&tmp, 0);
    /* append: skip the first point if it equals the route's last point */
    uint32_t skip = (join && tmp.n && o->pt[join - 1].x == tmp.pt[0].x && o->pt[join - 1].y == tmp.pt[0].y) ? 1 : 0;
    if (skip)
        memmove(o->pt + join, o->pt + join + 1, (tmp.n - 1) * sizeof(mm_route_pt));
    o->n = join + tmp.n - skip;
    if (!join && o->n)
        o->pt[0].s = 0.0f;
    if (tmp.n >= 2)                           /* (a start or goal at the very end of its road: no stretch) */
        note_road(r, o, join - skip, m, c.name, c.cls, c.attr);
    return MM_OK;
}

typedef struct { uint32_t piece, sk, k, ka, kb; int in, done; } kwalk;

static int kw_piece(void *user, const mm_piece *p)
{
    kwalk *w = (kwalk *)user;
    w->in = p->index == w->piece;
    w->k = 0;
    if (w->in)
        w->ka = 0;
    return !w->in;
}

static void kw_element(void *user, const mm_piece *p, const mm_element *e)
{
    kwalk *w = (kwalk *)user;
    (void)p;
    uint32_t k = w->k++;
    if (w->done)
        return;
    if (e->node) {
        if (k < w->sk)
            w->ka = k + 1;               /* the span to the point starts at element k+1 */
        else {
            w->kb = k;
            w->done = 1;
        }
    }
}

/* element range of the snapped piece: A ends before element ka, B is the end of element kb */
static int snap_range(rctx_t *r, const mm_road_pt *s, uint32_t *ka, uint32_t *kb)
{
    kwalk w = {s->piece, s->element, 0, 0, 0, 0, 0};
    mm_tile_cb cb = {kw_piece, kw_element, NULL, &w};
    int e = mm_tile_visit(s->map, r->cache, s->tx, s->ty, 255, NULL, &cb);
    if (e)
        return e;
    if (!w.done)
        return MM_E_FORMAT;
    *ka = w.ka;
    *kb = w.kb;
    return MM_OK;
}

/* geometry of one road between two neighbouring connection points */
/* the roads at connection point a: the piece that leads to the next one, b, and with
 * 'fork' the directions of the other roads that leave a */
static int roads_at(rctx_t *r, geoctx *g, int32_t ax, int32_t ay, int32_t bx, int32_t by, int fork)
{
    memset(g, 0, sizeof *g);
    g->r = r;
    g->ux = ax;
    g->uy = ay;
    g->vx = bx;
    g->vy = by;
    g->zone = (uint8_t)zone_has(r, ax, ay);
    g->fork = (uint8_t)fork;
    mm_rect q = {ax, ay, ax, ay};
    return for_tiles(r, &q, ed_tile, g);
}

/* junc: a, the route's last point so far, is a junction. cost: what the search counted for
 * this road; if it was taken dear, the part above its driving time is summed up, and if it
 * is slow, the part of its driving time that this adds. */
static int emit_edge(rctx_t *r, ptbuf *o, int32_t ax, int32_t ay, int32_t bx, int32_t by, int junc, float cost)
{
    geoctx g;
    junc = junc && o->n;
    int e = roads_at(r, &g, ax, ay, bx, by, junc);
    if (e)
        return e;
    if (!g.found)
        return MM_E_FORMAT;
    if (g.bdear) {
        r->dear_s += cost - cost / r->dear;
        cost /= r->dear;
    }
    if (g.bopen) {
        r->dear_s += cost - cost / r->shut_cost;
        cost /= r->shut_cost;
        r->shut_passed = 1;
    }
    if (g.bmult > 1.0f)
        r->slow_s += cost - cost / g.bmult;
    uint32_t at = o->n - 1;
    e = emit_span(r, o, g.bm, g.btx, g.bty, g.bcls, g.bpiece, g.bk0, 0.0f, g.bk1, 1.0f, g.bback);
    if (!e && junc)
        note_fork(r, o, &g, at);
    return e;
}

/* geometry from node a to node b of the path: b may lie several pass-through points down
 * one of a's roads; find which one (the cheapest that arrives at b), then walk it again */
static int emit_link(rctx_t *r, ptbuf *o, int32_t ax, int32_t ay, int32_t bx, int32_t by)
{
    edge_t first[MAX_EDGES];
    int n = gather(r, ax, ay, first);
    if (n < 0)
        return n;
    int junc = other_road(r, first, n);
    int best = -1;
    float best_c = 0.0f;
    r->ux = ax;                               /* (follow stops at the expanded node) */
    r->uy = ay;
    for (int i = 0; i < n; i++) {
        int32_t x = first[i].x, y = first[i].y;
        float c = first[i].cost;
        if (c < 0.0f)
            continue;                         /* a closed road: a road at this junction, not a way */
        if (follow(r, ax, ay, &x, &y, &c, 1, bx, by) && x == bx && y == by && (best < 0 || c < best_c)) {
            best = i;
            best_c = c;
        }
    }
    if (r->err)
        return r->err;
    if (best < 0)
        return MM_E_FORMAT;
    int32_t px = ax, py = ay, x = first[best].x, y = first[best].y;
    float cost = first[best].cost;
    for (int step = 0; step <= MAX_PASS; step++) {
        int e = emit_edge(r, o, px, py, x, y, junc && step == 0, cost);
        if (e)
            return e;
        r->jpx = px;
        r->jpy = py;
        e = ring_junction(r, o, x, y);
        if (e)
            return e;
        if (x == bx && y == by)
            return MM_OK;
        /* a point where the road just continues: no other road leaves it */
        int m = gather(r, x, y, r->e2), only = -1;
        if (m < 0)
            return m;
        for (int i = 0; i < m; i++)
            if (r->e2[i].x != px || r->e2[i].y != py)
                only = i;
        if (only < 0 || r->e2[only].cost < 0.0f)
            return MM_E_FORMAT;
        px = x;
        py = y;
        x = r->e2[only].x;
        y = r->e2[only].y;
        cost = r->e2[only].cost;
    }
    return MM_E_FORMAT;
}

/* The path, goal -> start through the parents, as a list of node numbers. It is written
 * into the heap, which the search no longer needs, and then moved directly behind the nodes
 * in use: everything above it in the work memory (unused nodes, the rest of the heap, the
 * hash table) is free from here on. */
static int path_list(rctx_t *r)
{
    uint32_t len = 0;
    uint16_t k = GOAL;
    while (k != START) {
        if (len + 1 >= r->cap)
            return MM_E_FORMAT;
        r->heap[len++] = k;
        k = r->node[k].parent;
    }
    r->heap[len++] = START;
    r->path = (uint16_t *)(void *)(r->node + r->n);
    memmove(r->path, r->heap, len * sizeof(uint16_t));
    r->path_len = len;
    r->heap = r->hash = NULL;                 /* their memory is free now */
    return MM_OK;
}

/* The route's points from the path list, into o. If o has no room for them (or none at all,
 * o->pt == NULL) they are counted instead: o->pt is NULL afterwards and o->n is an upper
 * bound of their number (no point is dropped as a repetition while counting). */
static int build_geometry(rctx_t *r, ptbuf *o)
{
    uint32_t len = r->path_len;
    o->n = 0;
    r->dear_s = 0.0f;                         /* (this runs twice if the first pass only counts) */
    uint32_t ka0, kb0, ka1, kb1;
    int e = snap_range(r, &r->s0, &ka0, &kb0);
    if (!e)
        e = snap_range(r, &r->s1, &ka1, &kb1);
    if (e)
        return e;
    const mm_road_pt *s0 = &r->s0, *s1 = &r->s1;
    r->shut_passed = 0;
    if (len == 2) {                                  /* start -> goal on one segment */
        int back = s1->la < s0->la;
        float sp[2];
        part_cost(r, fabsf(s1->la - s0->la) * r->kcls[s0->cls], r->s_m[back], sp);
        r->slow_s = sp[0];
        r->dear_s = sp[1];
        r->shut_passed = sp[1] > 0.0f;
        uint32_t a = back ? s1->element : s0->element, b = back ? s0->element : s1->element;
        float ta = back ? s1->t : s0->t, tb = back ? s0->t : s1->t;
        if (a == b && ta > tb) { float t = ta; ta = tb; tb = t; }
        e = emit_span(r, o, s0->map, s0->tx, s0->ty, 255, s0->piece, a, ta, b, tb, back);
        if (!e && o->n == 0)
            e = put(o, s0->x, s0->y, 0.0f);
        return e;
    }
    /* first real node: B (forward) or A (backward) of the start piece */
    uint16_t v1 = r->path[len - 2];
    int fw0 = r->node[v1].x == s0->bx && r->node[v1].y == s0->by;
    /* what the start's and the goal's own road add if they are slow (the roads between are
     * summed in emit_edge) */
    r->slow_s = r->s_sp[!fw0][0];
    r->dear_s = r->s_sp[!fw0][1];
    if (fw0)
        e = emit_span(r, o, s0->map, s0->tx, s0->ty, 255, s0->piece, s0->element, s0->t, kb0, 1.0f, 0);
    else
        e = emit_span(r, o, s0->map, s0->tx, s0->ty, 255, s0->piece, ka0, 0.0f, s0->element, s0->t, 1);
    if (e)
        return e;
    r->jpx = fw0 ? s0->ax : s0->bx;           /* the route came from the other end of that stretch */
    r->jpy = fw0 ? s0->ay : s0->by;
    e = ring_junction(r, o, r->node[v1].x, r->node[v1].y);
    if (e)
        return e;
    for (uint32_t i = len - 2; i >= 2; i--) {
        uint16_t a = r->path[i], b = r->path[i - 1];
        e = emit_link(r, o, r->node[a].x, r->node[a].y, r->node[b].x, r->node[b].y);
        if (e)
            return e;
    }
    /* last real node -> goal: from A (forward) or B (backward) */
    uint16_t vl = r->path[1];
    int nl = gather(r, r->node[vl].x, r->node[vl].y, r->e2);
    if (nl < 0 && nl != MM_E_LIMIT)
        return nl;
    int fw1 = r->node[vl].x == s1->ax && r->node[vl].y == s1->ay;
    r->slow_s += r->g_sp[!fw1][0];
    r->dear_s += r->g_sp[!fw1][1];
    if (r->s_sp[!fw0][1] + r->g_sp[!fw1][1] > 0.0f)
        r->shut_passed = 1;
    int junc = o->n && (nl == MM_E_LIMIT || other_road(r, r->e2, nl));
    uint32_t at = o->n - 1;
    geoctx g;
    if (junc) {                               /* the route's own road leads on past the goal */
        e = roads_at(r, &g, r->node[vl].x, r->node[vl].y, fw1 ? s1->bx : s1->ax, fw1 ? s1->by : s1->ay, 1);
        if (e)
            return e;
    }
    if (fw1)
        e = emit_span(r, o, s1->map, s1->tx, s1->ty, 255, s1->piece, ka1, 0.0f, s1->element, s1->t, 0);
    else
        e = emit_span(r, o, s1->map, s1->tx, s1->ty, 255, s1->piece, s1->element, s1->t, kb1, 1.0f, 1);
    if (!e && junc)
        note_fork(r, o, &g, at);
    return e;
}

/* split the work memory into nodes / heap / hash: the smallest hash table (power of two,
 * at most 70 % full) that leaves the most nodes */
static int set_work(rctx_t *r, void *work, uint32_t work_size)
{
    uintptr_t base = ((uintptr_t)work + 3u) & ~(uintptr_t)3u;
    if (work_size < 64)
        return MM_E_LIMIT;
    uint32_t size = work_size - (uint32_t)(base - (uintptr_t)work);
    uint32_t hs = 16, cap = 0;
    for (; hs <= (1u << 17); hs <<= 1) {
        if (2 * hs >= size)
            break;
        cap = (size - 2 * hs) / (uint32_t)(sizeof(rnode) + 2);
        if (cap > 65534)
            cap = 65534;
        if (cap <= hs * 7 / 10)
            break;
    }
    if (2 * hs >= size || cap < 16 || cap > hs * 7 / 10)
        return MM_E_LIMIT;
    r->node = (rnode *)base;
    r->heap = (uint16_t *)(base + cap * sizeof(rnode));
    r->hash = r->heap + cap;
    r->hmask = hs - 1;
    r->cap = cap;
    r->work_bytes = work_size;
    return MM_OK;
}

/* ---------------------------------------------------------------- the route in the cache */
/* Store the route the search found. Its points stay lent at the top end of the cache buffer
 * when everything else goes back to the cache:
 *
 *   work memory after the search   | nodes in use | path |......... free ..........|
 *   while the points are written   | nodes in use | path | points ->               |
 *   at the end                       back to the cache            |  the n points  |
 *                                                                  (moved up to the end)
 *
 * The points are written into the free part of the work memory, which is the usual case and
 * needs one pass over the route. They never run into the nodes and the path, which that pass
 * still reads: where the free part ends, the pass goes on counting only. Then the loan grows
 * at its lower end by what is missing, the nodes and the path move down, and a second pass
 * writes the points. If the whole cache buffer is too small for both, there is no route:
 * MM_E_LIMIT, with the missing bytes reported. */
/* bytes of the junction bits of n route points (a multiple of 4: what lies below stays aligned) */
static uint32_t junc_bytes(uint32_t n)
{
    return ((n + 3u) / 4u + 3u) & ~3u;
}

/* bytes for a route of n points with n_road roads */
static uint32_t route_bytes(uint32_t n, uint32_t n_road)
{
    return n * (uint32_t)sizeof(mm_route_pt) + n_road * (uint32_t)sizeof(mm_route_road) + junc_bytes(n);
}

/* Where build_geometry writes into [lo, hi): the points upward from lo, the junction bits
 * at the end (for as many points as fit, at most max_pts), the roads downward from the bits. */
static void route_room(rctx_t *r, ptbuf *o, uint8_t *lo, uint8_t *hi, uint32_t max_pts)
{
    uint32_t cap = (uint32_t)(hi - lo) / (uint32_t)sizeof(mm_route_pt);
    if (cap > max_pts)
        cap = max_pts;
    uint32_t jb = junc_bytes(cap);
    if (jb > (uint32_t)(hi - lo))
        jb = cap = 0;
    r->junc = hi - jb;
    r->junc_cap = cap;
    memset(r->junc, 0, jb);
    r->road_end = (mm_route_road *)(void *)r->junc;
    r->n_road = 0;
    o->pt = (mm_route_pt *)(void *)lo;
    o->n = 0;
    o->cap = (uint32_t)(r->junc - lo) / (uint32_t)sizeof(mm_route_pt);
    if (o->cap > cap)
        o->cap = cap;
}

static int store_route(rctx_t *r, mm_route *out)
{
    mm_cache *c = r->cache;
    int e = path_list(r);
    if (e)
        return e;
    uint32_t keep = (uint32_t)(r->n * sizeof(rnode) + r->path_len * sizeof(uint16_t) + 3u) & ~3u;
    uint8_t *top = c->buf + c->size + c->lent;            /* end of the buffer */
    uint8_t *free0 = (uint8_t *)r->node + keep;
    if (free0 > top)
        return MM_E_FORMAT;
    ptbuf o;
    route_room(r, &o, free0, top, UINT32_MAX);
    e = build_geometry(r, &o);
    if (e)
        return e;
    if (!o.pt) {
        /* no room: o.n points and r->n_road roads at most. Make the loan large enough */
        uint32_t bytes = route_bytes(o.n, r->n_road);
        uint32_t total = c->size + c->lent;
        if (keep + bytes > total) {
            out->missing_bytes = keep + bytes - total;
            return MM_E_LIMIT;
        }
        uint8_t *from = (uint8_t *)r->node;
        uint8_t *base = (uint8_t *)mm_cache_relend(c, keep + bytes);
        if (!base)
            return MM_E_LIMIT;
        memmove(base, from, keep);
        r->node = (rnode *)(void *)base;
        r->path = (uint16_t *)(void *)(r->node + r->n);
#ifdef MM_ROUTE_DEBUG
        fprintf(stderr, "store: %u points and %u roads counted, %u bytes of nodes and path moved down, loan %u of %u bytes\n",
                o.n, r->n_road, keep, c->lent, total);
#endif
        route_room(r, &o, top - bytes, top, o.n);
        e = build_geometry(r, &o);
        if (e)
            return e;
        if (!o.pt)
            return MM_E_FORMAT;
    }
    if (!o.n)
        return MM_E_FORMAT;
    /* Close up at the end of the buffer, in their final order: points, roads, junction bits.
     * Each part moves up, the top one first, so nothing is overwritten before it has moved.
     * Exactly their bytes stay lent. */
    uint32_t jbytes = junc_bytes(o.n), rbytes = r->n_road * (uint32_t)sizeof(mm_route_road);
    uint32_t pbytes = o.n * (uint32_t)sizeof(mm_route_pt);
    uint8_t *junc = top - jbytes;
    mm_route_road *road = (mm_route_road *)(void *)(junc - rbytes);
    memmove(junc, r->junc, jbytes);
    junc[0] &= (uint8_t)~3u;                  /* start and goal are no junctions of the route */
    junc[(o.n - 1) >> 2] &= (uint8_t)~(3u << (((o.n - 1) & 3u) * 2u));
    mm_route_road *lo = r->road_end - r->n_road;          /* stored last to first: turn them round */
    for (uint32_t i = 0, j = r->n_road - 1; r->n_road && i < j; i++, j--) {
        mm_route_road t = lo[i];
        lo[i] = lo[j];
        lo[j] = t;
    }
    memmove(road, lo, rbytes);
    out->pt = (mm_route_pt *)(void *)((uint8_t *)road - pbytes);
    memmove(out->pt, o.pt, pbytes);
    out->n = o.n;
    out->road = road;
    out->n_road = r->n_road;
    out->junction = junc;
    mm_cache_relend(c, pbytes + rbytes + jbytes);
    c->route = 1;
    return MM_OK;
}

void mm_route_release(mm_route *r, mm_cache *cache)
{
    /* only the route that the cache holds gives its memory back */
    if (cache && cache->route && r->pt && (const uint8_t *)r->pt == cache->buf + cache->size)
        mm_cache_return(cache);
    r->pt = NULL;
    r->n = 0;
    r->road = NULL;
    r->n_road = 0;
    r->junction = NULL;
}

/* ---------------------------------------------------------------- public */
int mm_route_find(mm_map *const *maps, int n_maps, double lon0, double lat0, double lon1, double lat1,
                  const mm_route_opts *opt, mm_cache *cache, mm_route *out)
{
    static const mm_route_opts defaults = {0};
    if (!opt)
        opt = &defaults;
    /* the cache holds one route: a new search gives the old one up first */
    if (cache && cache->route)
        mm_cache_return(cache);
    out->pt = NULL;
    out->n = 0;
    out->road = NULL;
    out->n_road = 0;
    out->junction = NULL;
    out->uturn = 0;
    out->widened = out->narrowed = out->restricted = out->closed = 0;
    out->length_m = out->time_s = out->delay_s = 0.0f;
    out->missing_bytes = 0;
    out->nodes = out->node_cap = out->work_bytes = out->expanded = out->tile_visits = out->attempts = 0;
    out->passed = 0;
    if (n_maps < 1)
        return MM_E_FORMAT;
    int B = maps[0]->h.coord_bits;
    for (int i = 0; i < n_maps; i++)
        if (maps[i]->h.coord_bits != B || !(maps[i]->h.flags & MM_FLAG_JUNCTIONS))
            return MM_E_FORMAT;
    out->coord_bits = (uint8_t)B;
    const mm_road_pt *st = opt->start;
    if (st) {
        /* the start is given on its road: it must be a road of these maps. Its position
         * stands in for lon0/lat0 wherever the latitude of the start matters. */
        int known = 0;
        for (int i = 0; i < n_maps; i++)
            known |= maps[i] == st->map;
        if (!known || st->cls >= MM_CLASS_COUNT)
            return MM_E_FORMAT;
        /* Its latitude, by halving on the forward projection. The inverse projection would
         * give it directly, but brings 3 KiB of maths library into every program that
         * searches routes; the forward one is in use anyway. */
        uint32_t wy_st = (uint32_t)st->y << (32 - B), wx_i, wy_i;
        double lo = -85.0, hi = 85.0;
        for (int i = 0; i < 40; i++) {
            lat0 = 0.5 * (lo + hi);
            mm_lonlat_to_world(0.0, lat0, &wx_i, &wy_i);
            if (wy_i > wy_st)
                lo = lat0;                    /* y grows to the south: the start lies further north */
            else
                hi = lat0;
        }
        lon0 = 0.0;                           /* (the longitude of a given start is not needed) */
    }
    if (!cache || !cache->buf)
        return MM_E_LIMIT;                    /* work memory and route live in the cache */

    static rctx_t ctx;                 /* ~3 KiB: static, not on the stack */
    rctx_t *r = &ctx;
    memset(r, 0, sizeof(*r));
    r->maps = maps;
    r->n_maps = n_maps;
    r->cache = cache;
    r->yield = opt->yield;
    r->yield_user = opt->yield_user;
    r->use_restricted = opt->use_restricted ? 1 : 0;
    r->dear = opt->through_cost > 0.0f ? (opt->through_cost < 1.0f ? 1.0f : opt->through_cost) : MM_ROUTE_THROUGH_COST;
    r->shut_cost = opt->closed_cost > 0.0f ? (opt->closed_cost < 1.0f ? 1.0f : opt->closed_cost) : MM_ROUTE_CLOSED_COST;
    /* closed and slow roads: the box around the events that change anything; without one
     * nothing is looked up */
    if (opt->event && opt->edge && opt->n_edge) {
        r->event = opt->event;
        r->edge = opt->edge;
        r->n_event = opt->n_event;
        for (unsigned i = 0; i < opt->n_event; i++) {
            const mm_route_event *ev = &opt->event[i];
            if (ev->speed_pct >= 100 || !ev->n || ev->first >= opt->n_edge)
                continue;
            if (!r->n_edge) {
                r->ebox = ev->box;
                r->n_edge = opt->n_edge;
                continue;
            }
            if (ev->box.x0 < r->ebox.x0) r->ebox.x0 = ev->box.x0;
            if (ev->box.y0 < r->ebox.y0) r->ebox.y0 = ev->box.y0;
            if (ev->box.x1 > r->ebox.x1) r->ebox.x1 = ev->box.x1;
            if (ev->box.y1 > r->ebox.y1) r->ebox.y1 = ev->box.y1;
        }
        /* the events with smaller roads around them, and a box around those */
        r->area_pct = opt->area_pct ? opt->area_pct : MM_ROUTE_AREA_PCT;
        for (unsigned i = 0; i < opt->n_event && r->n_edge && opt->event_area >= 0.0f; i++) {
            const mm_rect *b = &opt->event[i].box;
            if (!has_area(r, &opt->event[i]))
                continue;
            if (!r->area) {
                r->abox = *b;
                r->area = 1;
                continue;
            }
            if (b->x0 < r->abox.x0) r->abox.x0 = b->x0;
            if (b->y0 < r->abox.y0) r->abox.y0 = b->y0;
            if (b->x1 > r->abox.x1) r->abox.x1 = b->x1;
            if (b->y1 > r->abox.y1) r->abox.y1 = b->y1;
        }
    }
    /* work memory: borrowed from the cache, a third of the allowed amount first, more if
     * the search runs out of it (a short route then leaves more room for tiles) */
    uint32_t lend_max = opt->work_max ? opt->work_max : cache->size / 4 * 3;
    if (lend_max > cache->size)
        lend_max = cache->size;
    uint32_t lend = lend_max / 3;
    if (lend < 4096)
        lend = lend_max;
    void *work = mm_cache_lend(cache, lend);
    if (!work)
        return MM_E_LIMIT;
    if (set_work(r, work, lend)) {
        mm_cache_return(cache);
        return MM_E_LIMIT;
    }
    /* a search passes through hundreds of small tiles: let the cache drop them in bulk */
    uint8_t bulk0 = cache->bulk;
    cache->bulk = 1;

    /* costs */
    double latm = 0.5 * (lat0 + lat1);
    double unit_m = 40075016.686 * cos(latm * 3.14159265358979 / 180.0) / (double)(1u << B);
    double unit_min = 40075016.686 * cos((fabs(lat0) > fabs(lat1) ? fabs(lat0) : fabs(lat1)) * 3.14159265358979 / 180.0) /
                      (double)(1u << B);
    const uint8_t *sp = opt->speed_kmh ? opt->speed_kmh : default_speed;
    int vmax = 1;
    for (int i = 0; i < MM_CLASS_COUNT; i++) {
        r->kcls[i] = sp[i] ? (float)(unit_m * 3.6 / sp[i]) : 0.0f;
        if (sp[i] > vmax)
            vmax = sp[i];
    }
    /* weighted A*: an estimate this much above the lower bound narrows the search */
    float wgt = opt->weight > 0.0f ? (opt->weight < 1.0f ? 1.0f : opt->weight) : MM_ROUTE_WEIGHT;
    float fork = opt->fork_deg > 0.0f ? (opt->fork_deg > 89.0f ? 89.0f : opt->fork_deg) : MM_ROUTE_FORK_DEG;
    r->fork_tan = tanf(fork * (float)(3.14159265358979 / 180.0));
    r->kh = (float)(unit_min * 0.98 * 3.6 / vmax * wgt);
    uint32_t wx, wy;
    int sh = 32 - B;
    mm_lonlat_to_world(lon0, lat0, &wx, &wy);
    r->sx = (int32_t)(wx >> sh);
    r->sy = (int32_t)(wy >> sh);
    mm_lonlat_to_world(lon1, lat1, &wx, &wy);
    r->gx = (int32_t)(wx >> sh);
    r->gy = (int32_t)(wy >> sh);

    /* start and goal onto their roads: only classes that can be driven (speed not 0) */
    float snap_u = (float)((opt->snap_m > 0 ? opt->snap_m : 300.0f) / unit_m);
    mm_snap_opts so = {0, 0.0f, 0.0f, 0.0f};
    for (int i = 0; i < MM_CLASS_COUNT; i++)
        if (r->kcls[i] > 0.0f)
            so.classes |= (uint16_t)(1u << i);
    r->usable = so.classes;
    int e;
    if (st) {
        e = usable(r, st->cls) ? MM_OK : MM_E_NOROAD;
        r->s0 = *st;
        if (st->along && !st->oneway) {
            /* The direction of travel is known: the other way is a turn-around on the spot.
             * "Only if there is no other way" is a cost above any real route (28 hours);
             * forbidding it would leave a start that faces a dead end without a route. */
            float turn = opt->uturn_s > 0.0f ? opt->uturn_s : (opt->uturn_s < 0.0f ? 100000.0f : MM_ROUTE_UTURN_S);
            if (st->along > 0)
                r->turn_bw = turn;
            else
                r->turn_fw = turn;
        }
    } else {
        e = so.classes ? mm_snap(maps, n_maps, r->sx, r->sy, snap_u, &so, cache, &r->s0) : MM_E_NOROAD;
    }
    if (!e)
        e = mm_snap(maps, n_maps, r->gx, r->gy, snap_u, &so, cache, &r->s1);
    if (!e) {
        /* the search measures distances from the points on the road */
        r->sx = r->s0.x;
        r->sy = r->s0.y;
        r->gx = r->s1.x;
        r->gy = r->s1.y;
        /* the hierarchy's distances in units, as asked for and as they stand (an array: on
         * a CPU without FPU every operation on one of them is a call) */
        enum { LV_NEAR, LV_MID, LV_FAR };
        double lv0[3], lv[3];
        lv0[LV_NEAR] = (opt->near_m > 0 ? opt->near_m : 1500.0f) / unit_m;
        lv0[LV_MID] = (opt->mid_m > 0 ? opt->mid_m : 6000.0f) / unit_m;
        lv0[LV_FAR] = (opt->far_m > 0 ? opt->far_m : 20000.0f) / unit_m;
        memcpy(lv, lv0, sizeof lv);
        double min_far = 3000.0 / unit_m;
        float dx = (float)(r->gx - r->sx), dy = (float)(r->gy - r->sy);
        double air = sqrt((double)dx * dx + (double)dy * dy);
        /* The hierarchy is a guess, and a search under it can fail in two ways although a
         * route exists. Too many junctions for the work memory: then fewer roads are
         * searched (narrowing). Start or goal cut off, typically a village whose only way
         * out is a minor road longer than 'near': then more roads are searched (widening).
         * A cut-off goal shows as "no route", or, if everything that can be reached does
         * not fit the memory, as "out of memory" too. */
        int narrowed = 0, widened = 0;        /* steps taken, as they stand for this attempt */
        int through = 0;                      /* roads without through traffic were let in */
        int through_free = 0;                 /* and their price given up for lack of memory */
        int areas_off = 0;                    /* the smaller roads around events given up for it */
        int same_roads = 0;                   /* this attempt only has more work memory */
        int probe = 0;                        /* 1 = this attempt tries wider levels after "out of
                                               * memory"; 2 = that has been tried */
        int max_attempts = opt->max_attempts ? opt->max_attempts : MM_ROUTE_ATTEMPTS;
        int beyond = lv[LV_NEAR] < air;             /* the way leaves the all-roads areas */
        for (int attempt = 0; attempt < max_attempts; attempt++) {
            out->attempts++;
            r->near2 = (float)(lv[LV_NEAR] * lv[LV_NEAR]);
            r->mid2 = (float)(lv[LV_MID] * lv[LV_MID]);
            r->far2 = (float)(lv[LV_FAR] * lv[LV_FAR]);
            for (int i = 0; i < 3; i++)       /* (at most 540 km, at any coord_bits far below 2^31 units) */
                r->area_r[i] = (int32_t)(lv[i] * (opt->event_area > 0.0f ? opt->event_area : MM_ROUTE_EVENT_AREA));
            /* which roads without through traffic belong to start and goal depends on the
             * hierarchy (their zones end where it ends), so they are looked up whenever it
             * has changed */
            if (!same_roads) {
                e = zone_fill(r, 0);
                if (!e)
                    e = zone_fill(r, 1);
                if (e)
                    break;
            }
            same_roads = 0;
            r->blocked = r->shut_seen = 0;
            e = search(r);
#ifdef MM_ROUTE_DEBUG
            fprintf(stderr, "attempt %d: e %d near %.0f mid %.0f far %.0f nodes %u/%u expanded %u\n", attempt, e,
                    lv[LV_NEAR] * unit_m, lv[LV_MID] * unit_m, lv[LV_FAR] * unit_m, r->n, r->cap, r->expanded);
#endif
            int widen = 0;
            if (e == MM_E_NOROUTE) {
                /* No route: more roads. As long as the secondary roads do not span the whole
                 * way, every time; beyond that once, because a goal that really cannot be
                 * reached costs a larger search with every step. */
                widen = !narrowed && (lv[LV_FAR] < air || (!widened && beyond));
                if (probe == 1)
                    probe = 2;                /* the probe's levels are the ones to go on from */
            } else if (e == MM_E_LIMIT) {
                if (lend < lend_max) {
                    /* more memory first. This is the normal way to grow from the small first
                     * loan and does not narrow the search: a later "no route" may still
                     * widen the hierarchy above */
                    lend = lend * 2 < lend_max ? lend * 2 : lend_max;
                    mm_cache_return(cache);
                    void *w = mm_cache_lend(cache, lend);
                    if (!w || set_work(r, w, lend))
                        break;
                    same_roads = 1;
                    continue;
                }
                if (r->area) {
                    /* out of memory with all of it, and smaller roads around closed and
                     * slow roads are part of what fills it: once more without them, before
                     * anything else is given up. Not counted as an attempt, so that this
                     * request gets the attempts it would have without them. */
                    r->area = 0;
                    areas_off = 1;
                    max_attempts++;
                    continue;
                }
                if (r->use_restricted == 2 && r->dear > 1.0f) {
                    /* out of memory with all of it, in the search that pays for roads without
                     * through traffic: the price makes it look at everything that is cheaper
                     * to reach first. The route counts more than the price: once more
                     * without it, before roads are taken away. Not counted as an attempt, so
                     * that this request gets the attempts it would have without a price. */
                    r->dear = 1.0f;
                    through_free = 1;
                    max_attempts++;
                    continue;
                }
                if (!probe && !widened && !narrowed && !through && beyond) {
                    /* out of memory with all of it: before roads are taken away, one attempt
                     * with more of them, in case the goal is cut off. A connected search
                     * heads for the goal and needs far fewer junctions than one that fills
                     * the memory with everything it can reach. Not counted as an attempt, so
                     * that the narrowing below keeps all of its steps. */
                    probe = 1;
                    max_attempts++;
                    widen = 1;
                } else {
                    if (probe == 1) {         /* it did not help: back to the levels asked for */
                        probe = 2;
                        memcpy(lv, lv0, sizeof lv);
                        widened = 0;
                    }
                    if (lv[LV_FAR] > min_far) {
                        /* out of memory: major roads only from closer to start and goal on;
                         * the all-roads area around them stays */
                        narrowed++;
                        lv[LV_FAR] = lv[LV_FAR] * 0.5 > min_far ? lv[LV_FAR] * 0.5 : min_far;
                        if (lv[LV_MID] > lv[LV_FAR])
                            lv[LV_MID] = lv[LV_FAR];
                        if (lv[LV_NEAR] > lv[LV_MID])
                            lv[LV_NEAR] = lv[LV_MID];
                        continue;
                    }
                }
            }
            if (!widen) {
                if (e == MM_E_NOROUTE && (r->blocked || r->shut_seen)) {
                    /* No way with the roads that are open to through traffic, no wider
                     * hierarchy left to try, and the search left roads aside that are not
                     * open to it, or that are closed: a place that can only be reached over
                     * one of them. Once more, with roads without through traffic at a
                     * multiple of their time outside the zones of start and goal, and with
                     * closed roads at theirs: the route then takes the one it needs and no
                     * other as a short cut, unless that saves more than the multiple. (That
                     * search leaves none aside, so this happens once.) */
                    if (!r->use_restricted)
                        r->use_restricted = 2;
                    r->open_all = r->n_edge != 0;
                    through = 1;
                    continue;
                }
                break;
            }
            for (int i = 0; i < 3; i++)
                lv[i] *= 3.0;
            widened++;
        }
        out->widened = (uint8_t)widened;
        out->narrowed = (uint8_t)narrowed;
        out->restricted = (uint8_t)((r->s0.attr & MM_ATTR_NO_THROUGH ? MM_ROUTE_START_RESTRICTED : 0) |
                                    (r->s1.attr & MM_ATTR_NO_THROUGH ? MM_ROUTE_GOAL_RESTRICTED : 0) |
                                    (r->zone[0].wide ? MM_ROUTE_START_WIDE : 0) |
                                    (r->zone[1].wide ? MM_ROUTE_GOAL_WIDE : 0) |
                                    (through && r->use_restricted == 2 ? MM_ROUTE_THROUGH : 0) |
                                    (through_free ? MM_ROUTE_THROUGH_FREE : 0));
        out->closed = (uint8_t)(r->closed | (r->open_all ? MM_ROUTE_CLOSED_THROUGH : 0) |
                                (areas_off ? MM_ROUTE_AREAS_OFF : 0));
        if (e == MM_E_NOROUTE && narrowed)
            e = MM_E_LIMIT;                   /* the limits made it fail, not the roads */
    }
    out->nodes = r->n;
    out->node_cap = r->cap;
    out->work_bytes = r->work_bytes;
    out->expanded = r->expanded;
    out->passed = r->passed;
    if (!e) {
        out->time_s = r->node[GOAL].f;
        if (r->turn_fw > 0.0f || r->turn_bw > 0.0f) {
            /* Did the route leave the start against the direction of travel? The first point
             * after the start tells: B, A, or the goal itself on the start's own segment. */
            const mm_road_pt *s = &r->s0;
            uint16_t k = GOAL;
            while (r->node[k].parent != START)
                k = r->node[k].parent;
            int to_b;
            if (k == GOAL) {
                to_b = r->s1.la >= s->la;
            } else if (s->ax == s->bx && s->ay == s->by) {
                /* a loop: A and B are one point, and the cheaper way round was taken */
                float k0 = r->kcls[s->cls];
                to_b = !(s->la * k0 + r->turn_bw < s->lb * k0 + r->turn_fw);
            } else {
                to_b = r->node[k].x == s->bx && r->node[k].y == s->by;
            }
            float turn = to_b ? r->turn_fw : r->turn_bw;
            if (turn > 0.0f) {
                out->uturn = 1;
                out->time_s -= turn;          /* the time of a route is driving time */
            }
        }
        e = store_route(r, out);
        if (!e) {
            out->time_s -= r->dear_s;         /* driving time, as with the turn-around */
            out->delay_s = r->slow_s;
            if (r->shut_passed)
                out->closed |= MM_ROUTE_CLOSED_PASSED;
            double L = 0;
            for (uint32_t i = 1; i < out->n; i++) {
                mm_element el = {0, out->pt[i - 1].x, out->pt[i - 1].y, out->pt[i].x, out->pt[i].y,
                                 out->pt[i].s, 0};
                L += elem_len(&el);
            }
            out->length_m = (float)(L * unit_m);
        }
    }
    out->tile_visits = r->tile_visits;
    cache->bulk = bulk0;
    if (e) {                                  /* no route: the cache gets everything back */
        mm_cache_return(cache);
        out->pt = NULL;
        out->n = 0;
        out->uturn = 0;
        out->time_s = out->delay_s = 0.0f;
    }
    return e;
}

uint32_t mm_route_static_size(void)
{
    return (uint32_t)sizeof(rctx_t);
}

/* ---------------------------------------------------------------- drawing */
typedef struct {
    const mm_draw *d;
    mm_style st;
    int32_t icx, icy;              /* view centre, file units (integer part) */
    float cx, cy, scale, hw, hh;   /* fraction of the centre, px per unit */
    float lx, ly;                  /* last point, screen */
    int have;
} rdraw;

static int clip_line(float *x0, float *y0, float *x1, float *y1, float xmax, float ymax)
{
    float t0 = 0.0f, t1 = 1.0f, dx = *x1 - *x0, dy = *y1 - *y0;
    float p[4] = {-dx, dx, -dy, dy}, q[4] = {*x0, xmax - *x0, *y0, ymax - *y0};
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0.0f) {
            if (q[i] < 0.0f)
                return 0;
        } else {
            float t = q[i] / p[i];
            if (p[i] < 0.0f) {
                if (t > t1) return 0;
                if (t > t0) t0 = t;
            } else {
                if (t < t0) return 0;
                if (t < t1) t1 = t;
            }
        }
    }
    float ax = *x0 + t0 * dx, ay = *y0 + t0 * dy;
    *x1 = *x0 + t1 * dx;
    *y1 = *y0 + t1 * dy;
    *x0 = ax;
    *y0 = ay;
    return 1;
}

static void rd_to(rdraw *g, float x, float y)
{
    if (g->have) {
        float x0 = g->lx, y0 = g->ly, x1 = x, y1 = y;
        if (clip_line(&x0, &y0, &x1, &y1, 2.0f * g->hw - 1.0f, 2.0f * g->hh - 1.0f))
            g->d->line(g->d->user, (int16_t)lroundf(x0), (int16_t)lroundf(y0), (int16_t)lroundf(x1),
                       (int16_t)lroundf(y1), &g->st);
    }
    g->lx = x;
    g->ly = y;
    g->have = 1;
}

typedef struct { rdraw *g; float px, py; } rdarc;

static void rd_arc_pt(void *user, float x, float y)
{
    rdarc *a = (rdarc *)user;
    rd_to(a->g, (a->px + x) * a->g->scale + a->g->hw, (a->py + y) * a->g->scale + a->g->hh);
}

void mm_route_draw(const mm_route *r, const mm_view *v, const mm_draw *d)
{
    if (!r || r->n < 2 || !d || !d->line)
        return;
    if (!(v->zoom >= MM_ZOOM_MIN && v->zoom <= MM_ZOOM_MAX))     /* as mm_render: nothing is drawn */
        return;
    rdraw g;
    memset(&g, 0, sizeof g);
    g.d = d;
    uint32_t wx, wy;
    mm_lonlat_to_world(v->lon, v->lat, &wx, &wy);
    int sh = 32 - r->coord_bits;
    g.icx = (int32_t)(wx >> sh);
    g.icy = (int32_t)(wy >> sh);
    g.cx = (float)(wx & ((1u << sh) - 1u)) / (float)(1u << sh);
    g.cy = (float)(wy & ((1u << sh) - 1u)) / (float)(1u << sh);
    g.scale = (float)pow(2.0, v->zoom - 24.0) * (float)(1u << sh);
    g.hw = v->width * 0.5f;
    g.hh = v->height * 0.5f;
    float mpp = mm_view_mpp(v);
    float f = 1.6f / powf(mpp > 0.01f ? mpp : 0.01f, 0.6f);
    f = f < 0.18f ? 0.18f : (f > 1.4f ? 1.4f : f);
    g.st.cls = MM_ROUTE_CLASS;
    g.st.pass = MM_PASS_FILL;
    g.st.width = 7.0f * f < 2.0f ? 2.0f : 7.0f * f;
    float err = 0.5f / g.scale;               /* half a pixel, in file units */
    /* the view in file units relative to its centre, for skipping far parts quickly */
    float vx0 = -g.hw / g.scale, vx1 = g.hw / g.scale;
    float vy0 = -g.hh / g.scale, vy1 = g.hh / g.scale;
    for (uint32_t i = 0; i < r->n; i++) {
        const mm_route_pt *p = &r->pt[i];
        float rx = (float)(p->x - g.icx) - g.cx, ry = (float)(p->y - g.icy) - g.cy;
        float sx = rx * g.scale + g.hw, sy = ry * g.scale + g.hh;
        if (i == 0 || p->s == 0.0f) {
            rd_to(&g, sx, sy);
            continue;
        }
        const mm_route_pt *q = &r->pt[i - 1];
        float pad = fabsf(p->s);
        float qx = (float)(q->x - g.icx) - g.cx, qy = (float)(q->y - g.icy) - g.cy;
        float bx0 = (qx < rx ? qx : rx) - pad, bx1 = (qx > rx ? qx : rx) + pad;
        float by0 = (qy < ry ? qy : ry) - pad, by1 = (qy > ry ? qy : ry) + pad;
        if (bx1 < vx0 || bx0 > vx1 || by1 < vy0 || by0 > vy1) {
            rd_to(&g, sx, sy);                /* off screen: a chord is enough */
            continue;
        }
        rdarc a = {&g, qx, qy};
        mm_arc_flatten((float)(p->x - q->x), (float)(p->y - q->y), p->s, err, rd_arc_pt, &a);
    }
}

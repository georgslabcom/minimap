/*
 * minimap route search (see minimap.h and FORMAT.md 4.1)
 *
 * A* over the connection points of the road pieces. Nothing is precomputed: when a junction
 * is expanded, the pieces through it are read from the tiles around it (through the tile
 * cache, filtered by the pieces' bounding boxes). Junctions are matched by their exact
 * coordinates, also across tiles and region files.
 *
 * Work memory, per junction: node 16 bytes + heap slot 2 + hash slots ~4.
 */
#include <math.h>
#include <string.h>

#include "minimap.h"
#ifdef MM_ROUTE_DEBUG
#include <stdio.h>
#endif

#define EMPTY 0xFFFFu
#define CLOSED 0xFFFEu
#define START 0u
#define GOAL 1u
#define EXT_SLOTS 64

static const uint8_t default_speed[MM_CLASS_COUNT] = {
    /* motorway trunk primary secondary tertiary */ 110, 80, 60, 50, 50,
    /* links */ 60, 50, 40, 40, 40,
    /* unclassified residential living_street service road */ 40, 30, 10, 15, 30};

typedef struct {
    int32_t x, y;
    float f;             /* g + h */
    uint16_t parent;
    uint16_t hpos;       /* position in the heap, CLOSED, or EMPTY */
} rnode;

/* where a point (start or goal) lies on a piece */
typedef struct {
    mm_map *m;
    int32_t tx, ty;
    uint32_t piece;      /* piece index in the tile */
    uint32_t k;          /* element */
    float t;             /* fraction of the element's length */
    int32_t x, y;        /* the point on the road */
    float d2;            /* squared distance to the wanted point (search) */
    uint8_t cls, oneway, found;
    int32_t ax, ay, bx, by;   /* connection points before and after */
    float la, lb;             /* length from A to the point, from the point to B (units) */
} snap;

typedef struct {
    const mm_map *m;
    int32_t tx, ty;
    mm_rect r;
    uint8_t valid, has;
} ext_slot;

typedef struct {
    mm_map *const *maps;
    int n_maps;
    mm_cache *cache;
    rnode *node;
    uint16_t *heap, *hash;
    uint32_t cap, n, nheap, hmask;
    float kcls[MM_CLASS_COUNT];   /* seconds per unit, per class */
    float kh;                     /* heuristic: seconds per unit at top speed */
    int32_t gx, gy, sx, sy;
    float near2, mid2, far2;      /* squared radii, units */
    snap s0, s1;
    int full;                     /* out of nodes */
    ext_slot ext[EXT_SLOTS];
    uint32_t expanded, tile_visits, work_bytes;
    void (*yield)(void *user);
    void *yield_user;
    /* expansion state */
    uint16_t u;
    int32_t ux, uy;
    float gu;
    /* piece walk */
    int32_t lx, ly;               /* last connection point */
    int after_u;
    uint8_t pcls, pow_;
    int err;
} rctx_t;

/* ---------------------------------------------------------------- helpers */
#define elem_len mm_element_length

/* road hierarchy: all roads near start and goal, fewer further away
 *   near:  every class          mid: up to tertiary (+ links)
 *   far:   up to secondary      beyond: motorway, trunk, primary (+ links) */
static int class_ok(const rctx_t *r, int cls, int32_t x, int32_t y)
{
    if (cls <= MM_PRIMARY || (cls >= MM_MOTORWAY_LINK && cls <= MM_PRIMARY_LINK))
        return 1;
    float ax = (float)(x - r->sx), ay = (float)(y - r->sy);
    float bx = (float)(x - r->gx), by = (float)(y - r->gy);
    float d = ax * ax + ay * ay, e = bx * bx + by * by;
    if (e < d)
        d = e;
    if (cls >= MM_UNCLASSIFIED)
        return d <= r->near2;
    if (cls == MM_TERTIARY || cls == MM_TERTIARY_LINK)
        return d <= r->mid2;
    return d <= r->far2;                      /* secondary, secondary_link */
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
    if (d <= r->near2)
        return 255;
    if (d <= r->mid2)
        return MM_TERTIARY_LINK;
    if (d <= r->far2)
        return MM_SECONDARY_LINK;
    return MM_PRIMARY_LINK;
}

static float heur(const rctx_t *r, int32_t x, int32_t y)
{
    float dx = (float)(x - r->gx), dy = (float)(y - r->gy);
    return sqrtf(dx * dx + dy * dy) * r->kh;
}

/* tile extent through a small cache (one flash read per tile and search) */
static int tile_reach(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, mm_rect *out)
{
    uint32_t h = ((uint32_t)tx * 31u + (uint32_t)ty * 17u + (uint32_t)(uintptr_t)m) % EXT_SLOTS;
    ext_slot *s = &r->ext[h];
    if (!s->valid || s->m != m || s->tx != tx || s->ty != ty) {
        s->valid = 1;
        s->m = m;
        s->tx = tx;
        s->ty = ty;
        s->has = mm_tile_extent(m, tx, ty, &s->r) == MM_OK;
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
                if (!tile_reach(r, m, tx, ty, &e))
                    continue;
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

/* ---------------------------------------------------------------- expansion */
static int ex_piece(void *user, uint8_t cls, uint8_t oneway, int32_t sx, int32_t sy)
{
    rctx_t *r = (rctx_t *)user;
    r->lx = sx;
    r->ly = sy;
    r->pcls = cls;
    r->pow_ = oneway;
    r->after_u = (sx == r->ux && sy == r->uy);
    return 0;
}

static void ex_node(void *user, int32_t x, int32_t y, float len)
{
    rctx_t *r = (rctx_t *)user;
    float k = r->kcls[r->pcls];
    if (r->after_u) {                         /* u -> this point, in drawing direction */
        if (class_ok(r, r->pcls, x, y))
            relax(r, x, y, len * k);
        r->after_u = 0;
    }
    if (x == r->ux && y == r->uy) {
        if (!r->pow_ && class_ok(r, r->pcls, r->lx, r->ly))   /* u -> previous point, against it */
            relax(r, r->lx, r->ly, len * k);
        r->after_u = 1;
    }
    r->lx = x;
    r->ly = y;
}

static int ex_tile(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, const mm_rect *q,
                   const mm_rect *ext, void *arg)
{
    (void)arg;
    mm_graph_cb cb = {ex_piece, ex_node, r};
    r->tile_visits++;
    /* classes by the tile's distance (not the junction's): a tile is always read with the
     * same classes, so the cache never has to decode it again */
    int e = mm_tile_graph(m, r->cache, tx, ty, tile_cls(r, ext), q, &cb);
    return e == MM_E_NOTILE ? MM_OK : e;
}

static void goal_edges(rctx_t *r)
{
    const snap *g = &r->s1;
    float k = r->kcls[g->cls];
    if (r->ux == g->ax && r->uy == g->ay)
        relax_k(r, GOAL, r->gu + g->la * k, r->u, g->x, g->y);
    /* against the drawing direction only on two-way roads, or if the goal is B itself */
    if ((!g->oneway || (g->x == g->bx && g->y == g->by)) && r->ux == g->bx && r->uy == g->by)
        relax_k(r, GOAL, r->gu + g->lb * k, r->u, g->x, g->y);
}

static int same_segment(const snap *a, const snap *b)
{
    return a->m == b->m && a->tx == b->tx && a->ty == b->ty && a->piece == b->piece &&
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
    relax(r, r->s0.bx, r->s0.by, r->s0.lb * k0);
    if (!r->s0.oneway || (r->s0.x == r->s0.ax && r->s0.y == r->s0.ay))
        relax(r, r->s0.ax, r->s0.ay, r->s0.la * k0);
    if (same_segment(&r->s0, &r->s1)) {
        float d = r->s1.la - r->s0.la;
        if (d >= 0.0f || !r->s0.oneway)
            relax_k(r, GOAL, fabsf(d) * k0, START, r->s1.x, r->s1.y);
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
        mm_rect q = {n->x, n->y, n->x, n->y};
        int e = for_tiles(r, &q, ex_tile, NULL);
        if (e)
            return e;
        goal_edges(r);
        if (r->full)
            return MM_E_LIMIT;
    }
    return MM_E_NOROUTE;
}

/* ---------------------------------------------------------------- snapping */
typedef struct {
    rctx_t *r;
    snap *s;
    mm_map *m;
    int32_t tx, ty;
    int32_t px, py;      /* wanted point */
    uint32_t piece;
    uint8_t cls, oneway;
    uint32_t k;
} snapctx;

static int sn_piece(void *user, const mm_piece *p)
{
    snapctx *c = (snapctx *)user;
    c->piece = p->index;
    c->cls = p->cls;
    c->oneway = p->oneway;
    c->k = 0;
    return 0;
}

static void sn_try(snapctx *c, float ax, float ay, float bx, float by, float t0, float t1)
{
    /* segment A->B (relative to the wanted point), covering element fraction t0..t1 */
    float dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    float t = l2 > 0.0f ? -(ax * dx + ay * dy) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    float qx = ax + t * dx, qy = ay + t * dy, d2 = qx * qx + qy * qy;
    if (!c->s->found || d2 < c->s->d2) {
        snap *s = c->s;
        s->found = 1;
        s->d2 = d2;
        s->m = c->m;
        s->tx = c->tx;
        s->ty = c->ty;
        s->piece = c->piece;
        s->cls = c->cls;
        s->oneway = c->oneway;
        s->k = c->k;
        s->t = t0 + t * (t1 - t0);
        s->x = c->px + (int32_t)lroundf(qx);
        s->y = c->py + (int32_t)lroundf(qy);
    }
}

typedef struct { snapctx *c; float ox, oy, lx, ly, step; int i; } flat_acc;

static void count_pt(void *user, float x, float y)
{
    (void)x; (void)y;
    (*(int *)user)++;
}

static void sn_flat_pt(void *user, float x, float y)
{
    flat_acc *a = (flat_acc *)user;       /* x, y relative to the element start */
    x += a->ox;
    y += a->oy;
    sn_try(a->c, a->lx, a->ly, x, y, a->step * (float)a->i, a->step * (float)(a->i + 1));
    a->lx = x;
    a->ly = y;
    a->i++;
}

static void sn_element(void *user, const mm_piece *p, const mm_element *e)
{
    snapctx *c = (snapctx *)user;
    (void)p;
    if (c->r->kcls[c->cls] <= 0.0f) {         /* class not usable (speed 0) */
        c->k++;
        return;
    }
    float ax = (float)(e->x0 - c->px), ay = (float)(e->y0 - c->py);
    if (e->s == 0.0f) {
        sn_try(c, ax, ay, (float)(e->x1 - c->px), (float)(e->y1 - c->py), 0.0f, 1.0f);
    } else {
        /* the flattened points are spread evenly along the arc (equal halves) */
        float dx = (float)(e->x1 - e->x0), dy = (float)(e->y1 - e->y0);
        int n = 0;
        mm_arc_flatten(dx, dy, e->s, 0.5f, count_pt, &n);
        flat_acc a = {c, ax, ay, ax, ay, 1.0f / (float)(n ? n : 1), 0};
        mm_arc_flatten(dx, dy, e->s, 0.5f, sn_flat_pt, &a);
    }
    c->k++;
}

static int sn_tile(rctx_t *r, mm_map *m, int32_t tx, int32_t ty, const mm_rect *q,
                   const mm_rect *ext, void *arg)
{
    (void)ext;
    snapctx c = {r, (snap *)arg, m, tx, ty, 0, 0, 0, 0, 0, 0};
    c.px = (q->x0 + q->x1) / 2;
    c.py = (q->y0 + q->y1) / 2;
    mm_tile_cb cb = {sn_piece, sn_element, NULL, &c};
    r->tile_visits++;
    int e = mm_tile_visit(m, r->cache, tx, ty, 255, q, &cb);
    return e == MM_E_NOTILE ? MM_OK : e;
}

/* second pass over the chosen piece: connection points around the point */
typedef struct {
    snap *s;
    int in, done;
    uint32_t k;
    int32_t lx, ly;
    float acc;
} spanctx;

static int sp_piece(void *user, const mm_piece *p)
{
    spanctx *c = (spanctx *)user;
    c->in = p->index == c->s->piece;
    c->k = 0;
    c->lx = p->sx;
    c->ly = p->sy;
    c->acc = 0.0f;
    return !c->in;
}

static void sp_element(void *user, const mm_piece *p, const mm_element *e)
{
    spanctx *c = (spanctx *)user;
    (void)p;
    if (c->done)
        return;
    snap *s = c->s;
    float L = elem_len(e);
    if (c->k == s->k) {
        s->ax = c->lx;
        s->ay = c->ly;
        s->la = c->acc + s->t * L;
        c->acc = (1.0f - s->t) * L;
    } else {
        c->acc += L;
    }
    if (e->node) {
        if (c->k >= s->k) {
            s->bx = e->x1;
            s->by = e->y1;
            s->lb = c->acc;
            c->done = 1;
        }
        c->lx = e->x1;
        c->ly = e->y1;
        if (c->k < s->k)
            c->acc = 0.0f;
    }
    c->k++;
}

static int do_snap(rctx_t *r, int32_t x, int32_t y, float rad, snap *s)
{
    memset(s, 0, sizeof(*s));
    int32_t R = (int32_t)rad + 1;
    mm_rect q = {x - R, y - R, x + R, y + R};
    int e = for_tiles(r, &q, sn_tile, s);
    if (e)
        return e;
    if (!s->found || s->d2 > rad * rad)
        return MM_E_NOROAD;
    spanctx c = {s, 0, 0, 0, 0, 0, 0.0f};
    mm_tile_cb cb = {sp_piece, sp_element, NULL, &c};
    e = mm_tile_visit(s->m, r->cache, s->tx, s->ty, 255, NULL, &cb);
    return e ? e : (c.done ? MM_OK : MM_E_FORMAT);
}

/* ---------------------------------------------------------------- geometry of the result */
typedef struct {
    rctx_t *r;
    mm_route *out;
    /* edge search: pieces where u and v are consecutive connection points */
    int32_t ux, uy, vx, vy;
    float best;
    mm_map *bm;
    int32_t btx, bty;
    uint32_t bpiece, bk0, bk1;   /* elements bk0..bk1 (inclusive) form the edge */
    int bback;                   /* 1 = against drawing direction */
    /* walk */
    mm_map *m;
    int32_t tx, ty;
    uint32_t piece, k, kconn;    /* element after the last connection point */
    int32_t lx, ly;
    float acc;
    uint8_t cls, oneway;
    int found;
} geoctx;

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
    return 0;
}

static void ed_element(void *user, const mm_piece *p, const mm_element *e)
{
    geoctx *g = (geoctx *)user;
    (void)p;
    g->acc += elem_len(e);
    if (e->node) {
        float c = g->acc * g->r->kcls[g->cls];
        int fw = g->lx == g->ux && g->ly == g->uy && e->x1 == g->vx && e->y1 == g->vy;
        int bw = !g->oneway && g->lx == g->vx && g->ly == g->vy && e->x1 == g->ux && e->y1 == g->uy;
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
    (void)ext;
    geoctx *g = (geoctx *)arg;
    g->m = m;
    g->tx = tx;
    g->ty = ty;
    mm_tile_cb cb = {ed_piece, ed_element, NULL, g};
    int e = mm_tile_visit(m, r->cache, tx, ty, 255, q, &cb);
    return e == MM_E_NOTILE ? MM_OK : e;
}

static int put(mm_route *o, int32_t x, int32_t y, float s)
{
    if (o->n && o->pt[o->n - 1].x == x && o->pt[o->n - 1].y == y)
        return MM_OK;                         /* zero-length step */
    if (o->n >= o->cap)
        return MM_E_LIMIT;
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
} emitctx;

static int em_piece(void *user, const mm_piece *p)
{
    emitctx *c = (emitctx *)user;
    c->in = p->index == c->piece;
    c->k = 0;
    if (c->in && c->k0 == 0 && c->t0 == 0.0f && !c->err)
        c->err = put(c->g->out, p->sx, p->sy, 0.0f);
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
    mm_route *o = c->g->out;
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
static void reverse_pts(mm_route *o, uint32_t from)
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

static int emit_span(rctx_t *r, mm_route *o, mm_map *m, int32_t tx, int32_t ty, uint32_t piece,
                     uint32_t k0, float t0, uint32_t k1, float t1, int back)
{
    geoctx g;
    memset(&g, 0, sizeof g);
    g.r = r;
    g.out = o;
    /* the span joins the route at its last point: emit it on its own, then append */
    uint32_t join = o->n;
    emitctx c = {&g, piece, k0, k1, 0, t0, t1, 0, 0};
    mm_tile_cb cb = {em_piece, em_element, NULL, &c};
    o->n = join;
    /* emit into the free part of the buffer, without the de-duplication against the route */
    mm_route tmp = *o;
    tmp.pt = o->pt + join;
    tmp.cap = o->cap - join;
    tmp.n = 0;
    g.out = &tmp;
    int e = mm_tile_visit(m, r->cache, tx, ty, 255, NULL, &cb);
    if (e)
        return e;
    if (c.err)
        return c.err;
    if (back) {
        mm_route rv = tmp;
        rv.n = tmp.n;
        reverse_pts(&rv, 0);
    }
    /* append: skip the first point if it equals the route's last point */
    uint32_t skip = (join && tmp.n && o->pt[join - 1].x == tmp.pt[0].x && o->pt[join - 1].y == tmp.pt[0].y) ? 1 : 0;
    if (skip)
        memmove(o->pt + join, o->pt + join + 1, (tmp.n - 1) * sizeof(mm_route_pt));
    o->n = join + tmp.n - skip;
    if (!join && o->n)
        o->pt[0].s = 0.0f;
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
static int snap_range(rctx_t *r, const snap *s, uint32_t *ka, uint32_t *kb)
{
    kwalk w = {s->piece, s->k, 0, 0, 0, 0, 0};
    mm_tile_cb cb = {kw_piece, kw_element, NULL, &w};
    int e = mm_tile_visit(s->m, r->cache, s->tx, s->ty, 255, NULL, &cb);
    if (e)
        return e;
    if (!w.done)
        return MM_E_FORMAT;
    *ka = w.ka;
    *kb = w.kb;
    return MM_OK;
}

static int build_geometry(rctx_t *r, mm_route *o)
{
    /* path: goal -> start through the parents, stored reversed in the (now unused) heap */
    uint32_t len = 0;
    uint16_t k = GOAL;
    while (k != START) {
        if (len >= r->cap)
            return MM_E_FORMAT;
        r->heap[len++] = k;
        k = r->node[k].parent;
    }
    r->heap[len++] = START;
    o->n = 0;
    uint32_t ka0, kb0, ka1, kb1;
    int e = snap_range(r, &r->s0, &ka0, &kb0);
    if (!e)
        e = snap_range(r, &r->s1, &ka1, &kb1);
    if (e)
        return e;
    const snap *s0 = &r->s0, *s1 = &r->s1;
    if (len == 2) {                                  /* start -> goal on one segment */
        int back = s1->la < s0->la;
        uint32_t a = back ? s1->k : s0->k, b = back ? s0->k : s1->k;
        float ta = back ? s1->t : s0->t, tb = back ? s0->t : s1->t;
        if (a == b && ta > tb) { float t = ta; ta = tb; tb = t; }
        e = emit_span(r, o, s0->m, s0->tx, s0->ty, s0->piece, a, ta, b, tb, back);
        if (!e && o->n == 0)
            e = put(o, s0->x, s0->y, 0.0f);
        return e;
    }
    /* first real node: B (forward) or A (backward) of the start piece */
    uint16_t v1 = r->heap[len - 2];
    int fw0 = r->node[v1].x == s0->bx && r->node[v1].y == s0->by;
    if (fw0)
        e = emit_span(r, o, s0->m, s0->tx, s0->ty, s0->piece, s0->k, s0->t, kb0, 1.0f, 0);
    else
        e = emit_span(r, o, s0->m, s0->tx, s0->ty, s0->piece, ka0, 0.0f, s0->k, s0->t, 1);
    if (e)
        return e;
    for (uint32_t i = len - 2; i >= 2; i--) {
        uint16_t a = r->heap[i], b = r->heap[i - 1];
        geoctx g;
        memset(&g, 0, sizeof g);
        g.r = r;
        g.ux = r->node[a].x;
        g.uy = r->node[a].y;
        g.vx = r->node[b].x;
        g.vy = r->node[b].y;
        mm_rect q = {g.ux, g.uy, g.ux, g.uy};
        e = for_tiles(r, &q, ed_tile, &g);
        if (e)
            return e;
        if (!g.found)
            return MM_E_FORMAT;
        e = emit_span(r, o, g.bm, g.btx, g.bty, g.bpiece, g.bk0, 0.0f, g.bk1, 1.0f, g.bback);
        if (e)
            return e;
    }
    /* last real node -> goal: from A (forward) or B (backward) */
    uint16_t vl = r->heap[1];
    int fw1 = r->node[vl].x == s1->ax && r->node[vl].y == s1->ay;
    if (fw1)
        e = emit_span(r, o, s1->m, s1->tx, s1->ty, s1->piece, ka1, 0.0f, s1->k, s1->t, 0);
    else
        e = emit_span(r, o, s1->m, s1->tx, s1->ty, s1->piece, s1->k, s1->t, kb1, 1.0f, 1);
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

/* ---------------------------------------------------------------- public */
int mm_route_find(mm_map *const *maps, int n_maps, double lon0, double lat0, double lon1, double lat1,
                  const mm_route_opts *opt, mm_cache *cache, void *work, uint32_t work_size, mm_route *out)
{
    static const mm_route_opts defaults = {NULL, 0, 0, 0, 0, 0, NULL, NULL};
    if (!opt)
        opt = &defaults;
    out->n = 0;
    out->length_m = out->time_s = 0.0f;
    out->nodes = out->node_cap = out->work_bytes = out->expanded = out->tile_visits = out->attempts = 0;
    if (n_maps < 1)
        return MM_E_FORMAT;
    int B = maps[0]->h.coord_bits;
    for (int i = 0; i < n_maps; i++)
        if (maps[i]->h.coord_bits != B || !(maps[i]->h.flags & MM_FLAG_JUNCTIONS))
            return MM_E_FORMAT;
    out->coord_bits = (uint8_t)B;

    static rctx_t ctx;                 /* ~3 KiB: static, not on the stack */
    rctx_t *r = &ctx;
    memset(r, 0, sizeof(*r));
    r->maps = maps;
    r->n_maps = n_maps;
    r->cache = cache;
    r->yield = opt->yield;
    r->yield_user = opt->yield_user;
    /* work memory: borrowed from the cache, a third of the allowed amount first, more if
     * the search runs out of it (a short route then leaves more room for tiles) */
    uint32_t lend_max = 0, lend = 0;
    if (!work) {
        if (!cache || !cache->buf)
            return MM_E_LIMIT;
        lend_max = work_size ? work_size : cache->size / 4 * 3;
        lend = lend_max / 3;
        if (lend < 4096)
            lend = lend_max;
        work = mm_cache_lend(cache, lend);
        if (!work)
            return MM_E_LIMIT;
        work_size = lend;
    }
    if (set_work(r, work, work_size)) {
        if (lend)
            mm_cache_return(cache);
        return MM_E_LIMIT;
    }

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
    float w = opt->weight > 0.0f ? (opt->weight < 1.0f ? 1.0f : opt->weight) : MM_ROUTE_WEIGHT;
    r->kh = (float)(unit_min * 0.98 * 3.6 / vmax * w);
    uint32_t wx, wy;
    int sh = 32 - B;
    mm_lonlat_to_world(lon0, lat0, &wx, &wy);
    r->sx = (int32_t)(wx >> sh);
    r->sy = (int32_t)(wy >> sh);
    mm_lonlat_to_world(lon1, lat1, &wx, &wy);
    r->gx = (int32_t)(wx >> sh);
    r->gy = (int32_t)(wy >> sh);

    float snap_u = (float)((opt->snap_m > 0 ? opt->snap_m : 300.0f) / unit_m);
    int e = do_snap(r, r->sx, r->sy, snap_u, &r->s0);
    if (!e)
        e = do_snap(r, r->gx, r->gy, snap_u, &r->s1);
    if (!e) {
        /* the search measures distances from the points on the road */
        r->sx = r->s0.x;
        r->sy = r->s0.y;
        r->gx = r->s1.x;
        r->gy = r->s1.y;
        double near_u = (opt->near_m > 0 ? opt->near_m : 1500.0f) / unit_m;
        double mid_u = (opt->mid_m > 0 ? opt->mid_m : 6000.0f) / unit_m;
        double far_u = (opt->far_m > 0 ? opt->far_m : 20000.0f) / unit_m;
        double min_far = 3000.0 / unit_m;
        float dx = (float)(r->gx - r->sx), dy = (float)(r->gy - r->sy);
        double air = sqrt((double)dx * dx + (double)dy * dy);
        int was_limit = 0;
        for (int attempt = 0; attempt < 8; attempt++) {
            out->attempts++;
            r->near2 = (float)(near_u * near_u);
            r->mid2 = (float)(mid_u * mid_u);
            r->far2 = (float)(far_u * far_u);
            e = search(r);
#ifdef MM_ROUTE_DEBUG
            fprintf(stderr, "attempt %d: e %d near %.0f mid %.0f far %.0f nodes %u/%u expanded %u\n", attempt, e,
                    near_u * unit_m, mid_u * unit_m, far_u * unit_m, r->n, r->cap, r->expanded);
#endif
            if (e == MM_E_NOROUTE && !was_limit && far_u < air) {
                near_u *= 3.0;                /* hierarchy too strict here: more roads */
                mid_u *= 3.0;
                far_u *= 3.0;
                continue;
            }
            if (e == MM_E_LIMIT) {
                was_limit = 1;
                if (lend && lend < lend_max) {
                    lend = lend * 2 < lend_max ? lend * 2 : lend_max;   /* more memory first */
                    mm_cache_return(cache);
                    void *w = mm_cache_lend(cache, lend);
                    if (!w || set_work(r, w, lend))
                        break;
                    continue;
                }
                if (far_u > min_far) {
                    /* out of memory: major roads only from closer to start and goal on;
                     * the all-roads area around them stays */
                    far_u = far_u * 0.5 > min_far ? far_u * 0.5 : min_far;
                    if (mid_u > far_u)
                        mid_u = far_u;
                    if (near_u > mid_u)
                        near_u = mid_u;
                    continue;
                }
            }
            break;
        }
        if (e == MM_E_NOROUTE && was_limit)
            e = MM_E_LIMIT;                   /* the limits made it fail, not the roads */
    }
    out->nodes = r->n;
    out->node_cap = r->cap;
    out->work_bytes = r->work_bytes;
    out->expanded = r->expanded;
    if (!e) {
        out->time_s = r->node[GOAL].f;
        e = build_geometry(r, out);
        if (!e) {
            double L = 0;
            for (uint32_t i = 1; i < out->n; i++) {
                mm_element el = {0, out->pt[i - 1].x, out->pt[i - 1].y, out->pt[i].x, out->pt[i].y,
                                 out->pt[i].s, 0};
                L += elem_len(&el);
            }
            out->length_m = (float)(L * unit_m);
        } else {
            out->n = 0;
        }
    }
    out->tile_visits = r->tile_visits;
    if (lend)
        mm_cache_return(cache);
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

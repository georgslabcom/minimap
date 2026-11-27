/* dump every tile (pieces + elements) and every name as text, for comparison tests */
#include <string.h>
#include "host_io.h"

static int on_piece(void *u, const mm_piece *p)
{
    (void)u;
    printf("P %u %d %u %d %d %u\n", p->cls, p->name, p->oneway, p->sx, p->sy, p->n_elements);
    return 0;
}
static void on_el(void *u, const mm_piece *p, const mm_element *e)
{
    (void)u; (void)p;
    printf("E %u %d %d %.3f %u\n", e->type, e->x1, e->y1, e->s, e->node);
}

static void on_place(void *u, const mm_place *p)
{
    (void)u;
    printf("L %d %d %u %u\n", p->x, p->y, p->type, p->name);
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: mm_dump file.mmap [mapped]\n"); return 1; }
    static mm_map m;
    int e = host_open(&m, argv[1], argc > 2);
    if (e) { fprintf(stderr, "open failed %d\n", e); return 1; }
    if (mm_check_crc(&m)) { fprintf(stderr, "crc failed\n"); return 1; }
    mm_tile_cb cb = {on_piece, on_el, NULL, NULL};
    /* MM_DUMP_CACHE_KB=n: go through a tile cache of n KiB (every tile is visited twice,
     * the second visit is printed, so it comes from the cache when it fits) */
    static mm_cache cache;
    mm_cache *cp = NULL;
    if (getenv("MM_DUMP_CACHE_KB")) {
        uint32_t kb = (uint32_t)atoi(getenv("MM_DUMP_CACHE_KB"));
        mm_cache_init(&cache, malloc(kb * 1024u), kb * 1024u);
        cp = &cache;
    }
    mm_tile_cb quiet = {NULL, NULL, NULL, NULL};
    for (uint32_t ty = m.h.tile_y0; ty < m.h.tile_y0 + m.h.tiles_h; ty++)
        for (uint32_t tx = m.h.tile_x0; tx < m.h.tile_x0 + m.h.tiles_w; tx++) {
            uint32_t off, size;
            if (mm_tile_find(&m, (int32_t)tx, (int32_t)ty, &off, &size)) continue;
            mm_rect ex;
            mm_tile_extent(&m, (int32_t)tx, (int32_t)ty, &ex);
            printf("T %u %u %d %d %d %d\n", tx, ty, ex.x0, ex.y0, ex.x1, ex.y1);
            if (cp) mm_tile_visit(&m, cp, (int32_t)tx, (int32_t)ty, 255, NULL, &quiet);
            if ((e = cp ? mm_tile_visit(&m, cp, (int32_t)tx, (int32_t)ty, 255, NULL, &cb)
                        : mm_tile_decode(&m, (int32_t)tx, (int32_t)ty, 255, &cb))) {
                fprintf(stderr, "decode %u %u failed %d\n", tx, ty, e); return 1;
            }
        }
    for (uint32_t ty = m.h.tile_y0; ty < m.h.tile_y0 + m.h.tiles_h; ty++)
        for (uint32_t tx = m.h.tile_x0; tx < m.h.tile_x0 + m.h.tiles_w; tx++)
            if ((e = mm_places_in_tile(&m, (int32_t)tx, (int32_t)ty, on_place, NULL)) && e != MM_E_NOTILE) {
                fprintf(stderr, "places %u %u failed %d\n", tx, ty, e); return 1;
            }
    char name[MM_NAME_MAX];
    for (uint32_t i = 0; i < m.h.n_names; i++) {
        if ((e = mm_name(&m, i, name, sizeof name)) < 0) { fprintf(stderr, "name %u failed %d\n", i, e); return 1; }
        for (char *c = name; *c; c++) if (*c == 0x1f) *c = '|';
        printf("N %u %s\n", i, name);
    }
    if (cp)
        fprintf(stderr, "cache: %u hits, %u misses, %u fallbacks, %u tiles held, %u bytes used\n",
                (unsigned)cp->hits, (unsigned)cp->misses, (unsigned)cp->fallbacks, (unsigned)cp->n,
                (unsigned)cp->used);
    return 0;
}

/*
 * minimap — portable C99 driver for .mmap road maps (format version 1, see FORMAT.md)
 *
 *  - no dynamic memory: every structure is provided by the caller
 *  - storage port: a read(offset, buf, len) callback, or a pointer to memory-mapped flash
 *  - display port: draw_line() and optional draw_text() callbacks, in screen pixels
 *  - single-precision float maths (fast on MCUs with an FPU: ESP32, Cortex-M4F/M7)
 *
 * Roads, street and place names, rendering, tile cache; route search in minimap_route.c.
 * House numbers, address search and GPS snapping follow in later modules.
 */
#ifndef MINIMAP_H
#define MINIMAP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MM_DRIVER_VERSION "2026-11-27.9"   /* changes with every driver change */

/* ---------------------------------------------------------------- configuration */
#ifndef MM_READ_BUF
#define MM_READ_BUF 64          /* bytes read from storage at a time (non-mapped)      */
#endif
#ifndef MM_MAX_LABELS
#define MM_MAX_LABELS 64        /* labels per render call: places + streets (16 B each) */
#endif
#ifndef MM_NAME_MAX
#define MM_NAME_MAX 128         /* longest street name in bytes, incl. terminator      */
#endif
#ifndef MM_CACHE_TILES
#define MM_CACHE_TILES 48       /* tiles a cache can hold at most (any buffer size)      */
#endif
#define MM_MAX_TOKENS 255
#define MM_MAX_SYMBOLS 512

/* ---------------------------------------------------------------- errors */
typedef enum {
    MM_OK = 0,
    MM_E_IO = -1,        /* storage read failed                          */
    MM_E_FORMAT = -2,    /* not a minimap file or corrupt                */
    MM_E_VERSION = -3,   /* unsupported format version                   */
    MM_E_FLAGS = -4,     /* unknown required flag                        */
    MM_E_CRC = -5,       /* checksum mismatch (mm_check_crc)             */
    MM_E_NOTILE = -6,    /* no data in this tile                         */
    MM_E_LIMIT = -7,     /* a compile-time limit or a buffer is too small */
    MM_E_NOROAD = -8,    /* route: no road near the start or the goal    */
    MM_E_NOROUTE = -9    /* route: start and goal are not connected      */
} mm_err;

/* ---------------------------------------------------------------- storage port */
typedef struct {
    /* read len bytes at offset into buf; return 0 on success. Not used if base != NULL. */
    int (*read)(void *user, uint32_t offset, void *buf, uint32_t len);
    void *user;
    const uint8_t *base;   /* memory-mapped file: pointer to byte 0, or NULL */
} mm_io;

/* ---------------------------------------------------------------- file header */
typedef struct {
    uint8_t version, coord_bits, tile_level, flags;
    uint32_t tile_x0, tile_y0;
    uint16_t tiles_w, tiles_h;
    uint8_t max_overhang, k_start, k_count, k_delta, k_sag, k_prefix, name_index_bits;
    uint32_t off_tile_index, off_names, off_tiles, file_size;
    uint32_t n_names, n_pieces, data_timestamp, crc32, off_extensions;
} mm_header;

#define MM_FLAG_ONEWAY 0x01
#define MM_FLAG_JUNCTIONS 0x02      /* element ends carry a junction marker (routing) */
#define MM_FLAG_EXTENSIONS 0x10
#define MM_FLAG_TILE_EXTENTS 0x20   /* the tile index tells how far each tile's roads reach */

/* one open map file (one region). Size: about 2.6 KiB. */
typedef struct {
    mm_io io;
    mm_header h;
    char region_id[32];
    uint32_t n_tiles, off_bitmap, off_rank, off_offsets, off_extents;
    /* place names (PLAC section), 0 = none */
    uint32_t plc_bitmap, plc_rank, plc_offsets, plc_search, plc_blobs;
    uint8_t plc_k, plc_type_bits;
    /* name table */
    uint32_t tok_base;
    uint16_t n_tokens;
    uint16_t tok_off[MM_MAX_TOKENS + 1];
    uint16_t n_syms;
    uint16_t sym[MM_MAX_SYMBOLS];
    uint16_t hcount[16], hfirst[16], hoffset[16];
    uint8_t hmax;
    uint16_t block_size;
    uint32_t n_blocks, off_block_offsets, off_block_data;
} mm_map;

/* road classes (id = drawing importance, 0 most important) */
enum {
    MM_MOTORWAY, MM_TRUNK, MM_PRIMARY, MM_SECONDARY, MM_TERTIARY,
    MM_MOTORWAY_LINK, MM_TRUNK_LINK, MM_PRIMARY_LINK, MM_SECONDARY_LINK, MM_TERTIARY_LINK,
    MM_UNCLASSIFIED, MM_RESIDENTIAL, MM_LIVING_STREET, MM_SERVICE, MM_ROAD, MM_CLASS_COUNT
};

/* ---------------------------------------------------------------- core API */
int mm_open(mm_map *m, const mm_io *io);
int mm_check_crc(mm_map *m);                                    /* reads the whole file */
const char *mm_class_name(int cls);

/* tile coordinates of a point, and tile lookup */
void mm_lonlat_to_world(double lon, double lat, uint32_t *wx, uint32_t *wy);   /* 2^32 world */
void mm_world_to_lonlat(uint32_t wx, uint32_t wy, double *lon, double *lat);
int mm_tile_find(mm_map *m, int32_t tx, int32_t ty, uint32_t *offset, uint32_t *size);

/* street name by index (from mm_piece.name). Writes a 0-terminated UTF-8 string
 * "name" or "name\x1fref" or "\x1fref"; returns its length or an mm_err. */
int mm_name(mm_map *m, uint32_t index, char *out, size_t cap);

/* index of a label that is exactly 'name' (UTF-8), or -1 (binary search, a few blocks) */
int32_t mm_name_find(mm_map *m, const char *name);

/* ---------------------------------------------------------------- place names
 * Cities, towns and villages (encoder option --places). */
enum { MM_PLACE_CITY = 0, MM_PLACE_TOWN = 1, MM_PLACE_VILLAGE = 2 };

typedef struct {
    int32_t x, y;              /* file units */
    uint8_t type;              /* MM_PLACE_... */
    uint32_t name;             /* label index (mm_name) */
} mm_place;

int mm_has_places(const mm_map *m);
/* call cb for every place stored in the tile; MM_E_NOTILE if there are none */
int mm_places_in_tile(mm_map *m, int32_t tx, int32_t ty,
                      void (*cb)(void *user, const mm_place *p), void *user);
/* places whose name is exactly 'name'; returns how many were found (up to max are written) */
int mm_find_places(mm_map *m, const char *name, mm_place *out, int max);

/* ---------------------------------------------------------------- tile decoding
 * Coordinates are file units (2^coord_bits world). Elements arrive in order. */
typedef struct {
    uint8_t cls;
    uint8_t oneway;            /* only meaningful with MM_FLAG_ONEWAY */
    int32_t name;              /* -1 = no name */
    int32_t sx, sy;            /* start point */
    uint32_t n_elements;
    uint32_t index;            /* piece index within the tile (stored order) */
} mm_piece;

typedef struct {
    uint8_t type;              /* 0 line, 1 free arc, 2 tangent arc */
    int32_t x0, y0, x1, y1;    /* from P to Q */
    float s;                   /* sagitta (0 for lines), see FORMAT.md 4 */
    uint8_t node;              /* 1 = Q is a connection point: a junction (MM_FLAG_JUNCTIONS)
                                * or the piece's end. The piece start always is one. */
} mm_element;

typedef struct {
    /* called per piece; return nonzero to skip its elements (they are still decoded) */
    int (*piece)(void *user, const mm_piece *p);
    void (*element)(void *user, const mm_piece *p, const mm_element *e);
    void (*piece_end)(void *user, const mm_piece *p);          /* may be NULL */
    void *user;
} mm_tile_cb;

/* decode one tile; classes above max_class are not decoded (cheap zoom-out) */
int mm_tile_decode(mm_map *m, int32_t tx, int32_t ty, int max_class, const mm_tile_cb *cb);

/* flatten an arc element into points (P excluded, Q included), chord error <= max_err
 * file units; calls pt() with coordinates relative to P (float) */
void mm_arc_flatten(float dx, float dy, float s, float max_err,
                    void (*pt)(void *user, float x, float y), void *user);

/* area (file units, inclusive) that a tile's roads reach, arcs included. Without
 * MM_FLAG_TILE_EXTENTS: the tile grown by max_overhang tiles. */
typedef struct {
    int32_t x0, y0, x1, y1;    /* file units, inclusive */
} mm_rect;
int mm_tile_extent(mm_map *m, int32_t tx, int32_t ty, mm_rect *r);

/* ---------------------------------------------------------------- tile cache (optional)
 * Keeps decoded tiles in a buffer you provide, so a tile is decoded once and then drawn,
 * searched or redrawn from RAM. Each road piece also gets a bounding box, so pieces outside
 * the area of interest are skipped without any arithmetic. Any buffer size works: if a
 * tile does not fit, the least recently used tiles are dropped, and a tile larger than the
 * whole buffer is simply decoded directly. Typical need: 5-25 KiB per tile in a city
 * (about 12 bytes per element and 20 per piece). */
typedef struct {
    const mm_map *map;
    int32_t tx, ty;
    uint32_t off, len;         /* bytes in the buffer */
    uint32_t stamp;            /* last use */
    int8_t max_class;          /* classes decoded */
    uint8_t kind;              /* 0 = geometry (mm_tile_visit), 1 = road graph (mm_tile_graph) */
} mm_cache_entry;

typedef struct {
    uint8_t *buf;
    uint32_t size, used;
    mm_cache_entry e[MM_CACHE_TILES];
    uint16_t n;
    uint32_t clock;
    uint32_t hits, misses, fallbacks;    /* statistics */
    uint32_t lent;                       /* bytes lent out (mm_cache_lend) */
} mm_cache;

void mm_cache_init(mm_cache *c, void *buf, uint32_t size);
void mm_cache_clear(mm_cache *c);       /* call after closing or replacing a map */

/* lend the top 'bytes' of the cache buffer to someone else (the route search does this):
 * tiles stored there are dropped, the cache keeps working in the rest. Returns the memory
 * (4-byte aligned) or NULL if bytes is 0 or larger than the buffer. mm_cache_return gives
 * the memory back; tiles still cached stay valid. */
void *mm_cache_lend(mm_cache *c, uint32_t bytes);
void mm_cache_return(mm_cache *c);

/* like mm_tile_decode, but through the cache (c may be NULL). Pieces whose bounding box
 * lies completely outside 'filter' are skipped (filter may be NULL; it is a hint and is
 * ignored when the tile is decoded directly). Piece indexes are the same as without cache. */
int mm_tile_visit(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, int max_class,
                  const mm_rect *filter, const mm_tile_cb *cb);

/* road graph of a tile (FORMAT.md 4.1): per piece its start and its connection points with
 * the road length from the previous one. Through the cache this is a compact form (16 bytes
 * per piece + 6 per connection point; lengths precomputed), so graph searches need neither
 * the geometry nor any square roots. Pieces whose connection points all lie outside 'filter'
 * are skipped (cached tiles only). */
typedef struct {
    /* a piece starts; return nonzero to skip it */
    int (*piece)(void *user, uint8_t cls, uint8_t oneway, int32_t sx, int32_t sy);
    /* next connection point of the piece, 'len' file units of road after the previous one */
    void (*node)(void *user, int32_t x, int32_t y, float len);
    void *user;
} mm_graph_cb;

int mm_tile_graph(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, int max_class,
                  const mm_rect *filter, const mm_graph_cb *cb);

/* length of an element along the road (file units) */
float mm_element_length(const mm_element *e);

/* ---------------------------------------------------------------- rendering */
typedef struct {
    double lon, lat;           /* view centre */
    float zoom;                /* web-map zoom (256 px tiles): 16 = ~1.6 m/px at 53.5 N */
    int16_t width, height;     /* pixels */
    int8_t max_class;          /* -1 = automatic by zoom, else highest class to draw */
} mm_view;

enum { MM_PASS_CASING = 0, MM_PASS_FILL = 1, MM_PASS_THIN = 2 };

typedef struct {
    uint8_t cls;               /* road class */
    uint8_t pass;              /* MM_PASS_CASING (wider, outline colour), MM_PASS_FILL, MM_PASS_THIN */
    float width;               /* suggested line width in pixels */
} mm_style;

/* mm_style.cls of place labels (text callback): MM_PLACE_CLASS + MM_PLACE_CITY/TOWN/VILLAGE */
#define MM_PLACE_CLASS (MM_CLASS_COUNT + 1)

/* mm_draw.no_labels */
#define MM_NO_STREET_LABELS 1
#define MM_NO_PLACE_LABELS 2

typedef struct {
    /* draw a line in screen pixels (already clipped to the view) */
    void (*line)(void *user, int16_t x0, int16_t y0, int16_t x1, int16_t y1, const mm_style *st);
    /* draw a street label centred at x, y, rotated by angle (degrees, counter-clockwise);
     * NULL = no labels */
    void (*text)(void *user, const char *utf8, int16_t x, int16_t y, float angle, const mm_style *st);
    void *user;
    uint8_t casing;            /* 1 = draw outlines (two passes) for wide roads */
    uint8_t char_w, char_h;    /* label font metrics in pixels for collision tests (0 = 6 x 10) */
    /* optional: width in pixels of a text as the port will draw it (places use it to avoid
     * overlaps); NULL = estimated from char_w, larger for towns and cities */
    int (*text_width)(void *user, const char *utf8, const mm_style *st);
    uint8_t no_labels;         /* MM_NO_STREET_LABELS | MM_NO_PLACE_LABELS; 0 = all labels */
} mm_draw;

/* work memory for mm_render (labels: place names first, then street names), provided by
 * the caller; about 1 KiB. Without it no labels are drawn. Place names are shown up to
 * 600 m/px (cities), 250 m/px (towns), 50 m/px (villages); street names below 4 m/px. */
typedef struct {
    int16_t box[MM_MAX_LABELS][4];
    int32_t name[MM_MAX_LABELS];
    int16_t pos[MM_MAX_LABELS][2];
    uint8_t n;
} mm_render_mem;

typedef struct {
    uint32_t tiles, pieces, lines, labels, places;
} mm_render_stats;

/* draw every visible road of all given maps (regions); mem may be NULL (no labels) */
int mm_render(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
              mm_render_mem *mem, mm_render_stats *stats);

/* the same with a tile cache: tiles are decoded once, redraws and the passes come from RAM */
int mm_render_cached(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
                     mm_render_mem *mem, mm_render_stats *stats, mm_cache *cache);

/* metres per pixel at the view centre, and the class limit used automatically */
float mm_view_mpp(const mm_view *v);
int mm_auto_max_class(float mpp);

/* ---------------------------------------------------------------- route search
 * Shortest travel time by car between two points, searched at run time on the road data
 * (FORMAT.md 4.1); files need flags bit 1 (encoder option --routing). Travel times come from
 * a speed per road class. Far from start and goal only major roads are searched (road
 * hierarchy), which keeps memory small; if that finds no route or runs out of memory, the
 * search is repeated with other limits.
 * Memory: the search needs a work buffer, about 22 bytes per junction it visits. It can be
 * borrowed from the tile cache (the cache keeps working with the rest, and gets it back at
 * the end), or be passed separately. Tiles are read through the cache, like the renderer. */
#define MM_ROUTE_CLASS MM_CLASS_COUNT   /* mm_style.cls used by mm_route_draw */
#ifndef MM_ROUTE_WEIGHT
#define MM_ROUTE_WEIGHT 1.5f            /* default of mm_route_opts.weight */
#endif

typedef struct {
    int32_t x, y;              /* file units */
    float s;                   /* sagitta of the arc from the previous point (0 = line) */
} mm_route_pt;

typedef struct {
    const uint8_t *speed_kmh;  /* per road class (MM_CLASS_COUNT entries), NULL = defaults */
    float near_m, mid_m, far_m;/* all roads within near_m of start/goal, up to tertiary within
                                * mid_m, up to secondary within far_m, beyond only motorway,
                                * trunk, primary and their links; 0 = 1500 / 6000 / 20000 */
    float snap_m;              /* start/goal at most this far from a road; 0 = 300 */
    float weight;              /* search estimate factor (weighted A*): larger = fewer junctions in
                                * memory and fewer tile reads, routes may get longer in time (at
                                * most by this factor, in practice a few %). 1 = best route;
                                * 0 = MM_ROUTE_WEIGHT (1.5) */
    /* called regularly during a long search (every 64 junctions), e.g. to let an RTOS run
     * other tasks or feed a watchdog; NULL = not used */
    void (*yield)(void *user);
    void *yield_user;
} mm_route_opts;

typedef struct {
    mm_route_pt *pt;           /* caller's buffer for the route geometry */
    uint32_t cap;              /* its capacity in points (12 bytes each) */
    uint32_t n;                /* points in the route (first = start on the road) */
    uint8_t coord_bits;
    float length_m, time_s;
    /* statistics */
    uint32_t nodes, node_cap;  /* junctions held at the end / capacity of the work buffer */
    uint32_t work_bytes;       /* work buffer size */
    uint32_t expanded, tile_visits, attempts;
} mm_route;

/* search a route. work == NULL: borrow work_size bytes from the cache (0 = half of it).
 * Returns MM_OK, MM_E_NOROAD, MM_E_NOROUTE, MM_E_LIMIT (work memory or r->cap too small),
 * or a storage/format error. */
int mm_route_find(mm_map *const *maps, int n_maps, double lon0, double lat0, double lon1, double lat1,
                  const mm_route_opts *opt, mm_cache *cache, void *work, uint32_t work_size, mm_route *r);

/* static RAM used by the route search (its context; the work buffer comes on top) */
uint32_t mm_route_static_size(void);

/* draw the route over a map view (same view as mm_render), style cls = MM_ROUTE_CLASS */
void mm_route_draw(const mm_route *r, const mm_view *v, const mm_draw *d);

#ifdef __cplusplus
}
#endif
#endif

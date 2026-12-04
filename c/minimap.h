/*
 * minimap — portable C99 driver for .mmap road maps (format version 1, see FORMAT.md)
 *
 *  - no dynamic memory: every structure is provided by the caller
 *  - storage port: a read(offset, buf, len) callback, or a pointer to memory-mapped flash
 *  - display port: draw_line() and optional draw_text() callbacks, in screen pixels
 *  - single-precision float maths (fast on MCUs with an FPU: ESP32, Cortex-M4F/M7); the
 *    renderer projects and draws straight road segments with integers only, so that
 *    frames stay affordable without an FPU (ESP32-C3/C6, Cortex-M0/M3)
 *
 * Roads, street and place names, house numbers, address search, rendering, tile cache,
 * nearest road (mm_snap). Optional modules, each with its own header: route search in
 * minimap_route.c (minimap_route.h), navigation with GPS fixes in minimap_nav.c
 * (minimap_nav.h).
 */
#ifndef MINIMAP_H
#define MINIMAP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MM_DRIVER_VERSION "2026-12-03.8"    /* changes with every driver change */

/* ---------------------------------------------------------------- configuration */
#ifndef MM_READ_BUF
#define MM_READ_BUF 64          /* bytes read from storage at a time (non-mapped)      */
#endif
#ifndef MM_MAX_LABELS
#define MM_MAX_LABELS 64        /* labels per render call: places + streets (16 B each);
                                 * at most 255: mm_render_mem counts them in a byte */
#endif
#if MM_MAX_LABELS < 1 || MM_MAX_LABELS > 255
#error "MM_MAX_LABELS must be 1..255"
#endif
#ifndef MM_ADDR_TEXT
#define MM_ADDR_TEXT 24         /* house number text buffer ("12a", "12-14"); a longer text is
                                 * cut after the last UTF-8 character that fits */
#endif
#ifndef MM_MAX_OVERHANG
#define MM_MAX_OVERHANG 16      /* a map whose road pieces reach further than this many tiles
                                 * beyond their own is not opened (MM_E_LIMIT): every lookup
                                 * around a point reads (2 x overhang + 1) squared tiles. The
                                 * encoder writes 1 for tiles of 2.9 km */
#endif
#define MM_ADDR_RANGE 65536     /* a house-number range with this many numbers or more is
                                 * taken for damage (the German maps: 9,900 at most) */
#ifndef MM_ADDR_POLY
#define MM_ADDR_POLY 64         /* element ends of one road piece kept while placing its house
                                 * numbers (16 B each, on the stack). A number further along a
                                 * longer piece is placed by reading the piece again: exact,
                                 * but slower. Germany: 17 such pieces, up to 101 elements */
#endif
#if MM_ADDR_POLY < 2
#error "MM_ADDR_POLY must be at least 2"
#endif
#ifndef MM_NUMBER_GRID
#define MM_NUMBER_GRID 512      /* bytes of the house-number overlap grid in mm_render_mem */
#endif
#ifndef MM_NAME_MAX
#define MM_NAME_MAX 128         /* longest street name in bytes, incl. terminator      */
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
    MM_E_NOROAD = -8,    /* no road near the position (mm_snap; route: start or goal) */
    MM_E_NOROUTE = -9    /* route: start and goal are not connected      */
} mm_err;

/* ---------------------------------------------------------------- storage port */
typedef struct {
    /* read len bytes at offset into buf; return 0 on success. Not used if base != NULL. */
    int (*read)(void *user, uint32_t offset, void *buf, uint32_t len);
    void *user;
    const uint8_t *base;   /* memory-mapped file: pointer to byte 0, or NULL */
    uint32_t size;         /* bytes that can be read: the length of the mapping, of the file
                            * or of the partition. mm_open then refuses a file whose header
                            * says it is longer, which a file that was cut short does (a
                            * download that broke off), instead of reading beyond the end.
                            * 0 = not known: the header's file size is trusted */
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
#define MM_FLAG_ATTRIBUTES 0x04     /* road pieces carry attributes (mm_piece.attr) */
#define MM_FLAG_EXTENSIONS 0x10
#define MM_FLAG_TILE_EXTENTS 0x20   /* the tile index tells how far each tile's roads reach */

/* one open map file (one region). Size: 1,872 bytes, 1,852 on a 32-bit CPU. */
typedef struct {
    mm_io io;
    mm_header h;
    char region_id[32];        /* the name the map was encoded with ("hamburg"), free text */
    uint32_t n_tiles, off_bitmap, off_rank, off_offsets, off_extents;
    /* place names (PLAC section), 0 = none */
    uint32_t plc_bitmap, plc_rank, plc_offsets, plc_search, plc_blobs;
    /* house numbers (ADDR section), 0 = none */
    uint32_t adr_bitmap, adr_rank, adr_offsets, adr_search, adr_blobs, adr_postcodes;
    uint16_t adr_n_postcodes;
    uint8_t adr_pos_shift, adr_pc_bits;
    uint8_t adr_k[10];         /* k_piece k_first k_s k_span k_len k_ppos k_cnt k_cell k_sfxn k_sfxo */
    uint8_t plc_k, plc_type_bits;   /* (of the place section; here they fill a gap) */
    char country[3];           /* the country the map lies in, as the encoder was told: ISO
                                * 3166-1 alpha-2, two capital letters ("DE"). "" = the file
                                * does not say (CTRY section; files from before 2026-12-03
                                * have none). For example for the language in which a
                                * speech engine reads the road names of this map. */
    uint8_t hmax;              /* (of the name table) */
    /* name table */
    uint32_t tok_base;
    uint16_t n_tokens;
    uint16_t tok_off[MM_MAX_TOKENS + 1];
    uint16_t n_syms;
    uint16_t sym[MM_MAX_SYMBOLS];
    uint16_t hcount[16], hfirst[16], hoffset[16];
    uint16_t block_size;
    uint32_t n_blocks, off_block_offsets, off_block_data;
    uint32_t tile_decodes;     /* statistics: tiles of this file decoded from storage so far
                                * (mm_tile_decode, also when the cache or a search calls it) */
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
 * "name" or "name\x1fref" or "\x1fref"; returns its length or an mm_err: MM_E_LIMIT if
 * the name does not fit into cap bytes, MM_E_FORMAT if there is no name of that index. */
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
/* mm_piece.attr, from OpenStreetMap by the encoder. 0 in files without MM_FLAG_ATTRIBUTES. */
#define MM_ATTR_ROUNDABOUT 0x01     /* the piece is part of a roundabout */
#define MM_ATTR_NO_THROUGH 0x02     /* not open to through traffic of cars: private, closed to
                                     * motor vehicles, or only for those with a goal there */
#define MM_ATTR_TUNNEL 0x04         /* the piece lies in a tunnel */
#define MM_ATTR_BITS 4              /* bits of the field in the file; the fourth is reserved */

typedef struct {
    uint8_t cls;
    uint8_t oneway;            /* only meaningful with MM_FLAG_ONEWAY */
    uint8_t attr;              /* MM_ATTR_...; only with MM_FLAG_ATTRIBUTES */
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
 * (about 12 bytes per element and 20 per piece); a road graph tile far from the ends of a
 * route search is about 0.5 KiB, a tile of a view zoomed far out (main roads only) less.
 *
 * The cache keeps its own tables in the buffer too, so how many tiles it can hold follows
 * the buffer and not a setting:
 *   - a lookup table at the start, sized once by mm_cache_init: 2 bytes per 64 to 128 bytes
 *     of buffer (1.6 to 3.1 %). The cache holds at most half as many tiles as that table
 *     has slots: one per 128 to 256 bytes of buffer, 16,384 at most
 *   - one record per tile held (28 bytes, 32 on a 64-bit CPU), taken from the end of the
 *     cache's part of the buffer as tiles come and given back as they go
 * A buffer below 64 bytes holds nothing. */
typedef struct {
    uint8_t *buf;              /* tile data from here upward; the tiles' records downward from
                                * buf + size; above that what is lent */
    uint32_t size, used;       /* bytes of the cache's part; of them tile data */
    uint16_t *slot;            /* lookup table (in the buffer, below buf) */
    uint16_t n, n_max;         /* tiles held; most that the lookup table allows */
    uint16_t slot_mask;        /* slots - 1 */
    uint32_t clock;
    uint32_t hits, misses, fallbacks;    /* statistics */
    uint32_t lent;                       /* bytes lent out (mm_cache_lend) */
    /* A full cache drops least recently used tiles for a new one: just enough for a large
     * tile, so that a view keeps every tile it can, and a sixteenth of the buffer and of the
     * tiles it may hold for a small one, because the tiles that stay are moved each time.
     * bulk = 1 always drops an eighth: for work that passes through many small tiles; the
     * route search sets it while it runs. */
    uint8_t bulk;
    uint8_t route;                       /* the lent bytes hold a route (mm_route_find) */
    /* While the renderer draws a frame, the tiles the frame has used are not dropped
     * (held: those used after the stamp 'hold'). When a tile then finds no room beside
     * them, nothing more is stored until the frame is done (full): the frame draws the
     * tiles that fit from the cache and decodes the others directly. */
    uint8_t held, full;
    uint32_t hold;
} mm_cache;

/* buf: any address; the cache uses the aligned part of it. Initializing a cache again also
 * gives up a route stored in it (see mm_route_find). */
void mm_cache_init(mm_cache *c, void *buf, uint32_t size);
/* drop all tiles; call after closing or replacing a map. A stored route stays. */
void mm_cache_clear(mm_cache *c);
/* bytes free for more tiles; every tile needs its record from them too */
uint32_t mm_cache_free(const mm_cache *c);

/* Lend the top 'bytes' of the cache buffer to someone else: tiles stored there are dropped,
 * the cache keeps working in the rest. Returns the memory (4-byte aligned) or NULL if bytes
 * is 0, larger than the buffer, or something is lent already. There is one loan at a time,
 * and the route search uses it: for its work memory while it runs, and for the route it
 * found afterwards (until mm_route_release or the next search).
 * mm_cache_relend changes the size of the loan: it always ends at the end of the buffer, so
 * it grows and shrinks at its lower end, and the part that stays lent keeps its contents.
 * Returns the new start, or NULL (loan unchanged) if nothing is lent or bytes is 0 or
 * larger than the buffer.
 * mm_cache_return gives all of it back; tiles still cached stay valid. */
void *mm_cache_lend(mm_cache *c, uint32_t bytes);
void *mm_cache_relend(mm_cache *c, uint32_t bytes);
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
    /* a piece starts (attr: MM_ATTR_... as in mm_piece); return nonzero to skip it */
    int (*piece)(void *user, uint8_t cls, uint8_t oneway, uint8_t attr, int32_t sx, int32_t sy);
    /* next connection point of the piece, 'len' file units of road after the previous one */
    void (*node)(void *user, int32_t x, int32_t y, float len);
    void *user;
} mm_graph_cb;

int mm_tile_graph(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, int max_class,
                  const mm_rect *filter, const mm_graph_cb *cb);

/* 1 if the cache holds the tile's road graph with at least max_class (no reading needed) */
int mm_cache_has_graph(const mm_cache *c, const mm_map *m, int32_t tx, int32_t ty, int max_class);

/* length of an element along the road (file units) */
float mm_element_length(const mm_element *e);

/* ---------------------------------------------------------------- nearest road
 * The point on a road that is nearest to a position: for the ends of a route, a GPS fix or
 * a tap on the map. Every road within 'radius' of the position is compared; with a
 * direction of travel only the roads that run that way.
 * Whole-number tests decide which elements can matter at all; floating point is used only
 * for the elements within reach of the position, so a call stays cheap without an FPU. */
typedef struct {
    mm_map *map;               /* the file that holds the road piece */
    int32_t tx, ty;            /* its tile */
    uint32_t piece;            /* piece index within the tile (mm_piece.index) */
    uint32_t element;          /* element of the piece that the point lies on */
    float t;                   /* where on the element: fraction of its length, 0..1 */
    int32_t x, y;              /* the point on the road, file units */
    float d2;                  /* squared distance from the position to the point, file units */
    int32_t name;              /* label index of the road (mm_name), -1 = no name */
    uint8_t cls;               /* road class */
    uint8_t oneway;            /* 1 = may only be driven in the piece's drawing direction */
    int8_t along;              /* with a direction of travel: 1 = it follows the drawing direction
                                * of the piece, -1 = it runs against it; 0 = none was given */
    uint8_t attr;              /* MM_ATTR_... of the road piece (roundabout, no through traffic,
                                * tunnel); 0 in files without MM_FLAG_ATTRIBUTES */
    float dir_x, dir_y;        /* drawing direction of the road at the point, unit vector
                                * (x east, y south) */
    int32_t ax, ay, bx, by;    /* connection points before (A) and after (B) the point */
    float la, lb;              /* road length from A to the point and from the point to B,
                                * file units */
} mm_road_pt;

typedef struct {
    uint16_t classes;          /* road classes to consider, bit n = class n; 0 = all */
    float dir_x, dir_y;        /* direction of travel (x east, y south, any length);
                                * 0, 0 = not known: no test */
    float dir_cos;             /* a road fits the direction of travel if the cosine of the angle
                                * between the two is at least this; 0 = 0.7071 (45 degrees).
                                * A one-way road only fits in its own direction. */
} mm_snap_opts;

/* x, y and radius in file units; all maps must have the same coord_bits. radius: at most
 * 2^20. opt may be NULL (all classes, no direction). Tiles are read through the cache if
 * one is given (c may be NULL: each tile is then decoded from storage, the tile of the
 * result twice).
 * Returns MM_OK, MM_E_NOROAD (nothing within the radius, or nothing that fits the
 * direction), MM_E_LIMIT (radius too large), MM_E_FORMAT or a storage error; *out is only
 * valid after MM_OK. */
int mm_snap(mm_map *const *maps, int n_maps, int32_t x, int32_t y, float radius,
            const mm_snap_opts *opt, mm_cache *c, mm_road_pt *out);

/* ---------------------------------------------------------------- house numbers
 * (encoder option --addresses). Most numbers are stored as ranges along a road piece and are
 * placed on the road; others are individual points at their own position. */
#define MM_NO_NAME 0xFFFFFFFFu

typedef struct {
    int32_t x, y;              /* file units: on the road (ranges) or the house (points) */
    char number[MM_ADDR_TEXT]; /* "12", "12a", "12-14" (UTF-8) */
    uint32_t name;             /* label index of the street or place, MM_NO_NAME if none */
    uint16_t postcode;         /* index for mm_postcode() */
    int8_t side;               /* 1 = right of dir, 0 = left, -1 = individual point */
    uint8_t cls;               /* road class of the range's piece (255 for points) */
    float dir_x, dir_y;        /* unit direction of the road at the number (ranges) */
} mm_address;

int mm_has_addresses(const mm_map *m);
/* all house numbers stored in a tile. The road tile is read through the cache if given
 * (NULL = from storage). MM_E_NOTILE if the tile has none. */
int mm_addresses_in_tile(mm_map *m, mm_cache *c, int32_t tx, int32_t ty,
                         void (*cb)(void *user, const mm_address *a), void *user);
/* postcode text of an index ("" = none); returns its length or an mm_err */
int mm_postcode(mm_map *m, uint16_t index, char *out, size_t cap);
/* search: street name exactly as on the map ("Ratzeburger Allee"), number ("88", "12 A" =
 * "12a"), postcode or NULL. cb is called for every match (e.g. to keep the one nearest to
 * a place). Returns how many were found, or an mm_err. */
int mm_search_address(mm_map *m, mm_cache *c, const char *street, const char *number,
                      const char *postcode, void (*cb)(void *user, const mm_address *a), void *user);

/* ---------------------------------------------------------------- rendering */
#define MM_ZOOM_MIN 0.0f        /* the world is 256 pixels wide */
#define MM_ZOOM_MAX 32.0f

typedef struct {
    double lon, lat;           /* view centre. Out of range is taken as the nearest valid
                                * position, a value that is no number (NaN) as the north-west
                                * corner of the world: defined, and nothing to draw there */
    float zoom;                /* web-map zoom (256 px tiles): 16 = ~1.6 m/px at 53.5 N.
                                * MM_ZOOM_MIN to MM_ZOOM_MAX; outside it, or no number,
                                * mm_render returns MM_E_LIMIT and mm_route_draw draws
                                * nothing */
    int16_t width, height;     /* pixels */
    int8_t max_class;          /* -1 = automatic by zoom, else highest class to draw */
} mm_view;

enum { MM_PASS_CASING = 0, MM_PASS_FILL = 1, MM_PASS_THIN = 2 };

typedef struct {
    uint8_t cls;               /* road class */
    uint8_t pass;              /* MM_PASS_CASING (wider, outline colour), MM_PASS_FILL, MM_PASS_THIN */
    float width;               /* suggested line width in pixels */
} mm_style;

/* mm_style.cls of place labels (text callback): MM_PLACE_CLASS + MM_PLACE_CITY/TOWN/VILLAGE.
 * (MM_CLASS_COUNT itself is the style class of a drawn route: MM_ROUTE_CLASS, minimap_route.h) */
#define MM_PLACE_CLASS (MM_CLASS_COUNT + 1)

/* mm_style.cls of house numbers (text callback) */
#define MM_NUMBER_CLASS (MM_PLACE_CLASS + 3)

/* mm_draw.no_labels */
#define MM_NO_STREET_LABELS 1
#define MM_NO_PLACE_LABELS 2
#define MM_NO_HOUSE_NUMBERS 4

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

/* work memory for mm_render (labels: place names first, then street names, then house
 * numbers), provided by the caller; about 1.5 KiB. Without it no labels are drawn. Place
 * names are shown up to 600 m/px (cities), 250 m/px (towns), 50 m/px (villages); street
 * names below 4 m/px, house numbers below 1.3 m/px. */
typedef struct {
    int16_t box[MM_MAX_LABELS][4];
    int32_t name[MM_MAX_LABELS];
    int16_t pos[MM_MAX_LABELS][2];
    uint8_t n;
    uint8_t grid[MM_NUMBER_GRID];   /* screen cells holding a house number */
} mm_render_mem;

/* how a frame used the tile cache (mm_render_stats.cache) */
enum {
    MM_FRAME_UNCACHED = 0,         /* no cache given: every tile decoded for every pass */
    MM_FRAME_CACHED = 1,           /* drawn through the cache */
    MM_FRAME_CACHE_TOO_SMALL = 2   /* the frame's tiles do not fit the cache together: those
                                    * that fit were drawn from it, the others decoded directly
                                    * for every pass */
};

/* what one call of mm_render did */
typedef struct {
    uint32_t tiles;            /* tiles the frame read, each counted once */
    uint32_t pieces;           /* road pieces the draw passes went through (not all are in
                                * the view; one with an outline counts twice). Through a
                                * cache only pieces whose box meets the view get that far,
                                * without one every piece of a tile: the same frame counts
                                * fewer with a cache. */
    uint32_t lines;            /* calls of the line callback */
    uint32_t labels, places, numbers;   /* street names, place names, house numbers written */
    uint32_t decodes;          /* tiles decoded from storage during the call. Through a cache:
                                * the tiles that were not in it. Without: every tile again
                                * for each pass and class group that draws it. */
    uint8_t cache;             /* MM_FRAME_... */
} mm_render_stats;

/* draw every visible road of all given maps (regions); mem may be NULL (no labels), stats
 * may be NULL. cache: a tile cache, so that tiles are decoded once and redraws and the
 * passes come from RAM; NULL = none, every tile is decoded from storage for each pass. */
int mm_render(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
              mm_render_mem *mem, mm_render_stats *stats, mm_cache *cache);

/* metres per pixel at the view centre (a zoom out of range counts as the nearest valid
 * one), and the class limit used automatically */
float mm_view_mpp(const mm_view *v);
int mm_auto_max_class(float mpp);

#ifdef __cplusplus
}
#endif
#endif

/*
 * minimap — portable C99 driver for .mmap road maps. See minimap.h and FORMAT.md.
 */
#include "minimap.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define MM_PI 3.14159265358979323846
#define EARTH_M 40075016.686

/* ================================================================ storage */

static int rd(const mm_map *m, uint32_t off, void *buf, uint32_t len)
{
    if (off > m->h.file_size || len > m->h.file_size - off)
        return MM_E_FORMAT;
    if (m->io.base) {
        memcpy(buf, m->io.base + off, len);
        return MM_OK;
    }
    return m->io.read(m->io.user, off, buf, len) ? MM_E_IO : MM_OK;
}

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int rd_u8(const mm_map *m, uint32_t off, uint8_t *v) { return rd(m, off, v, 1); }
static int rd_u16(const mm_map *m, uint32_t off, uint16_t *v)
{
    uint8_t b[2];
    int e = rd(m, off, b, 2);
    *v = le16(b);
    return e;
}
static int rd_u32(const mm_map *m, uint32_t off, uint32_t *v)
{
    uint8_t b[4];
    int e = rd(m, off, b, 4);
    *v = le32(b);
    return e;
}

/* ================================================================ bit reader
 * MSB-first over the byte range [start, end) of the file. Up to 64 bits are kept in an
 * accumulator; bytes come from memory-mapped storage or a small read window. */
typedef struct {
    const mm_map *m;
    uint64_t acc;              /* next bits, MSB first; bits below nbits are zero */
    int nbits;                 /* valid bits in acc */
    uint32_t pos;              /* next byte to load (absolute) */
    uint32_t end;              /* byte end (exclusive) */
    uint32_t win_off, win_len;
    int err;
    uint8_t win[MM_READ_BUF];
} br_t;

static void br_init(br_t *b, const mm_map *m, uint32_t start, uint32_t end)
{
    b->m = m;
    b->acc = 0;
    b->nbits = 0;
    b->pos = start;
    b->end = end;
    b->win_off = 0;
    b->win_len = 0;
    b->err = 0;
    if (end > m->h.file_size || start > end) {   /* corrupt offsets: read nothing */
        b->pos = b->end = 0;
        b->err = 1;
    }
}

static void br_refill(br_t *b)
{
    const uint8_t *base = b->m->io.base;
    while (b->nbits <= 56 && b->pos < b->end) {
        uint8_t c;
        if (base) {
            c = base[b->pos];
        } else {
            if (b->pos - b->win_off >= b->win_len) {
                uint32_t n = b->end - b->pos;
                if (n > MM_READ_BUF)
                    n = MM_READ_BUF;
                if (b->m->io.read(b->m->io.user, b->pos, b->win, n)) {
                    b->err = 1;
                    b->pos = b->end;
                    return;
                }
                b->win_off = b->pos;
                b->win_len = n;
            }
            c = b->win[b->pos - b->win_off];
        }
        b->acc |= (uint64_t)c << (56 - b->nbits);
        b->nbits += 8;
        b->pos++;
    }
}

/* read n bits, 0 <= n <= 32. Past the end: zeros and err set. */
static uint32_t br_bits(br_t *b, int n)
{
    if (n <= 0)
        return 0;
    if (b->nbits < n) {
        br_refill(b);
        if (b->nbits < n) {
            b->err = 1;
            b->nbits = n;                    /* the missing bits read as 0 */
        }
    }
    uint32_t v = (uint32_t)(b->acc >> (64 - n));
    b->acc <<= n;
    b->nbits -= n;
    return v;
}

static uint32_t br_bit(br_t *b) { return br_bits(b, 1); }

static int clz64(uint64_t x)               /* x != 0 */
{
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_clzll(x);
#else
    int n = 0;
    while (!(x & 0x8000000000000000ull)) {
        x <<= 1;
        n++;
    }
    return n;
#endif
}

static uint32_t br_eg(br_t *b, int k)
{
    if (b->nbits < 32)
        br_refill(b);
    if (b->acc == 0) {
        b->err = 1;
        return 0;
    }
    int z = clz64(b->acc);                 /* leading zeros of the code */
    if (z >= b->nbits || z + k > 31) {
        b->err = 1;
        return 0;
    }
    b->acc <<= z;
    b->nbits -= z;
    return br_bits(b, z + 1 + k) - (1u << k);
}

static int32_t unzigzag(uint32_t u) { return (int32_t)(u >> 1) ^ -(int32_t)(u & 1u); }
static int32_t br_seg(br_t *b, int k) { return unzigzag(br_eg(b, k)); }

/* A sum of decoded values, which a damaged file can make as large as it likes: defined
 * for every pair of numbers, where a + b is not. */
static int32_t add_wrap(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }

/* Where a point stored in a tile can lie: at most max_overhang tiles from the tile (2.1 of
 * the format), and inside the world. A point outside is damaged data. This is what keeps
 * every coordinate the driver works with a number of at most 31 bits near its tile, so
 * that the differences and products of the code behind the decoders stay in range. */
typedef struct {
    uint32_t x0, y0, w, h;
} pt_box;

static void pt_box_of(const mm_header *H, int32_t tx, int32_t ty, pt_box *r)
{
    int shift = H->coord_bits - H->tile_level;
    uint32_t ov = H->max_overhang, n = (uint32_t)1 << H->tile_level;
    uint32_t ux = (uint32_t)tx, uy = (uint32_t)ty;
    r->x0 = (ux > ov ? ux - ov : 0) << shift;
    r->y0 = (uy > ov ? uy - ov : 0) << shift;
    r->w = ((ux + ov + 1 < n ? ux + ov + 1 : n) << shift) - r->x0;
    r->h = ((uy + ov + 1 < n ? uy + ov + 1 : n) << shift) - r->y0;
}

static int pt_in(const pt_box *r, int32_t x, int32_t y)
{
    return (uint32_t)x - r->x0 < r->w && (uint32_t)y - r->y0 < r->h;
}

static void br_align(br_t *b)              /* skip to the next byte boundary */
{
    int r = b->nbits & 7;
    b->acc <<= r;
    b->nbits -= r;
}

static uint32_t br_varint(br_t *b)        /* byte aligned */
{
    uint32_t v = 0;
    br_align(b);
    for (int shift = 0; shift <= 28; shift += 7) {
        uint32_t c = br_bits(b, 8);
        v |= (c & 0x7fu) << shift;
        if (!(c & 0x80u) || b->err)
            return v;
    }
    b->err = 1;
    return 0;
}

/* ================================================================ open */

int mm_open(mm_map *m, const mm_io *io)
{
    uint8_t h[64];
    memset(m, 0, sizeof(*m));
    m->io = *io;
    if (io->size && io->size < 64)
        return MM_E_FORMAT;                   /* not even a header */
    m->h.file_size = 64;                      /* allow the header read */
    if (rd(m, 0, h, 64))
        return MM_E_IO;
    if (memcmp(h, "MMAP", 4) != 0)
        return MM_E_FORMAT;
    mm_header *H = &m->h;
    H->version = h[4];
    H->coord_bits = h[5];
    H->tile_level = h[6];
    H->flags = h[7];
    H->tile_x0 = le32(h + 8);
    H->tile_y0 = le32(h + 12);
    H->tiles_w = le16(h + 16);
    H->tiles_h = le16(h + 18);
    H->max_overhang = h[20];
    H->k_start = h[21];
    H->k_count = h[22];
    H->k_delta = h[23];
    H->k_sag = h[24];
    H->k_prefix = h[25];
    H->name_index_bits = h[26];
    H->off_tile_index = le32(h + 28);
    H->off_names = le32(h + 32);
    H->off_tiles = le32(h + 36);
    H->file_size = le32(h + 40);
    H->n_names = le32(h + 44);
    H->n_pieces = le32(h + 48);
    H->data_timestamp = le32(h + 52);
    H->crc32 = le32(h + 56);
    H->off_extensions = le32(h + 60);
    if (H->version != 1)
        return MM_E_VERSION;
    if (H->flags & 0x0f & ~(MM_FLAG_ONEWAY | MM_FLAG_JUNCTIONS | MM_FLAG_ATTRIBUTES))
        return MM_E_FLAGS;
    if (H->coord_bits < H->tile_level || H->coord_bits > 31 || H->file_size < 64)
        return MM_E_FORMAT;
    if (io->size && H->file_size > io->size)
        return MM_E_FORMAT;                   /* cut short: rd() bounds reads by file_size */
    /* The tile grid lies within the tiles of its level: a tile position times the tile
     * size then stays below 2^coord_bits, and the grid has cells. A name index is read
     * as that many bits into 32. */
    uint32_t level_tiles = (uint32_t)1 << H->tile_level;
    if (H->tile_level < 1 || !H->tiles_w || !H->tiles_h || H->tile_x0 >= level_tiles ||
        H->tiles_w > level_tiles - H->tile_x0 || H->tile_y0 >= level_tiles ||
        H->tiles_h > level_tiles - H->tile_y0 || H->name_index_bits > 31)
        return MM_E_FORMAT;
    if ((int)H->max_overhang > MM_MAX_OVERHANG)
        return MM_E_LIMIT;

    /* region id */
    uint8_t n;
    if (rd_u8(m, 64, &n))
        return MM_E_IO;
    if (n > sizeof(m->region_id) - 1)
        n = sizeof(m->region_id) - 1;
    if (rd(m, 65, m->region_id, n))
        return MM_E_IO;
    m->region_id[n] = 0;

    /* tile index */
    uint32_t cells = (uint32_t)H->tiles_w * H->tiles_h;
    uint32_t nb = (cells + 7) / 8;
    if (rd_u32(m, H->off_tile_index, &m->n_tiles))
        return MM_E_IO;
    m->off_bitmap = H->off_tile_index + 4;
    m->off_rank = m->off_bitmap + nb + ((4u - ((4 + nb) & 3u)) & 3u);
    m->off_offsets = m->off_rank + 4 * ((nb + 63) / 64);
    m->off_extents = (H->flags & MM_FLAG_TILE_EXTENTS) ? m->off_offsets + 4 * (m->n_tiles + 1) : 0;

    /* extension directory: remember the sections this driver reads */
    if ((H->flags & MM_FLAG_EXTENSIONS) && H->off_extensions) {
        uint16_t count;
        if (rd_u16(m, H->off_extensions, &count))
            return MM_E_IO;
        for (uint32_t i = 0; i < count; i++) {
            uint8_t ent[12];
            if (rd(m, H->off_extensions + 4 + 12 * i, ent, 12))
                return MM_E_IO;
            uint32_t base = le32(ent + 4);
            if (!memcmp(ent, "ADDR", 4)) {
                uint8_t ah[14];
                if (rd(m, base, ah, 14))
                    return MM_E_IO;
                m->adr_pos_shift = ah[0];
                m->adr_pc_bits = ah[1];
                if (m->adr_pos_shift > 31 || m->adr_pc_bits > 16)     /* a shift, a 16-bit index */
                    return MM_E_FORMAT;
                memcpy(m->adr_k, ah + 2, 10);
                m->adr_n_postcodes = (uint16_t)(ah[12] | (ah[13] << 8));
                m->adr_postcodes = base + 14;
                uint32_t p = m->adr_postcodes;        /* skip the postcode table */
                for (uint32_t k = 0; k < m->adr_n_postcodes; k++) {
                    uint8_t len;
                    if (rd_u8(m, p, &len))
                        return MM_E_IO;
                    p += 1u + len;
                }
                p += (4u - ((p - base) & 3u)) & 3u;
                uint8_t o[12];
                if (rd(m, p, o, 12))
                    return MM_E_IO;
                uint32_t ti = base + le32(o);
                m->adr_search = base + le32(o + 4);
                m->adr_blobs = base + le32(o + 8);
                m->adr_bitmap = ti + 4;
                m->adr_rank = m->adr_bitmap + nb + ((4u - ((4 + nb) & 3u)) & 3u);
                m->adr_offsets = m->adr_rank + 4 * ((nb + 63) / 64);
            }
            if (!memcmp(ent, "PLAC", 4)) {
                uint8_t ph[16];
                if (rd(m, base, ph, 16))
                    return MM_E_IO;
                m->plc_k = ph[0];
                m->plc_type_bits = ph[1];
                if (m->plc_type_bits > 8)
                    return MM_E_FORMAT;
                uint32_t ti = base + le32(ph + 4);
                m->plc_search = base + le32(ph + 8);
                m->plc_blobs = base + le32(ph + 12);
                m->plc_bitmap = ti + 4;
                m->plc_rank = m->plc_bitmap + nb + ((4u - ((4 + nb) & 3u)) & 3u);
                m->plc_offsets = m->plc_rank + 4 * ((nb + 63) / 64);
            }
            if (!memcmp(ent, "CTRY", 4) && le32(ent + 8) == 2) {
                /* two capital letters; anything else is taken as "the file does not say" */
                uint8_t cc[2];
                if (rd(m, base, cc, 2))
                    return MM_E_IO;
                if (cc[0] >= 'A' && cc[0] <= 'Z' && cc[1] >= 'A' && cc[1] <= 'Z') {
                    m->country[0] = (char)cc[0];
                    m->country[1] = (char)cc[1];
                }
            }
        }
    }

    /* name table: tokens */
    uint32_t pos = H->off_names;
    if (rd_u16(m, pos, &m->n_tokens))
        return MM_E_IO;
    if (m->n_tokens > MM_MAX_TOKENS)
        return MM_E_LIMIT;
    pos += 2;
    m->tok_base = pos;
    for (int i = 0; i < m->n_tokens; i++) {
        uint8_t len;
        if (rd_u8(m, pos, &len))
            return MM_E_IO;
        m->tok_off[i] = (uint16_t)(pos + 1 - m->tok_base);
        pos += 1u + len;
    }
    m->tok_off[m->n_tokens] = (uint16_t)(pos + 1 - m->tok_base);

    /* canonical Huffman table: entries (u16 symbol, u8 length) sorted by symbol */
    if (rd_u16(m, pos, &m->n_syms))
        return MM_E_IO;
    if (m->n_syms > MM_MAX_SYMBOLS)
        return MM_E_LIMIT;
    pos += 2;
    uint32_t table = pos;
    uint8_t buf[60];
    for (int pass = 0; pass < 2; pass++) {
        uint16_t fill[16] = {0};
        for (uint32_t i = 0; i < m->n_syms; i += 20) {
            uint32_t cnt = m->n_syms - i < 20 ? m->n_syms - i : 20;
            if (rd(m, table + 3 * i, buf, 3 * cnt))
                return MM_E_IO;
            for (uint32_t j = 0; j < cnt; j++) {
                uint16_t s = le16(buf + 3 * j);
                uint8_t l = buf[3 * j + 2];
                if (l == 0 || l > 15)
                    return MM_E_FORMAT;
                if (pass == 0)
                    m->hcount[l]++;
                else
                    m->sym[m->hoffset[l] + fill[l]++] = s;
            }
        }
        if (pass == 0) {
            uint16_t code = 0, idx = 0;
            for (int l = 1; l < 16; l++) {
                m->hfirst[l] = code;
                m->hoffset[l] = idx;
                code = (uint16_t)((code + m->hcount[l]) << 1);
                idx = (uint16_t)(idx + m->hcount[l]);
                if (m->hcount[l])
                    m->hmax = (uint8_t)l;
            }
        }
    }
    pos = table + 3u * m->n_syms;
    if (rd_u16(m, pos, &m->block_size) || rd_u32(m, pos + 2, &m->n_blocks))
        return MM_E_IO;
    /* The table of the blocks lies in the file and the blocks hold all labels: whoever
     * walks the n_names labels of the header walks labels that exist. */
    if (m->n_blocks > (H->file_size - pos) / 4 || (uint64_t)m->n_blocks * m->block_size < H->n_names)
        return MM_E_FORMAT;
    m->off_block_offsets = pos + 6;
    m->off_block_data = m->off_block_offsets + 4 * (m->n_blocks + 1);
    return MM_OK;
}

int mm_check_crc(mm_map *m)
{
    uint8_t buf[128];
    uint32_t crc = 0xffffffffu;
    for (uint32_t off = 64; off < m->h.file_size;) {
        uint32_t n = m->h.file_size - off < sizeof(buf) ? m->h.file_size - off : (uint32_t)sizeof(buf);
        if (rd(m, off, buf, n))
            return MM_E_IO;
        for (uint32_t i = 0; i < n; i++) {
            crc ^= buf[i];
            for (int k = 0; k < 8; k++)
                crc = (crc >> 1) ^ (0xedb88320u & -(crc & 1u));
        }
        off += n;
    }
    return (~crc == m->h.crc32) ? MM_OK : MM_E_CRC;
}

const char *mm_class_name(int cls)
{
    static const char *names[MM_CLASS_COUNT] = {
        "motorway", "trunk", "primary", "secondary", "tertiary", "motorway_link", "trunk_link",
        "primary_link", "secondary_link", "tertiary_link", "unclassified", "residential",
        "living_street", "service", "road"};
    return (cls >= 0 && cls < MM_CLASS_COUNT) ? names[cls] : "unknown";
}

/* ================================================================ projection */

void mm_lonlat_to_world(double lon, double lat, uint32_t *wx, uint32_t *wy)
{
    double x = (lon + 180.0) / 360.0 * 4294967296.0;
    double y = (1.0 - asinh(tan(lat * MM_PI / 180.0)) / MM_PI) / 2.0 * 4294967296.0;
    /* written so that a value that is no number (NaN) is caught as well */
    if (!(x >= 0)) x = 0;
    if (x > 4294967295.0) x = 4294967295.0;
    if (!(y >= 0)) y = 0;
    if (y > 4294967295.0) y = 4294967295.0;
    *wx = (uint32_t)x;
    *wy = (uint32_t)y;
}

void mm_world_to_lonlat(uint32_t wx, uint32_t wy, double *lon, double *lat)
{
    *lon = wx / 4294967296.0 * 360.0 - 180.0;
    *lat = atan(sinh(MM_PI * (1.0 - 2.0 * wy / 4294967296.0))) * 180.0 / MM_PI;
}

/* ================================================================ tile index */

static int popcount8(uint8_t v)
{
    int c = 0;
    while (v) {
        v &= (uint8_t)(v - 1);
        c++;
    }
    return c;
}

static int index_rank(mm_map *m, uint32_t off_bitmap, uint32_t off_rank, int32_t tx, int32_t ty,
                      uint32_t *rank);

static int tile_rank(mm_map *m, int32_t tx, int32_t ty, uint32_t *rank)
{
    return index_rank(m, m->off_bitmap, m->off_rank, tx, ty, rank);
}

/* rank of a tile in a tile index (3.2) over the header grid */
static int index_rank(mm_map *m, uint32_t off_bitmap, uint32_t off_rank, int32_t tx, int32_t ty,
                      uint32_t *rank)
{
    int64_t cx = (int64_t)tx - m->h.tile_x0, cy = (int64_t)ty - m->h.tile_y0;
    if (cx < 0 || cy < 0 || cx >= m->h.tiles_w || cy >= m->h.tiles_h)
        return MM_E_NOTILE;
    uint32_t c = (uint32_t)(cy * m->h.tiles_w + cx);
    uint8_t byte;
    if (rd_u8(m, off_bitmap + (c >> 3), &byte))
        return MM_E_IO;
    if (!((byte >> (c & 7)) & 1))
        return MM_E_NOTILE;
    uint32_t k;
    if (rd_u32(m, off_rank + 4 * (c >> 9), &k))
        return MM_E_IO;
    uint32_t b0 = (c >> 9) * 64, b1 = c >> 3;
    uint8_t buf[64];
    if (b1 > b0) {
        if (rd(m, off_bitmap + b0, buf, b1 - b0))
            return MM_E_IO;
        for (uint32_t i = 0; i < b1 - b0; i++)
            k += (uint32_t)popcount8(buf[i]);
    }
    k += (uint32_t)popcount8((uint8_t)(byte & ((1u << (c & 7)) - 1u)));
    *rank = k;
    return MM_OK;
}

int mm_tile_find(mm_map *m, int32_t tx, int32_t ty, uint32_t *offset, uint32_t *size)
{
    uint32_t k;
    int e = tile_rank(m, tx, ty, &k);
    if (e)
        return e;
    uint8_t o[8];
    if (rd(m, m->off_offsets + 4 * k, o, 8))
        return MM_E_IO;
    *offset = m->h.off_tiles + le32(o);
    *size = le32(o + 4) - le32(o);
    return MM_OK;
}

int mm_tile_extent(mm_map *m, int32_t tx, int32_t ty, mm_rect *r)
{
    uint32_t k;
    int e = tile_rank(m, tx, ty, &k);
    if (e)
        return e;
    int shift = m->h.coord_bits - m->h.tile_level;
    int32_t T = (int32_t)1 << shift, ox = tx << shift, oy = ty << shift;
    if (!m->off_extents) {
        int32_t ov = (int32_t)m->h.max_overhang * T;
        r->x0 = ox - ov;
        r->y0 = oy - ov;
        r->x1 = ox + T - 1 + ov;
        r->y1 = oy + T - 1 + ov;
        return MM_OK;
    }
    uint8_t b[4];
    if (rd(m, m->off_extents + 4 * k, b, 4))
        return MM_E_IO;
    /* 1/32 tile steps; T is a power of two >= 32 for every sensible tile level */
    int32_t st = T >> 5;
    r->x0 = ox + (int8_t)b[0] * st;
    r->y0 = oy + (int8_t)b[1] * st;
    r->x1 = ox + (int8_t)b[2] * st;
    r->y1 = oy + (int8_t)b[3] * st;
    return MM_OK;
}

/* ================================================================ names */

static int huff_decode(br_t *b, const mm_map *m)
{
    int code = 0;
    for (int l = 1; l <= m->hmax; l++) {
        code = (code << 1) | (int)br_bit(b);
        int d = code - m->hfirst[l];
        if (d >= 0 && d < m->hcount[l])
            return m->sym[m->hoffset[l] + d];
    }
    b->err = 1;
    return 0;
}

int mm_name(mm_map *m, uint32_t index, char *out, size_t cap)
{
    if (index >= m->h.n_names)
        return MM_E_FORMAT;
    if (cap < 2)
        return MM_E_LIMIT;                    /* as for any name that does not fit */
    uint32_t blk = index / m->block_size;
    uint8_t o[8];
    if (rd(m, m->off_block_offsets + 4 * blk, o, 8))
        return MM_E_IO;
    br_t b;
    br_init(&b, m, m->off_block_data + le32(o), m->off_block_data + le32(o + 4));
    size_t len = 0;
    for (uint32_t i = blk * m->block_size; i <= index; i++) {
        size_t p = (i == blk * m->block_size) ? 0 : br_eg(&b, m->h.k_prefix);
        if (p > len)
            return MM_E_FORMAT;
        len = p;
        for (;;) {
            int s = huff_decode(&b, m);
            if (b.err)
                return MM_E_FORMAT;
            if (s == 0)
                break;
            if (s < 256) {
                if (len + 1 >= cap)
                    return MM_E_LIMIT;
                out[len++] = (char)s;
            } else {
                int t = s - 256;
                if (t >= m->n_tokens)
                    return MM_E_FORMAT;
                uint32_t tl = (uint32_t)(m->tok_off[t + 1] - m->tok_off[t] - 1);
                if (len + tl >= cap)
                    return MM_E_LIMIT;
                if (rd(m, m->tok_base + m->tok_off[t], out + len, tl))
                    return MM_E_IO;
                len += tl;
            }
        }
    }
    out[len] = 0;
    return (int)len;
}

int32_t mm_name_find(mm_map *m, const char *name)
{
    char buf[MM_NAME_MAX];
    if (!m->n_blocks || !m->block_size)
        return -1;
    /* last block whose first label is <= name */
    uint32_t lo = 0, hi = m->n_blocks;
    while (hi - lo > 1) {
        uint32_t mid = (lo + hi) / 2;
        if (mm_name(m, mid * m->block_size, buf, sizeof buf) < 0)
            return -1;
        if (strcmp(buf, name) <= 0)
            lo = mid;
        else
            hi = mid;
    }
    for (uint32_t i = lo * m->block_size; i < (lo + 1) * m->block_size && i < m->h.n_names; i++) {
        if (mm_name(m, i, buf, sizeof buf) < 0)
            return -1;
        int c = strcmp(buf, name);
        if (c == 0)
            return (int32_t)i;
        if (c > 0)
            break;
    }
    return -1;
}

/* ================================================================ place names */

int mm_has_places(const mm_map *m)
{
    return m->plc_blobs != 0;
}

int mm_places_in_tile(mm_map *m, int32_t tx, int32_t ty,
                      void (*cb)(void *user, const mm_place *p), void *user)
{
    if (!m->plc_blobs)
        return MM_E_NOTILE;
    uint32_t k;
    int e = index_rank(m, m->plc_bitmap, m->plc_rank, tx, ty, &k);
    if (e)
        return e;
    uint8_t o[8];
    if (rd(m, m->plc_offsets + 4 * k, o, 8))
        return MM_E_IO;
    br_t b;
    br_init(&b, m, m->plc_blobs + le32(o), m->plc_blobs + le32(o + 4));
    uint32_t n = br_varint(&b);
    int shift = m->h.coord_bits - m->h.tile_level;
    mm_place p;
    pt_box box;
    pt_box_of(&m->h, tx, ty, &box);
    p.x = tx << shift;
    p.y = ty << shift;
    for (uint32_t i = 0; i < n; i++) {
        p.x = add_wrap(p.x, br_seg(&b, m->plc_k));
        p.y = add_wrap(p.y, br_seg(&b, m->plc_k));
        p.type = (uint8_t)br_bits(&b, m->plc_type_bits);
        p.name = br_bits(&b, m->h.name_index_bits);
        if (b.err || !pt_in(&box, p.x, p.y))
            return MM_E_FORMAT;
        cb(user, &p);
    }
    return MM_OK;
}

typedef struct {
    uint32_t name;
    mm_place *out;
    int max, n;
} findctx;

static void find_cb(void *user, const mm_place *p)
{
    findctx *f = (findctx *)user;
    if (p->name != f->name)
        return;
    if (f->n < f->max)
        f->out[f->n] = *p;
    f->n++;
}

int mm_find_places(mm_map *m, const char *name, mm_place *out, int max)
{
    if (!m->plc_blobs)
        return 0;
    int32_t idx = mm_name_find(m, name);
    if (idx < 0)
        return 0;
    /* search list: u32 n, then n x {u32 name index, u32 cell} sorted by name index */
    uint32_t n;
    if (rd_u32(m, m->plc_search, &n))
        return MM_E_IO;
    uint32_t lo = 0, hi = n;
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2, v;
        if (rd_u32(m, m->plc_search + 4 + 8 * mid, &v))
            return MM_E_IO;
        if (v < (uint32_t)idx)
            lo = mid + 1;
        else
            hi = mid;
    }
    findctx f = {(uint32_t)idx, out, max, 0};
    for (; lo < n; lo++) {
        uint8_t rec[8];
        if (rd(m, m->plc_search + 4 + 8 * lo, rec, 8))
            return MM_E_IO;
        if (le32(rec) != (uint32_t)idx)
            break;
        uint32_t cell = le32(rec + 4);
        int e = mm_places_in_tile(m, (int32_t)(m->h.tile_x0 + cell % m->h.tiles_w),
                                  (int32_t)(m->h.tile_y0 + cell / m->h.tiles_w), find_cb, &f);
        if (e && e != MM_E_NOTILE)
            return e;
    }
    return f.n;
}

/* ================================================================ house numbers */

int mm_has_addresses(const mm_map *m)
{
    return m->adr_blobs != 0;
}

int mm_postcode(mm_map *m, uint16_t index, char *out, size_t cap)
{
    if (!cap)
        return MM_E_LIMIT;
    out[0] = 0;
    if (!m->adr_blobs || index >= m->adr_n_postcodes)
        return MM_E_FORMAT;
    uint32_t p = m->adr_postcodes;
    uint8_t len = 0;
    for (uint32_t k = 0;; k++) {
        if (rd_u8(m, p, &len))
            return MM_E_IO;
        if (k == index)
            break;
        p += 1u + len;
    }
    size_t n = len < cap - 1 ? len : cap - 1;
    if (n && rd(m, p + 1, (uint8_t *)out, (uint32_t)n))
        return MM_E_IO;
    out[n] = 0;
    return (int)n;
}

/* an element end on a piece's chord polyline: position relative to the piece's start,
 * distance from there along the chords, sagitta of the element that ends here */
typedef struct {
    float x, y, cum, s;
} addr_pt;

/* one road piece of the tile while its ranges are placed */
typedef struct {
    mm_map *m;
    mm_cache *c;               /* the road tile is read through it (NULL = from storage) */
    int32_t tx, ty;
    br_t b;                    /* address blob bitstream */
    uint32_t left;             /* ranges not read yet */
    uint32_t piece;            /* piece index of the pending range (UINT32_MAX = none) */
    uint32_t prev_piece;
    uint16_t pc;               /* postcode of the previous record */
    int err;
    void (*cb)(void *user, const mm_address *a);
    void *user;
    /* the piece's chord polyline: its start and the first MM_ADDR_POLY - 1 element ends.
     * 'more' = the piece goes on beyond them (see addrseek) */
    int32_t sx, sy;
    uint32_t name;
    uint8_t cls, more;
    int n;
    addr_pt pt[MM_ADDR_POLY];
    /* only numbers that can lie in 'view' are wanted (NULL = all): a piece whose box,
     * arc bulges included, misses it has its ranges read past without placing them */
    const mm_rect *view;
    int32_t bx0, by0, bx1, by1;
    /* pending range header */
    uint8_t side, kind;
    uint32_t first, last, step;
    int32_t s0, s1;
} addrctx;

/* postcode field: bit 1 = same as the previous record, else the index */
static uint16_t addr_postcode(addrctx *a)
{
    if (!br_bit(&a->b))
        a->pc = (uint16_t)br_bits(&a->b, a->m->adr_pc_bits);
    return a->pc;
}

/* read the next range header (up to its postcode); sets a->piece */
static void addr_next_range(addrctx *a)
{
    mm_map *m = a->m;
    if (!a->left) {
        a->piece = UINT32_MAX;
        return;
    }
    a->left--;
    a->prev_piece += br_eg(&a->b, m->adr_k[0]);
    a->piece = a->prev_piece;
    a->side = (uint8_t)br_bit(&a->b);
    a->kind = (uint8_t)br_bits(&a->b, 2);
    a->first = br_eg(&a->b, m->adr_k[1]);
    a->s0 = (int32_t)br_eg(&a->b, m->adr_k[2]);
    if (a->kind == 0) {
        a->step = 0;
        a->last = a->first;
        a->s1 = a->s0;
    } else {
        a->step = a->kind == 1 ? 2 : 1;
        uint32_t more = br_eg(&a->b, m->adr_k[3]);
        if (more >= MM_ADDR_RANGE) {
            /* no street has that many numbers: the data is damaged. Every number would be
             * placed, so this ends the tile like a read past its end. */
            a->b.err = 1;
            a->piece = UINT32_MAX;
            return;
        }
        a->last = a->first + a->step * (more + 1);
        a->s1 = add_wrap(a->s0, br_seg(&a->b, m->adr_k[4]));
    }
    if (a->kind == 3)
        a->err = MM_E_FORMAT;
}

/* The element at distance s of a piece that has more element ends than the polyline holds:
 * found by reading the piece again, with the same arithmetic as ad_element(). Kept are the
 * two ends of one element at a time: a polyline of two points. */
typedef struct {
    uint32_t piece;
    int32_t sx, sy;
    float s;
    addr_pt pt[2];
    uint8_t seen, hit;
} addrseek;

static int as_piece(void *user, const mm_piece *p)
{
    addrseek *k = (addrseek *)user;
    if (p->index != k->piece)
        return 1;
    k->seen = 1;
    return 0;
}

/* the next point of a chord polyline, after 'prev' */
static void addr_step(addr_pt *q, const addr_pt *prev, const mm_element *e, int32_t sx, int32_t sy)
{
    float x = (float)(e->x1 - sx), y = (float)(e->y1 - sy);
    float dx = x - prev->x, dy = y - prev->y;
    q->x = x;
    q->y = y;
    q->s = e->s;
    q->cum = prev->cum + sqrtf(dx * dx + dy * dy);
}

static void as_element(void *user, const mm_piece *p, const mm_element *e)
{
    addrseek *k = (addrseek *)user;
    (void)p;
    if (k->hit)
        return;                               /* s lies on the element kept */
    k->pt[0] = k->pt[1];
    addr_step(&k->pt[1], &k->pt[0], e, k->sx, k->sy);
    k->hit = k->s <= k->pt[1].cum;            /* else: the last element stays, as in place_on() */
}

/* position at distance s (grid units) along a chord polyline of n points that starts at
 * (sx, sy), moved onto the arc of that element (as drawn), with the road direction there */
static void place_on(const addr_pt *p, int n, int32_t sx, int32_t sy, float s, mm_address *out)
{
    int i = 1;
    while (i < n - 1 && s > p[i].cum)
        i++;
    float seg = p[i].cum - p[i - 1].cum;
    float t = seg == 0.0f ? 0.0f : (s - p[i - 1].cum) / seg;
    if (t > 1.0f)
        t = 1.0f;
    float dx = p[i].x - p[i - 1].x, dy = p[i].y - p[i - 1].y;
    float L = sqrtf(dx * dx + dy * dy);
    if (L == 0.0f)
        L = 1.0f;
    /* the arc's offset from its chord, as a parabola: 4 s t (1 - t) along n = (-e.y, e.x) */
    float nx = -dy / L, ny = dx / L, sg = p[i].s;
    float off = 4.0f * sg * t * (1.0f - t), slope = 4.0f * sg * (1.0f - 2.0f * t) / L;
    out->x = sx + (int32_t)lroundf(p[i - 1].x + t * dx + nx * off);
    out->y = sy + (int32_t)lroundf(p[i - 1].y + t * dy + ny * off);
    float tx = dx / L + nx * slope, ty = dy / L + ny * slope, tl = sqrtf(tx * tx + ty * ty);
    out->dir_x = tx / tl;
    out->dir_y = ty / tl;
}

/* the position of a house number at distance s along the current piece; 0 = the piece could
 * not be read again (a->err is set) */
static int addr_place(addrctx *a, float s, mm_address *out)
{
    if (s < 0.0f)
        s = 0.0f;
    if (a->more && s > a->pt[a->n - 1].cum) {
        /* beyond the part that is held: rare (17 pieces in Germany), so the piece is read
         * once more per number rather than held in a larger buffer on every call's stack.
         * Through the cache this is a walk over the tile in RAM: the tile is in it, because
         * this runs inside its visit (unless it was too large for the cache). */
        addrseek k;
        memset(&k, 0, sizeof k);
        k.piece = a->piece;
        k.sx = a->sx;
        k.sy = a->sy;
        k.s = s;
        mm_tile_cb cb = {as_piece, as_element, NULL, &k};
        int e = mm_tile_visit(a->m, a->c, a->tx, a->ty, 255, NULL, &cb);
        if (e || !k.seen) {
            if (!a->err)
                a->err = e ? e : MM_E_FORMAT;
            return 0;
        }
        place_on(k.pt, 2, a->sx, a->sy, s, out);
        return 1;
    }
    place_on(a->pt, a->n, a->sx, a->sy, s, out);
    return 1;
}

static void number_text(char *out, uint32_t n, char letter)
{
    char tmp[12];
    int k = 0;
    do {
        tmp[k++] = (char)('0' + n % 10);
        n /= 10;
    } while (n && k < 11);
    int j = 0;
    while (k && j < MM_ADDR_TEXT - 2)
        out[j++] = tmp[--k];
    if (letter)
        out[j++] = letter;
    out[j] = 0;
}

/* all numbers of the pending range on the current piece; emit = 0 only reads past them */
static void addr_emit_range(addrctx *a, int emit)
{
    mm_map *m = a->m;
    mm_address ad;
    ad.name = a->name;
    ad.cls = a->cls;
    ad.side = (int8_t)a->side;
    ad.postcode = addr_postcode(a);
    float unit = (float)(1u << m->adr_pos_shift);
    float s0 = (float)a->s0 * unit, s1 = (float)a->s1 * unit;
    uint32_t span = a->last - a->first;
    emit = emit && a->n >= 2;
    if (emit) {
        /* counted, not compared with the last number: a range may end at the largest one */
        uint32_t steps = a->step ? span / a->step : 0;
        for (uint32_t i = 0; i <= steps; i++) {
            uint32_t n = a->first + i * a->step;
            float s = span ? s0 + (float)(n - a->first) * (s1 - s0) / (float)span : s0;
            if (addr_place(a, s, &ad)) {
                number_text(ad.number, n, 0);
                a->cb(a->user, &ad);
            }
        }
    }
    /* letter numbers (12a) at the position of their base */
    uint32_t cnt = br_eg(&a->b, m->adr_k[8]), off = 0;
    for (uint32_t k = 0; k < cnt && !a->b.err; k++) {
        off += br_eg(&a->b, m->adr_k[9]);
        char letter = br_bit(&a->b) ? (char)br_bits(&a->b, 8) : (char)('a' + br_bits(&a->b, 5));
        uint32_t base = a->first + off * (a->step ? a->step : 1);
        if (emit) {
            float s = span ? s0 + (float)(base - a->first) * (s1 - s0) / (float)span : s0;
            if (addr_place(a, s, &ad)) {
                number_text(ad.number, base, letter);
                a->cb(a->user, &ad);
            }
        }
    }
}

static int ad_piece(void *user, const mm_piece *p)
{
    addrctx *a = (addrctx *)user;
    /* ranges of pieces the cache did not deliver (outside the view) */
    while (a->view && a->piece < p->index && !a->b.err) {
        addr_emit_range(a, 0);
        addr_next_range(a);
    }
    if (p->index < a->piece)
        return 1;                             /* no ranges on this piece: skip its elements */
    a->sx = a->bx0 = a->bx1 = p->sx;
    a->sy = a->by0 = a->by1 = p->sy;
    a->name = p->name;
    a->cls = p->cls;
    a->more = 0;
    a->n = 1;
    memset(&a->pt[0], 0, sizeof a->pt[0]);
    return 0;
}

static void ad_box(addrctx *a, int32_t x, int32_t y, int32_t pad)
{
    if (x - pad < a->bx0) a->bx0 = x - pad;
    if (x + pad > a->bx1) a->bx1 = x + pad;
    if (y - pad < a->by0) a->by0 = y - pad;
    if (y + pad > a->by1) a->by1 = y + pad;
}

static void ad_element(void *user, const mm_piece *p, const mm_element *e)
{
    addrctx *a = (addrctx *)user;
    (void)p;
    if (a->view) {                            /* the box covers the whole piece */
        int32_t pad = (int32_t)ceilf(fabsf(e->s));    /* an arc stays within |s| of its chord */
        ad_box(a, e->x0, e->y0, pad);
        ad_box(a, e->x1, e->y1, pad);
    }
    if (a->n >= MM_ADDR_POLY) {
        a->more = 1;                          /* the rest is read when a number lies on it */
        return;
    }
    addr_step(&a->pt[a->n], &a->pt[a->n - 1], e, a->sx, a->sy);
    a->n++;
}

static void ad_piece_end(void *user, const mm_piece *p)
{
    addrctx *a = (addrctx *)user;
    const mm_rect *v = a->view;
    int emit = !v || !(a->bx1 < v->x0 || a->bx0 > v->x1 || a->by1 < v->y0 || a->by0 > v->y1);
    while (a->piece == p->index && !a->b.err) {
        addr_emit_range(a, emit);
        addr_next_range(a);
    }
}

static int addr_blob(mm_map *m, int32_t tx, int32_t ty, br_t *b)
{
    if (!m->adr_blobs)
        return MM_E_NOTILE;
    uint32_t k;
    int e = index_rank(m, m->adr_bitmap, m->adr_rank, tx, ty, &k);
    if (e)
        return e;
    uint8_t o[8];
    if (rd(m, m->adr_offsets + 4 * k, o, 8))
        return MM_E_IO;
    br_init(b, m, m->adr_blobs + le32(o), m->adr_blobs + le32(o + 4));
    return MM_OK;
}

/* A text of n bytes that was cut to fit its buffer: its length without a UTF-8 character
 * that the cut left incomplete */
static uint32_t utf8_whole(const char *s, uint32_t n)
{
    uint32_t k = n;
    while (k > 0 && ((uint8_t)s[k - 1] & 0xC0) == 0x80)
        k--;                                  /* the bytes that continue the last character */
    if (k == 0)
        return n;                             /* no first byte: not UTF-8, left as it is */
    uint8_t lead = (uint8_t)s[k - 1];
    uint32_t need = lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3 : lead >= 0xC0 ? 2 : 1;
    return k - 1 + need > n ? k - 1 : n;
}

/* the house numbers of a tile. With 'view' (file units) only those that can lie inside it
 * are placed and reported: at least all of them, possibly a few more from pieces that only
 * come close. The rest of the tile's records is still read, but costs no arithmetic. */
static int addresses_in_tile(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, const mm_rect *view,
                             void (*cb)(void *user, const mm_address *a), void *user)
{
    addrctx a;
    memset(&a, 0, sizeof a);
    int e = addr_blob(m, tx, ty, &a.b);
    if (e)
        return e;
    a.m = m;
    a.c = c;
    a.tx = tx;
    a.ty = ty;
    a.cb = cb;
    a.user = user;
    a.view = view;
    uint32_t nr = br_varint(&a.b), np = br_varint(&a.b);
    a.left = nr;
    addr_next_range(&a);
    if (nr) {
        mm_tile_cb tcb = {ad_piece, ad_element, ad_piece_end, &a};
        e = c ? mm_tile_visit(m, c, tx, ty, 255, view, &tcb) : mm_tile_decode(m, tx, ty, 255, &tcb);
        if (e)
            return e;
        if (view) {
            /* the cache left out the pieces beyond the view: read past their ranges */
            while (a.piece != UINT32_MAX && !a.b.err) {
                addr_emit_range(&a, 0);
                addr_next_range(&a);
            }
        } else if (a.piece != UINT32_MAX) {
            return MM_E_FORMAT;               /* a range refers to a piece the tile lacks */
        }
    }
    /* individual points */
    int shift = m->h.coord_bits - m->h.tile_level;
    mm_address ad;
    ad.x = tx << shift;
    ad.y = ty << shift;
    ad.side = -1;
    ad.cls = 255;
    ad.dir_x = ad.dir_y = 0.0f;
    pt_box box;
    pt_box_of(&m->h, tx, ty, &box);
    for (uint32_t i = 0; i < np && !a.b.err; i++) {
        ad.x = add_wrap(ad.x, br_seg(&a.b, m->adr_k[5]));
        ad.y = add_wrap(ad.y, br_seg(&a.b, m->adr_k[5]));
        if (!pt_in(&box, ad.x, ad.y))
            return MM_E_FORMAT;
        ad.name = br_bit(&a.b) ? br_bits(&a.b, m->h.name_index_bits) : MM_NO_NAME;
        ad.postcode = addr_postcode(&a);
        uint32_t len = br_eg(&a.b, 2), j = 0;
        for (uint32_t k = 0; k < len && !a.b.err; k++) {
            uint32_t ch = br_bits(&a.b, 8);
            if (j < MM_ADDR_TEXT - 1)
                ad.number[j++] = (char)ch;
        }
        if (len > j)
            j = utf8_whole(ad.number, j);     /* cut, but not inside a character */
        ad.number[j] = 0;
        int wanted = !view || (ad.x >= view->x0 && ad.x <= view->x1 && ad.y >= view->y0 && ad.y <= view->y1);
        if (wanted && !a.b.err)
            cb(user, &ad);
    }
    if (a.b.err)
        return MM_E_FORMAT;
    return a.err;
}

int mm_addresses_in_tile(mm_map *m, mm_cache *c, int32_t tx, int32_t ty,
                         void (*cb)(void *user, const mm_address *a), void *user)
{
    return addresses_in_tile(m, c, tx, ty, NULL, cb, user);
}

/* house numbers compare without spaces and ASCII case: "6 A" = "6a" */
static int number_equal(const char *a, const char *b)
{
    for (;;) {
        while (*a == ' ')
            a++;
        while (*b == ' ')
            b++;
        char x = *a, y = *b;
        if (x >= 'A' && x <= 'Z')
            x = (char)(x - 'A' + 'a');
        if (y >= 'A' && y <= 'Z')
            y = (char)(y - 'A' + 'a');
        if (x != y)
            return 0;
        if (!x)
            return 1;
        a++;
        b++;
    }
}

typedef struct {
    uint32_t label;
    const char *number;
    int pc;                    /* postcode index to match, -1 = any */
    void (*cb)(void *user, const mm_address *a);
    void *user;
    int n;
} afind;

static void afind_cb(void *user, const mm_address *ad)
{
    afind *f = (afind *)user;
    if (ad->name != f->label || (f->pc >= 0 && ad->postcode != f->pc))
        return;
    if (f->number && !number_equal(ad->number, f->number))
        return;
    f->n++;
    f->cb(f->user, ad);
}

/* house numbers of label li in every tile the street search index (6.4) lists for it */
static int search_label(mm_map *m, mm_cache *c, uint32_t li, afind *f)
{
    uint32_t nblocks;
    if (rd_u32(m, m->adr_search, &nblocks))
        return MM_E_IO;
    uint32_t b = li / 16;
    if (b >= nblocks)
        return 0;
    uint8_t o[8];
    if (rd(m, m->adr_search + 4 + 4 * b, o, 8))
        return MM_E_IO;
    uint32_t base = m->adr_search + 4 + 4 * (nblocks + 1);
    br_t br;
    br_init(&br, m, base + le32(o), base + le32(o + 4));
    for (uint32_t l = b * 16; l <= li && !br.err; l++) {
        uint32_t cnt = br_eg(&br, m->adr_k[6]);
        uint32_t cell = UINT32_MAX;                   /* one before the grid's first tile */
        for (uint32_t k = 0; k < cnt && !br.err; k++) {
            cell += br_eg(&br, m->adr_k[7]) + 1;
            if (cell >= (uint32_t)m->h.tiles_w * m->h.tiles_h)
                return MM_E_FORMAT;
            if (l != li)
                continue;
            int e = mm_addresses_in_tile(m, c, (int32_t)(m->h.tile_x0 + cell % m->h.tiles_w),
                                         (int32_t)(m->h.tile_y0 + cell / m->h.tiles_w), afind_cb, f);
            if (e && e != MM_E_NOTILE)
                return e;
        }
    }
    return br.err ? MM_E_FORMAT : MM_OK;
}

int mm_search_address(mm_map *m, mm_cache *c, const char *street, const char *number,
                      const char *postcode, void (*cb)(void *user, const mm_address *a), void *user)
{
    if (!m->adr_blobs || !street || !street[0])
        return 0;
    afind f = {0, number && number[0] ? number : NULL, -1, cb, user, 0};
    if (postcode && postcode[0]) {            /* postcode text -> index */
        char buf[32];
        for (uint16_t k = 0; k < m->adr_n_postcodes; k++) {
            if (mm_postcode(m, k, buf, sizeof buf) >= 0 && !strcmp(buf, postcode)) {
                f.pc = k;
                break;
            }
        }
        if (f.pc < 0)
            return 0;
    }
    /* labels "street" and "street\x1fref": first the block where they would start */
    char buf[MM_NAME_MAX];
    size_t sl = strlen(street);
    uint32_t lo = 0, hi = m->n_blocks;
    while (hi - lo > 1) {
        uint32_t mid = (lo + hi) / 2;
        if (mm_name(m, mid * m->block_size, buf, sizeof buf) < 0)
            return MM_E_FORMAT;
        if (strcmp(buf, street) < 0)
            lo = mid;
        else
            hi = mid;
    }
    for (uint32_t i = lo * m->block_size; i < m->h.n_names; i++) {
        if (mm_name(m, i, buf, sizeof buf) < 0)
            return MM_E_FORMAT;
        int c0 = strncmp(buf, street, sl);
        if (c0 > 0)
            break;
        if (c0 < 0 || (buf[sl] != 0 && buf[sl] != 0x1f))
            continue;
        f.label = i;
        int e = search_label(m, c, i, &f);
        if (e)
            return e;
    }
    return f.n;
}

/* ================================================================ tile decoding */

int mm_tile_decode(mm_map *m, int32_t tx, int32_t ty, int max_class, const mm_tile_cb *cb)
{
    uint32_t off, size;
    int e = mm_tile_find(m, tx, ty, &off, &size);
    if (e)
        return e;
    m->tile_decodes++;
    br_t b;
    br_init(&b, m, off, off + size);
    uint32_t nruns = br_varint(&b);
    uint8_t rcls[32];
    uint32_t rcnt[32];
    if (nruns > 32)
        return MM_E_FORMAT;
    for (uint32_t i = 0; i < nruns; i++) {
        rcls[i] = (uint8_t)br_bits(&b, 8);
        rcnt[i] = br_varint(&b);
    }
    if (b.err)
        return MM_E_FORMAT;
    const mm_header *H = &m->h;
    int shift = H->coord_bits - H->tile_level;
    int32_t px = (int32_t)(tx << shift), py = (int32_t)(ty << shift);
    pt_box box;
    pt_box_of(H, tx, ty, &box);
    uint32_t s_max = box.w > box.h ? box.w : box.h;           /* no arc bulges further */
    int has_ow = H->flags & MM_FLAG_ONEWAY;
    int has_j = H->flags & MM_FLAG_JUNCTIONS;
    int has_at = H->flags & MM_FLAG_ATTRIBUTES;
    uint32_t index = 0;
    for (uint32_t r = 0; r < nruns; r++) {
        if (rcls[r] > max_class)
            break;
        for (uint32_t i = 0; i < rcnt[r]; i++, index++) {
            mm_piece p;
            px = add_wrap(px, br_seg(&b, H->k_start));
            py = add_wrap(py, br_seg(&b, H->k_start));
            p.cls = rcls[r];
            p.oneway = has_ow ? (uint8_t)br_bit(&b) : 0;
            p.attr = (has_at && br_bit(&b)) ? (uint8_t)br_bits(&b, MM_ATTR_BITS) : 0;
            p.name = br_bit(&b) ? (int32_t)br_bits(&b, H->name_index_bits) : -1;
            p.n_elements = br_eg(&b, H->k_count) + 1;
            p.sx = px;
            p.sy = py;
            p.index = index;
            if (b.err || !pt_in(&box, px, py))
                return MM_E_FORMAT;
            int skip = cb->piece ? cb->piece(cb->user, &p) : 0;
            int32_t x = px, y = py;
            int32_t pdx = 0, pdy = 0;           /* previous element: chord and sagitta */
            float ps = 0.0f;
            for (uint32_t k = 0; k < p.n_elements; k++) {
                mm_element el;
                if (!br_bit(&b))
                    el.type = 0;
                else if (k == 0)
                    el.type = 1;
                else
                    el.type = br_bit(&b) ? 2 : 1;
                int32_t dx = br_seg(&b, H->k_delta), dy = br_seg(&b, H->k_delta);
                if ((dx == 0 && dy == 0) || b.err)
                    return MM_E_FORMAT;
                float s = 0.0f;
                if (el.type == 1) {
                    uint32_t zs = br_eg(&b, H->k_sag) + 1u;
                    if (zs >> 1 > s_max)
                        return MM_E_FORMAT;
                    s = (float)unzigzag(zs);
                } else if (el.type == 2) {
                    /* tangent arc: needs the direction in which the previous element ends.
                     * Computed only here (rare), not for every element. */
                    float fpx = (float)pdx, fpy = (float)pdy;
                    float pc = sqrtf(fpx * fpx + fpy * fpy);
                    float pex = fpx / pc, pey = fpy / pc, tx_ = pex, ty_ = pey;
                    if (ps != 0.0f) {
                        float u = 2.0f * ps / pc, d = 1.0f + u * u;
                        float ca = (1.0f - u * u) / d, sa = 2.0f * u / d;
                        tx_ = ca * pex + sa * pey;           /* ca*e - sa*n, n = (-ey, ex) */
                        ty_ = ca * pey - sa * pex;
                    }
                    float fdx = (float)dx, fdy = (float)dy;
                    float c = sqrtf(fdx * fdx + fdy * fdy);
                    float ex = fdx / c, ey = fdy / c;
                    float ca = tx_ * ex + ty_ * ey, sa = -tx_ * ey + ty_ * ex;
                    if (1.0f + ca < 1e-6f)
                        return MM_E_FORMAT;
                    s = 0.5f * c * sa / (1.0f + ca);
                    if (!(fabsf(s) <= (float)s_max))
                        return MM_E_FORMAT;
                }
                pdx = dx;
                pdy = dy;
                ps = s;
                el.x0 = x;
                el.y0 = y;
                x = add_wrap(x, dx);
                y = add_wrap(y, dy);
                if (!pt_in(&box, x, y))
                    return MM_E_FORMAT;
                el.x1 = x;
                el.y1 = y;
                el.s = s;
                el.node = (k + 1 == p.n_elements) ? 1 : (has_j ? (uint8_t)br_bit(&b) : 0);
                if (!skip && cb->element)
                    cb->element(cb->user, &p, &el);
            }
            if (b.err)
                return MM_E_FORMAT;
            if (!skip && cb->piece_end)
                cb->piece_end(cb->user, &p);
        }
    }
    return MM_OK;
}

/* ================================================================ tile cache */

/* records in the cache buffer, one piece followed by its elements; coordinates relative to
 * the tile origin (they always fit int16 for the usual tile sizes, else the tile is not cached) */
typedef struct {
    int32_t name;
    int16_t bx0, by0, bx1, by1;    /* bounding box of the piece incl. arc bulges */
    int16_t sx, sy;
    uint16_t nel;
    uint8_t cls, flags;            /* flags: bit 0 one-way, above it mm_piece.attr */
} cpiece;

typedef struct {
    int16_t x, y;
    float s;
    uint8_t type, node, pad[2];
} celem;

typedef char cpiece_size_check[(sizeof(cpiece) % 4 == 0) ? 1 : -1];
typedef char celem_size_check[(sizeof(celem) % 4 == 0) ? 1 : -1];

/* one tile in the cache. The records lie at the end of the cache's part of the buffer,
 * the first one last (CE), in the order of their data in the buffer. */
typedef struct {
    const mm_map *map;
    int32_t tx, ty;
    uint32_t off, len;         /* bytes in the buffer */
    uint32_t stamp;            /* last use */
    int8_t max_class;          /* classes decoded */
    uint8_t kind;              /* 0 = geometry (mm_tile_visit), 1 = road graph (mm_tile_graph) */
} cache_entry;

typedef struct {
    char c;
    cache_entry e;
} cache_entry_align;
#define CACHE_ALIGN ((uint32_t)offsetof(cache_entry_align, e))    /* 4 or 8 */
#define CACHE_ENTRY ((uint32_t)sizeof(cache_entry))
#define CACHE_MAX_SLOTS 32768u               /* a slot holds a record's index + 1 in 16 bits */

/* the end of the records: the end of the cache's part, aligned for them */
static cache_entry *cache_top(const mm_cache *c)
{
    return (cache_entry *)(void *)(c->buf + (c->size & ~(CACHE_ALIGN - 1u)));
}
#define CE(c, k) (cache_top(c) - 1 - (k))

/* bytes of tile data and records that fit below a part of 'size' bytes */
static uint32_t cache_limit(uint32_t size)
{
    return size & ~(CACHE_ALIGN - 1u);
}

void mm_cache_init(mm_cache *c, void *buf, uint32_t size)
{
    memset(c, 0, sizeof(*c));
    uintptr_t p = (uintptr_t)buf, a = (p + CACHE_ALIGN - 1u) & ~(uintptr_t)(CACHE_ALIGN - 1u);
    size = size > (uint32_t)(a - p) ? size - (uint32_t)(a - p) : 0;
    if (size < 64)
        return;                               /* holds nothing: as without a buffer */
    uint32_t slots = 4;                       /* a power of two, one per 64 to 128 bytes */
    while (slots < CACHE_MAX_SLOTS && slots * 2u <= size / 64u)
        slots *= 2u;
    c->slot = (uint16_t *)(void *)a;
    c->slot_mask = (uint16_t)(slots - 1u);
    c->n_max = (uint16_t)(slots / 2u);        /* at most half full: short lookups */
    memset(c->slot, 0, slots * sizeof c->slot[0]);
    c->buf = (uint8_t *)a + slots * sizeof c->slot[0];
    c->size = (size - slots * (uint32_t)sizeof c->slot[0]) & ~3u;   /* loans, taken from its end, are aligned */
}

void mm_cache_clear(mm_cache *c)
{
    c->n = 0;
    c->used = 0;
    if (c->slot)
        memset(c->slot, 0, ((size_t)c->slot_mask + 1) * sizeof c->slot[0]);
}

uint32_t mm_cache_free(const mm_cache *c)
{
    uint32_t taken = c->used + c->n * CACHE_ENTRY, limit = cache_limit(c->size);
    return taken < limit ? limit - taken : 0;
}

/* ---- the table of cached tiles: found through a small hash table (open addressing; at
 * most half full, so a lookup is one or two probes whether the tile is there or not) */
static uint32_t cache_hash(const mm_cache *c, int32_t tx, int32_t ty, int kind)
{
    uint32_t h = (uint32_t)tx * 0x9E3779B1u + (uint32_t)ty * 0x85EBCA6Bu + (uint32_t)kind;
    return (h ^ (h >> 15)) & c->slot_mask;
}

static int cache_find(const mm_cache *c, const mm_map *m, int32_t tx, int32_t ty, int kind)
{
    for (uint32_t i = cache_hash(c, tx, ty, kind);; i = (i + 1) & c->slot_mask) {
        int k = c->slot[i];
        if (!k)
            return -1;
        const cache_entry *e = CE(c, k - 1);
        if (e->tx == tx && e->ty == ty && e->kind == kind && e->map == m)
            return k - 1;
    }
}

static void cache_index(mm_cache *c, int k)
{
    uint32_t i = cache_hash(c, CE(c, k)->tx, CE(c, k)->ty, CE(c, k)->kind);
    while (c->slot[i])
        i = (i + 1) & c->slot_mask;
    c->slot[i] = (uint16_t)(k + 1);
}

/* remove the entries marked with map == NULL: one pass over the buffer closes all gaps (the
 * entries are in the order of their data, and stay so), then the hash table is rebuilt */
static void cache_compact(mm_cache *c)
{
    uint32_t used = 0;
    int n = 0;
    for (int k = 0; k < c->n; k++) {
        cache_entry *e = CE(c, k);
        if (!e->map)
            continue;
        if (e->off != used)
            memmove(c->buf + used, c->buf + e->off, e->len);
        e->off = used;
        used += e->len;
        *CE(c, n) = *e;
        n++;
    }
    c->n = (uint16_t)n;
    c->used = used;
    memset(c->slot, 0, ((size_t)c->slot_mask + 1) * sizeof c->slot[0]);
    for (int k = 0; k < n; k++)
        cache_index(c, k);
}

static void cache_remove(mm_cache *c, int i)
{
    CE(c, i)->map = NULL;
    cache_compact(c);
}

/* drop least recently used tiles until their data and records take at most 'limit' bytes
 * and at most 'keep' tiles are left, or until only tiles held for a frame are left.
 * One pass over the records picks the CACHE_PICK oldest tiles, so that dropping many costs
 * a pass per CACHE_PICK tiles and not one per tile. */
#define CACHE_PICK 16
static void cache_shrink(mm_cache *c, uint32_t limit, int keep)
{
    uint32_t used = c->used + c->n * CACHE_ENTRY;
    int live = c->n;
    while (live && (used > limit || live > keep)) {
        uint16_t old[CACHE_PICK];             /* oldest first */
        int n_old = 0;
        for (int k = 0; k < c->n; k++) {
            const cache_entry *e = CE(c, k);
            if (!e->map || (c->held && e->stamp > c->hold))
                continue;
            int j;
            if (n_old < CACHE_PICK)
                j = n_old++;
            else if (e->stamp < CE(c, old[CACHE_PICK - 1])->stamp)
                j = CACHE_PICK - 1;
            else
                continue;
            for (; j > 0 && CE(c, old[j - 1])->stamp > e->stamp; j--)
                old[j] = old[j - 1];
            old[j] = (uint16_t)k;
        }
        if (!n_old)
            break;
        for (int i = 0; i < n_old && (used > limit || live > keep); i++) {
            CE(c, old[i])->map = NULL;
            used -= CE(c, old[i])->len + CACHE_ENTRY;
            live--;
        }
    }
    if (live != c->n)
        cache_compact(c);
}

/* Is there a record for one more tile? If so, *room is what is left for its data. */
static int cache_room(const mm_cache *c, uint32_t *room)
{
    uint32_t taken = c->used + (c->n + 1u) * CACHE_ENTRY, limit = cache_limit(c->size);
    *room = taken <= limit ? limit - taken : 0;
    return c->n < c->n_max && taken <= limit;
}

/* room for one more tile of 'need' bytes and its record; 0 if there is none: the tile is
 * larger than the cache, or the tiles held for a frame leave too little.
 * Dropping tiles moves all tiles behind them, so a full cache frees more than a small tile
 * asks for: a sixteenth of the buffer and of the tiles it may hold, and the next tiles of
 * that size find room without moving anything (an eighth with mm_cache.bulk). A tile
 * larger than that gets just its room, so that a view keeps every tile it can. */
static int cache_make_room(mm_cache *c, uint32_t need)
{
    uint32_t all = cache_limit(c->size);
    if (all < need + CACHE_ENTRY)
        return 0;
    uint32_t limit = all - need - CACHE_ENTRY;
    int keep = c->n_max - 1;
    if (c->used + c->n * CACHE_ENTRY <= limit && c->n <= keep)
        return 1;
    if (c->bulk && !c->held) {                /* see mm_cache.bulk */
        cache_shrink(c, limit > c->size / 8 ? limit - c->size / 8 : 0, keep - c->n_max / 8);
    } else {
        uint32_t wide = all - c->size / 16;
        cache_shrink(c, wide < limit ? wide : limit, keep - c->n_max / 16);
    }
    return c->used + c->n * CACHE_ENTRY <= limit && c->n <= keep;
}

/* The cache's part of the buffer gets a new size: tiles that no longer fit are dropped, and
 * the records move to its new end. */
static void cache_resize(mm_cache *c, uint32_t size)
{
    if (size < c->size) {
        c->held = 0;                          /* a loan goes before a frame's tiles */
        cache_shrink(c, cache_limit(size), c->n_max);
    }
    if (c->n) {
        const cache_entry *from = cache_top(c) - c->n;
        c->size = size;
        memmove(cache_top(c) - c->n, from, c->n * (size_t)CACHE_ENTRY);
    }
    c->size = size;
}

void *mm_cache_lend(mm_cache *c, uint32_t bytes)
{
    bytes = (bytes + 3u) & ~3u;
    if (!c || !bytes || c->lent || bytes > c->size)
        return NULL;
    cache_resize(c, c->size - bytes);
    c->lent = bytes;
    return c->buf + c->size;
}

void *mm_cache_relend(mm_cache *c, uint32_t bytes)
{
    bytes = (bytes + 3u) & ~3u;
    if (!c || !c->lent || !bytes || bytes > c->size + c->lent)
        return NULL;
    cache_resize(c, c->size + c->lent - bytes);
    c->lent = bytes;
    return c->buf + c->size;
}

void mm_cache_return(mm_cache *c)
{
    if (c) {
        cache_resize(c, c->size + c->lent);
        c->lent = 0;
        c->route = 0;
    }
}

typedef struct {
    uint8_t *base;
    uint32_t cap, need;
    int range;
    int32_t ox, oy;
    cpiece *cur;
} cfill;

static int fits16(int32_t v) { return v >= -32768 && v <= 32767; }

static void fill_box(cfill *f, int32_t x, int32_t y, int32_t pad)
{
    if (!f->cur)
        return;
    int32_t x0 = x - pad, x1 = x + pad, y0 = y - pad, y1 = y + pad;
    if (!fits16(x0) || !fits16(x1) || !fits16(y0) || !fits16(y1)) {
        f->range = 1;
        return;
    }
    if (x0 < f->cur->bx0) f->cur->bx0 = (int16_t)x0;
    if (x1 > f->cur->bx1) f->cur->bx1 = (int16_t)x1;
    if (y0 < f->cur->by0) f->cur->by0 = (int16_t)y0;
    if (y1 > f->cur->by1) f->cur->by1 = (int16_t)y1;
}

static int fill_piece(void *user, const mm_piece *p)
{
    cfill *f = (cfill *)user;
    uint32_t at = f->need;
    f->need += (uint32_t)sizeof(cpiece);
    f->cur = NULL;
    int32_t x = p->sx - f->ox, y = p->sy - f->oy;
    if (!fits16(x) || !fits16(y) || p->n_elements > 65535u) {
        f->range = 1;
        return 0;
    }
    if (f->need <= f->cap) {
        cpiece *c = (cpiece *)(f->base + at);
        c->name = p->name;
        c->sx = c->bx0 = c->bx1 = (int16_t)x;
        c->sy = c->by0 = c->by1 = (int16_t)y;
        c->nel = (uint16_t)p->n_elements;
        c->cls = p->cls;
        c->flags = (uint8_t)((p->oneway & 1u) | (unsigned)p->attr << 1);
        f->cur = c;
    }
    return 0;
}

static void fill_element(void *user, const mm_piece *p, const mm_element *e)
{
    cfill *f = (cfill *)user;
    (void)p;
    uint32_t at = f->need;
    f->need += (uint32_t)sizeof(celem);
    int32_t x = e->x1 - f->ox, y = e->y1 - f->oy;
    if (!fits16(x) || !fits16(y)) {
        f->range = 1;
        return;
    }
    if (f->need <= f->cap && f->cur) {
        celem *c = (celem *)(f->base + at);
        c->x = (int16_t)x;
        c->y = (int16_t)y;
        c->s = e->s;
        c->type = e->type;
        c->node = e->node;
        int32_t pad = (int32_t)ceilf(fabsf(e->s));
        fill_box(f, e->x0 - f->ox, e->y0 - f->oy, pad);
        fill_box(f, x, y, pad);
    } else {
        f->cur = NULL;
    }
}

float mm_element_length(const mm_element *e)
{
    float dx = (float)(e->x1 - e->x0), dy = (float)(e->y1 - e->y0);
    float c = sqrtf(dx * dx + dy * dy);
    if (e->s == 0.0f || c == 0.0f)
        return c;
    float u = 2.0f * fabsf(e->s) / c;
    if (u < 0.25f)
        return c * (1.0f + 0.6667f * u * u);   /* series of a / sin(a), error < 0.1 % */
    float a = 2.0f * atanf(u);                  /* half the central angle */
    return c * a / sinf(a);
}

/* road graph records: piece, then its connection points */
typedef struct {
    int16_t bx0, by0, bx1, by1;    /* bounding box of the connection points */
    int16_t sx, sy;
    uint16_t nn;
    uint8_t cls, flags;            /* as in cpiece */
} gpiece;

typedef struct {
    int16_t x, y;
    uint16_t len2;                 /* road length from the previous point, half units */
} gnode;

typedef char gpiece_size_check[(sizeof(gpiece) == 16) ? 1 : -1];
typedef char gnode_size_check[(sizeof(gnode) == 6) ? 1 : -1];

typedef struct {
    uint8_t *base;
    uint32_t cap, need;
    int range;
    int32_t ox, oy;
    gpiece *cur;
    float acc;
} gfill;

static void gbox(gpiece *g, int16_t x, int16_t y)
{
    if (x < g->bx0) g->bx0 = x;
    if (x > g->bx1) g->bx1 = x;
    if (y < g->by0) g->by0 = y;
    if (y > g->by1) g->by1 = y;
}

static int gfill_piece(void *user, const mm_piece *p)
{
    gfill *f = (gfill *)user;
    uint32_t at = f->need;
    f->need += (uint32_t)sizeof(gpiece);
    f->cur = NULL;
    f->acc = 0.0f;
    int32_t x = p->sx - f->ox, y = p->sy - f->oy;
    if (!fits16(x) || !fits16(y)) {
        f->range = 1;
        return 0;
    }
    if (f->need <= f->cap) {
        gpiece *g = (gpiece *)(void *)(f->base + at);
        g->sx = g->bx0 = g->bx1 = (int16_t)x;
        g->sy = g->by0 = g->by1 = (int16_t)y;
        g->nn = 0;
        g->cls = p->cls;
        g->flags = (uint8_t)((p->oneway & 1u) | (unsigned)p->attr << 1);
        f->cur = g;
    }
    return 0;
}

static void gfill_element(void *user, const mm_piece *p, const mm_element *e)
{
    gfill *f = (gfill *)user;
    (void)p;
    f->acc += mm_element_length(e);
    if (!e->node)
        return;
    uint32_t at = f->need;
    f->need += (uint32_t)sizeof(gnode);
    int32_t x = e->x1 - f->ox, y = e->y1 - f->oy;
    float l2 = f->acc * 2.0f + 0.5f;
    f->acc = 0.0f;
    if (!fits16(x) || !fits16(y) || l2 > 65535.0f) {
        f->range = 1;
        return;
    }
    if (f->need <= f->cap && f->cur) {
        gnode *g = (gnode *)(void *)(f->base + at);
        g->x = (int16_t)x;
        g->y = (int16_t)y;
        g->len2 = (uint16_t)l2;
        f->cur->nn++;
        gbox(f->cur, g->x, g->y);
    } else {
        f->cur = NULL;
    }
}

/* no room for a tile. While a frame holds its tiles, the frame stops storing here: every
 * further tile would be decoded once to learn its size and then again to be drawn. */
static int cache_no_room(mm_cache *c)
{
    if (c->held)
        c->full = 1;
    return MM_E_LIMIT;
}

/* decode a tile into the cache; returns the entry index, or an mm_err */
static int cache_fill(mm_cache *c, mm_map *m, int32_t tx, int32_t ty, int max_class, int kind)
{
    int shift = m->h.coord_bits - m->h.tile_level;
    uint32_t off, size;
    int found = mm_tile_find(m, tx, ty, &off, &size);
    if (found)
        return found;                         /* no such tile: nothing to make room for */
    for (int attempt = 0; attempt < 2; attempt++) {
        if (!cache_make_room(c, 0))           /* a free record */
            return cache_no_room(c);
        uint32_t room;
        int record = cache_room(c, &room);
        cfill f = {c->buf + c->used, room, 0, 0, tx << shift, ty << shift, NULL};
        gfill g = {c->buf + c->used, room, 0, 0, tx << shift, ty << shift, NULL, 0.0f};
        mm_tile_cb cb = {fill_piece, fill_element, NULL, &f};
        mm_tile_cb gcb = {gfill_piece, gfill_element, NULL, &g};
        int e = mm_tile_decode(m, tx, ty, max_class, kind ? &gcb : &cb);
        if (kind) {
            f.need = (g.need + 3u) & ~3u;     /* keep the next entry 4-byte aligned */
            f.range = g.range;
        }
        if (e)
            return e;
        if (f.range)
            return MM_E_LIMIT;                /* coordinates too large for the compact form */
        if (record && f.need <= f.cap) {
            cache_entry *n = CE(c, c->n);
            n->map = m;
            n->tx = tx;
            n->ty = ty;
            n->off = c->used;
            n->len = f.need;
            n->stamp = ++c->clock;
            n->max_class = (int8_t)(max_class > 127 ? 127 : max_class);
            n->kind = (uint8_t)kind;
            c->used += f.need;
            cache_index(c, c->n);
            return c->n++;
        }
        if (!cache_make_room(c, f.need))      /* now its size is known: decode again */
            return cache_no_room(c);          /* larger than the buffer, or than what a frame leaves */
    }
    return MM_E_LIMIT;
}

/* does the cache hold the tile with at least max_class? */
static int cache_has(const mm_cache *c, const mm_map *m, int32_t tx, int32_t ty, int max_class, int kind)
{
    int i = cache_find(c, m, tx, ty, kind);
    return i >= 0 && (CE(c, i)->max_class >= max_class || CE(c, i)->max_class >= MM_ROAD);
}

/* the cache entry of a tile, decoded now if it is not there (or has too few classes):
 * its index, or an mm_err (MM_E_LIMIT: the tile cannot be cached) */
static int cache_get(mm_cache *c, mm_map *m, int32_t tx, int32_t ty, int max_class, int kind)
{
    int i = cache_find(c, m, tx, ty, kind);
    if (i >= 0) {
        cache_entry *e = CE(c, i);
        if (e->max_class >= max_class || e->max_class >= MM_ROAD) {
            e->stamp = ++c->clock;
            c->hits++;
            return i;
        }
        if (c->full)
            return MM_E_LIMIT;
        cache_remove(c, i);                   /* decoded with fewer classes: decode again */
    } else if (c->full) {
        return MM_E_LIMIT;                    /* a frame that stores no more tiles */
    }
    i = cache_fill(c, m, tx, ty, max_class, kind);
    if (i >= 0)
        c->misses++;
    return i;
}

static void cache_replay(const mm_cache *c, const cache_entry *ce, int max_class,
                         const mm_rect *flt, const mm_tile_cb *cb)
{
    const mm_map *m = ce->map;
    int shift = m->h.coord_bits - m->h.tile_level;
    int32_t ox = ce->tx << shift, oy = ce->ty << shift;
    const uint8_t *p = c->buf + ce->off, *end = p + ce->len;
    uint32_t index = 0;
    while (p < end) {
        const cpiece *cp = (const cpiece *)(const void *)p;
        const celem *el = (const celem *)(const void *)(p + sizeof(cpiece));
        p += sizeof(cpiece) + (size_t)cp->nel * sizeof(celem);
        uint32_t idx = index++;
        if (cp->cls > max_class)
            break;                            /* pieces are stored by class */
        if (flt && (ox + cp->bx1 < flt->x0 || ox + cp->bx0 > flt->x1 || oy + cp->by1 < flt->y0 ||
                    oy + cp->by0 > flt->y1))
            continue;
        mm_piece pc;
        pc.cls = cp->cls;
        pc.oneway = cp->flags & 1u;
        pc.attr = cp->flags >> 1;
        pc.name = cp->name;
        pc.sx = ox + cp->sx;
        pc.sy = oy + cp->sy;
        pc.n_elements = cp->nel;
        pc.index = idx;
        int skip = cb->piece ? cb->piece(cb->user, &pc) : 0;
        if (skip)
            continue;
        int32_t x = pc.sx, y = pc.sy;
        for (uint32_t k = 0; k < cp->nel; k++) {
            mm_element e;
            e.type = el[k].type;
            e.x0 = x;
            e.y0 = y;
            e.x1 = x = ox + el[k].x;
            e.y1 = y = oy + el[k].y;
            e.s = el[k].s;
            e.node = el[k].node;
            if (cb->element)
                cb->element(cb->user, &pc, &e);
        }
        if (cb->piece_end)
            cb->piece_end(cb->user, &pc);
    }
}

int mm_tile_visit(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, int max_class,
                  const mm_rect *filter, const mm_tile_cb *cb)
{
    if (!c || !c->buf || !c->size)
        return mm_tile_decode(m, tx, ty, max_class, cb);
    int r = cache_get(c, m, tx, ty, max_class, 0);
    if (r >= 0) {
        cache_replay(c, CE(c, r), max_class, filter, cb);
        return MM_OK;
    }
    if (r == MM_E_LIMIT) {
        r = mm_tile_decode(m, tx, ty, max_class, cb);
        if (r == MM_OK)
            c->fallbacks++;
    }
    return r;                                 /* MM_E_NOTILE or a real error */
}

/* graph form: replay from the cache, or decode directly */
typedef struct {
    const mm_graph_cb *cb;
    float acc;
    int skip;
} gdirect;

static int gd_piece(void *user, const mm_piece *p)
{
    gdirect *g = (gdirect *)user;
    g->acc = 0.0f;
    g->skip = g->cb->piece ? g->cb->piece(g->cb->user, p->cls, p->oneway, p->attr, p->sx, p->sy) : 0;
    return g->skip;
}

static void gd_element(void *user, const mm_piece *p, const mm_element *e)
{
    gdirect *g = (gdirect *)user;
    (void)p;
    g->acc += mm_element_length(e);
    if (e->node) {
        /* same rounding as the cached form, so both give the same results */
        float l2 = (float)(uint32_t)(g->acc * 2.0f + 0.5f);
        if (g->cb->node)
            g->cb->node(g->cb->user, e->x1, e->y1, 0.5f * l2);
        g->acc = 0.0f;
    }
}

static void graph_replay(const mm_cache *c, const cache_entry *ce, int max_class,
                         const mm_rect *flt, const mm_graph_cb *cb)
{
    const mm_map *m = ce->map;
    int shift = m->h.coord_bits - m->h.tile_level;
    int32_t ox = ce->tx << shift, oy = ce->ty << shift;
    const uint8_t *p = c->buf + ce->off, *end = p + ce->len;
    while (p + sizeof(gpiece) <= end) {
        const gpiece *gp = (const gpiece *)(const void *)p;
        const gnode *gn = (const gnode *)(const void *)(p + sizeof(gpiece));
        p += sizeof(gpiece) + (size_t)gp->nn * sizeof(gnode);
        if (gp->cls > max_class)
            break;
        if (flt && (ox + gp->bx1 < flt->x0 || ox + gp->bx0 > flt->x1 || oy + gp->by1 < flt->y0 ||
                    oy + gp->by0 > flt->y1))
            continue;
        if (cb->piece && cb->piece(cb->user, gp->cls, gp->flags & 1u, gp->flags >> 1, ox + gp->sx, oy + gp->sy))
            continue;
        if (cb->node)
            for (uint32_t k = 0; k < gp->nn; k++)
                cb->node(cb->user, ox + gn[k].x, oy + gn[k].y, 0.5f * (float)gn[k].len2);
    }
}

int mm_cache_has_graph(const mm_cache *c, const mm_map *m, int32_t tx, int32_t ty, int max_class)
{
    if (!c || !c->buf)
        return 0;
    return cache_has(c, m, tx, ty, max_class, 1);
}

int mm_tile_graph(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, int max_class,
                  const mm_rect *filter, const mm_graph_cb *cb)
{
    gdirect gd = {cb, 0.0f, 0};
    mm_tile_cb dcb = {gd_piece, gd_element, NULL, &gd};
    if (!c || !c->buf || !c->size)
        return mm_tile_decode(m, tx, ty, max_class, &dcb);
    int r = cache_get(c, m, tx, ty, max_class, 1);
    if (r >= 0) {
        graph_replay(c, CE(c, r), max_class, filter, cb);
        return MM_OK;
    }
    if (r == MM_E_LIMIT) {
        r = mm_tile_decode(m, tx, ty, max_class, &dcb);
        if (r == MM_OK)
            c->fallbacks++;
    }
    return r;
}

/* ================================================================ arcs */

static void flat_rec(float px, float py, float qx, float qy, float s, float err, int depth,
                     void (*pt)(void *, float, float), void *user)
{
    if (fabsf(s) <= err || depth >= 12) {
        pt(user, qx, qy);
        return;
    }
    float dx = qx - px, dy = qy - py;
    float c = sqrtf(dx * dx + dy * dy);
    if (c <= 0.0f) {
        pt(user, qx, qy);
        return;
    }
    float nx = -dy / c, ny = dx / c;
    float ax = 0.5f * (px + qx) + s * nx, ay = 0.5f * (py + qy) + s * ny;
    float u = 2.0f * s / c;
    float up = u / (1.0f + sqrtf(1.0f + u * u));
    float h = sqrtf((ax - px) * (ax - px) + (ay - py) * (ay - py));
    float sp = 0.5f * up * h;
    flat_rec(px, py, ax, ay, sp, err, depth + 1, pt, user);
    flat_rec(ax, ay, qx, qy, sp, err, depth + 1, pt, user);
}

void mm_arc_flatten(float dx, float dy, float s, float max_err,
                    void (*pt)(void *user, float x, float y), void *user)
{
    flat_rec(0.0f, 0.0f, dx, dy, s, max_err > 0 ? max_err : 0.5f, 0, pt, user);
}

/* ================================================================ nearest road */

#define SNAP_MAX_RADIUS 1048576.0f

typedef struct {
    mm_road_pt *s;             /* the best point so far */
    mm_map *m;
    int32_t tx, ty;            /* the tile being read */
    int32_t px, py;            /* the wanted position */
    int32_t lim;               /* an element further away than this in x or in y is outside the
                                * radius or cannot be nearer than the best so far */
    float ux, uy, c2;          /* direction of travel (unit vector), squared cosine limit */
    uint16_t classes;
    uint8_t dir;               /* 1 = test the direction of travel */
    uint8_t found;
    /* the piece being walked */
    uint32_t piece, k;
    int32_t name;
    uint8_t cls, oneway, attr;
} snapctx;

static int sn_piece(void *user, const mm_piece *p)
{
    snapctx *c = (snapctx *)user;
    c->piece = p->index;
    c->cls = p->cls;
    c->oneway = p->oneway;
    c->attr = p->attr;
    c->name = p->name;
    c->k = 0;
    /* nonzero = skip the piece: its class is not wanted */
    return p->cls > 15 || !((c->classes >> p->cls) & 1u);
}

/* one straight stretch A->B of the road, relative to the wanted position; it covers the
 * fractions t0..t1 of its element */
static void sn_try(snapctx *c, float ax, float ay, float bx, float by, float t0, float t1)
{
    float dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    float t = l2 > 0.0f ? -(ax * dx + ay * dy) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    float qx = ax + t * dx, qy = ay + t * dy, d2 = qx * qx + qy * qy;
    mm_road_pt *s = c->s;
    if (c->found && !(d2 < s->d2))
        return;
    int8_t along = 0;
    if (c->dir) {
        float dot = dx * c->ux + dy * c->uy;
        if (l2 <= 0.0f || !(dot * dot >= c->c2 * l2))
            return;                           /* runs across the direction of travel */
        if (dot < 0.0f && c->oneway)
            return;                           /* one-way, and travel is against it */
        along = dot < 0.0f ? -1 : 1;
    }
    c->found = 1;
    s->d2 = d2;
    s->map = c->m;
    s->tx = c->tx;
    s->ty = c->ty;
    s->piece = c->piece;
    s->cls = c->cls;
    s->oneway = c->oneway;
    s->attr = c->attr;
    s->name = c->name;
    s->element = c->k;
    s->t = t0 + t * (t1 - t0);
    s->x = c->px + (int32_t)lroundf(qx);
    s->y = c->py + (int32_t)lroundf(qy);
    s->along = along;
    s->dir_x = dx;                            /* made a unit vector at the end */
    s->dir_y = dy;
    /* from here on only nearer points count; two units of margin cover the rounding */
    float d = sqrtf(d2);
    if (d < (float)c->lim)
        c->lim = (int32_t)d + 2 < c->lim ? (int32_t)d + 2 : c->lim;
}

typedef struct { snapctx *c; float ox, oy, lx, ly, step; int i; } sn_flat;

static void sn_count_pt(void *user, float x, float y)
{
    (void)x; (void)y;
    (*(int *)user)++;
}

static void sn_flat_pt(void *user, float x, float y)
{
    sn_flat *a = (sn_flat *)user;         /* x, y relative to the element start */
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
    /* whole numbers first: the box around the element, grown by the bulge of an arc. Most
     * elements of a tile end here. */
    int32_t x0 = e->x0, x1 = e->x1, y0 = e->y0, y1 = e->y1, v;
    if (x0 > x1) { v = x0; x0 = x1; x1 = v; }
    if (y0 > y1) { v = y0; y0 = y1; y1 = v; }
    int32_t lim = c->lim;
    if (e->type) {
        float bulge = fabsf(e->s);
        lim += bulge < SNAP_MAX_RADIUS ? (int32_t)bulge + 1 : (int32_t)SNAP_MAX_RADIUS;
    }
    if (x0 - c->px > lim || c->px - x1 > lim || y0 - c->py > lim || c->py - y1 > lim) {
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
        mm_arc_flatten(dx, dy, e->s, 0.5f, sn_count_pt, &n);
        sn_flat a = {c, ax, ay, ax, ay, 1.0f / (float)(n ? n : 1), 0};
        mm_arc_flatten(dx, dy, e->s, 0.5f, sn_flat_pt, &a);
    }
    c->k++;
}

/* second pass over the chosen piece: the connection points around the point */
typedef struct {
    mm_road_pt *s;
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
    mm_road_pt *s = c->s;
    float L = mm_element_length(e);
    if (c->k == s->element) {
        s->ax = c->lx;
        s->ay = c->ly;
        s->la = c->acc + s->t * L;
        c->acc = (1.0f - s->t) * L;
    } else {
        c->acc += L;
    }
    if (e->node) {
        if (c->k >= s->element) {
            s->bx = e->x1;
            s->by = e->y1;
            s->lb = c->acc;
            c->done = 1;
        }
        c->lx = e->x1;
        c->ly = e->y1;
        if (c->k < s->element)
            c->acc = 0.0f;
    }
    c->k++;
}

int mm_snap(mm_map *const *maps, int n_maps, int32_t x, int32_t y, float radius,
            const mm_snap_opts *opt, mm_cache *cache, mm_road_pt *s)
{
    memset(s, 0, sizeof(*s));
    if (n_maps < 1)
        return MM_E_FORMAT;
    for (int i = 1; i < n_maps; i++)
        if (maps[i]->h.coord_bits != maps[0]->h.coord_bits)
            return MM_E_FORMAT;
    if (!(radius >= 0.0f))
        radius = 0.0f;
    if (radius > SNAP_MAX_RADIUS)
        return MM_E_LIMIT;
    int32_t R = (int32_t)radius + 1;
    mm_rect q = {x - R, y - R, x + R, y + R};
    snapctx c;
    memset(&c, 0, sizeof c);
    c.s = s;
    c.px = x;
    c.py = y;
    c.lim = R;
    c.classes = opt && opt->classes ? opt->classes : 0xFFFFu;
    if (opt && (opt->dir_x != 0.0f || opt->dir_y != 0.0f)) {
        float l = sqrtf(opt->dir_x * opt->dir_x + opt->dir_y * opt->dir_y);
        float cs = opt->dir_cos > 0.0f ? (opt->dir_cos < 1.0f ? opt->dir_cos : 1.0f) : 0.7071f;
        c.ux = opt->dir_x / l;
        c.uy = opt->dir_y / l;
        c.c2 = cs * cs;
        c.dir = 1;
    }
    mm_tile_cb cb = {sn_piece, sn_element, NULL, &c};
    /* every tile of every map whose roads can reach the square around the position */
    for (int mi = 0; mi < n_maps; mi++) {
        mm_map *m = maps[mi];
        int sh = m->h.coord_bits - m->h.tile_level, ov = m->h.max_overhang;
        int32_t tx0 = (q.x0 >> sh) - ov, tx1 = (q.x1 >> sh) + ov;
        int32_t ty0 = (q.y0 >> sh) - ov, ty1 = (q.y1 >> sh) + ov;
        for (int32_t ty = ty0; ty <= ty1; ty++)
            for (int32_t tx = tx0; tx <= tx1; tx++) {
                mm_rect ext;
                int ee = mm_tile_extent(m, tx, ty, &ext);
                if (ee == MM_E_NOTILE)
                    continue;
                if (ee)
                    return ee;                /* not read: the nearest road may be in it */
                if (ext.x1 < q.x0 || ext.x0 > q.x1 || ext.y1 < q.y0 || ext.y0 > q.y1)
                    continue;
                c.m = m;
                c.tx = tx;
                c.ty = ty;
                int e = mm_tile_visit(m, cache, tx, ty, 255, &q, &cb);
                if (e && e != MM_E_NOTILE)
                    return e;
            }
    }
    if (!c.found || s->d2 > radius * radius)
        return MM_E_NOROAD;
    float l = sqrtf(s->dir_x * s->dir_x + s->dir_y * s->dir_y);
    if (l > 0.0f) {
        s->dir_x /= l;
        s->dir_y /= l;
    }
    spanctx sp = {s, 0, 0, 0, 0, 0, 0.0f};
    mm_tile_cb scb = {sp_piece, sp_element, NULL, &sp};
    int e = mm_tile_visit(s->map, cache, s->tx, s->ty, 255, NULL, &scb);
    return e ? e : (sp.done ? MM_OK : MM_E_FORMAT);
}

/* ================================================================ rendering */

float mm_view_mpp(const mm_view *v)
{
    float zoom = v->zoom;                     /* within the range, also if it is no number */
    if (!(zoom >= MM_ZOOM_MIN))
        zoom = MM_ZOOM_MIN;
    if (zoom > MM_ZOOM_MAX)
        zoom = MM_ZOOM_MAX;
    return (float)(EARTH_M * cos(v->lat * MM_PI / 180.0) / (256.0 * pow(2.0, zoom)));
}

int mm_auto_max_class(float mpp)
{
    if (mpp > 60) return MM_SECONDARY - 1;      /* motorway..primary */
    if (mpp > 25) return MM_TERTIARY;
    if (mpp > 10) return MM_UNCLASSIFIED;
    if (mpp > 4) return MM_LIVING_STREET;
    return MM_ROAD;
}

static const float base_width[MM_CLASS_COUNT] = {10, 9, 8, 8, 7, 5, 5, 5, 5, 5, 6, 6, 5, 3.5f, 5};

/* draw order: minor roads first, motorways last */
static const uint8_t group_lo[] = {10, 5, 4, 3, 2, 1, 0};
static const uint8_t group_hi[] = {14, 9, 4, 3, 2, 1, 0};
#define N_GROUPS 7

typedef struct {
    mm_map *m;
    const mm_draw *d;
    mm_render_mem *mem;
    mm_render_stats *st;
    uint32_t cx, cy;           /* view centre, 2^32 world */
    float scale;               /* pixels per 2^32 world unit */
    float fscale;              /* pixels per file unit */
    float hw, hh;
    int shift;                 /* 32 - coord_bits */
    float wfac, mpp;
    int pass, lo, hi, labels;
    /* draw passes: screen coordinates as integers in 1/256 pixel, so that a point costs two
     * integer multiplications and no floating point (most small MCUs have no FPU) */
    int32_t iscale;            /* sub-pixel units per 2^32 world unit, as iscale / 2^ishift */
    int ishift;
    int32_t icx, icy;          /* screen centre */
    int32_t ixmax, iymax;      /* right and bottom edge, 2 pixels outside the screen */
    int32_t ix, iy;            /* current point */
    mm_style style;
    int draw;
    /* label pass: screen coordinates as floats, the longest straight segment of the piece */
    float lastx, lasty;
    float best_len, bx0, by0, bx1, by1;
} rctx;

static void screen_of(const rctx *r, int32_t x, int32_t y, float *sx, float *sy)
{
    int32_t dx = (int32_t)(((uint32_t)x << r->shift) - r->cx);
    int32_t dy = (int32_t)(((uint32_t)y << r->shift) - r->cy);
    *sx = (float)dx * r->scale + r->hw;
    *sy = (float)dy * r->scale + r->hh;
}

#define SUBPX 256                      /* sub-pixel units per pixel */
#define SUBPX_SHIFT 8
#define SUBPX_LIMIT (1 << 29)          /* coordinates are clamped to +-2 million pixels: only
                                        * points far off the screen, and no road element is
                                        * long enough to reach the screen from there */

/* pixels -> sub-pixel units, clamped */
static int32_t to_subpx(float v)
{
    v *= (float)SUBPX;
    if (!(v < (float)SUBPX_LIMIT))            /* (also not a number) */
        return SUBPX_LIMIT;
    if (v < -(float)SUBPX_LIMIT)
        return -SUBPX_LIMIT;
    return (int32_t)lrintf(v);
}

/* screen_of in sub-pixel units */
static void screen_subpx(const rctx *r, int32_t x, int32_t y, int32_t *sx, int32_t *sy)
{
    int32_t dx = (int32_t)(((uint32_t)x << r->shift) - r->cx);
    int32_t dy = (int32_t)(((uint32_t)y << r->shift) - r->cy);
    int64_t half = (int64_t)1 << (r->ishift - 1);
    int64_t px = (((int64_t)dx * r->iscale + half) >> r->ishift) + r->icx;
    int64_t py = (((int64_t)dy * r->iscale + half) >> r->ishift) + r->icy;
    *sx = px < -SUBPX_LIMIT ? -SUBPX_LIMIT : (px > SUBPX_LIMIT ? SUBPX_LIMIT : (int32_t)px);
    *sy = py < -SUBPX_LIMIT ? -SUBPX_LIMIT : (py > SUBPX_LIMIT ? SUBPX_LIMIT : (int32_t)py);
}

static int clip(float *x0, float *y0, float *x1, float *y1, float xmax, float ymax)
{
    float t0 = 0.0f, t1 = 1.0f, dx = *x1 - *x0, dy = *y1 - *y0;
    float p[4] = {-dx, dx, -dy, dy};
    float q[4] = {*x0 + 2.0f, xmax + 2.0f - *x0, *y0 + 2.0f, ymax + 2.0f - *y0};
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

/* label pass: the next point of the piece; remembers its longest straight segment */
static void label_to(rctx *r, float x, float y)
{
    float x0 = r->lastx, y0 = r->lasty;
    r->lastx = x;
    r->lasty = y;
    float L = (x - x0) * (x - x0) + (y - y0) * (y - y0);
    if (L > r->best_len) {
        r->best_len = L;
        r->bx0 = x0; r->by0 = y0; r->bx1 = x; r->by1 = y;
    }
}

/* draw pass: a line from the current point to (x, y), sub-pixel units */
static void draw_to(rctx *r, int32_t x, int32_t y)
{
    int32_t x0 = r->ix, y0 = r->iy, lo = -2 * SUBPX, xmax = r->ixmax, ymax = r->iymax;
    r->ix = x;
    r->iy = y;
    if (!r->draw)
        return;
    if ((x0 < lo && x < lo) || (x0 > xmax && x > xmax) || (y0 < lo && y < lo) || (y0 > ymax && y > ymax))
        return;                               /* both ends beyond the same edge */
    if (x0 < lo || x < lo || x0 > xmax || x > xmax || y0 < lo || y < lo || y0 > ymax || y > ymax) {
        /* crosses an edge of the screen (few segments do): cut it there */
        float fx0 = (float)x0 / SUBPX, fy0 = (float)y0 / SUBPX, fx1 = (float)x / SUBPX, fy1 = (float)y / SUBPX;
        if (!clip(&fx0, &fy0, &fx1, &fy1, 2.0f * r->hw, 2.0f * r->hh))
            return;
        r->d->line(r->d->user, (int16_t)lrintf(fx0), (int16_t)lrintf(fy0), (int16_t)lrintf(fx1),
                   (int16_t)lrintf(fy1), &r->style);
    } else {
        r->d->line(r->d->user, (int16_t)((x0 + SUBPX / 2) >> SUBPX_SHIFT), (int16_t)((y0 + SUBPX / 2) >> SUBPX_SHIFT),
                   (int16_t)((x + SUBPX / 2) >> SUBPX_SHIFT), (int16_t)((y + SUBPX / 2) >> SUBPX_SHIFT), &r->style);
    }
    r->st->lines++;
}

typedef struct {
    rctx *r;
    float ox, oy;              /* screen position of the arc start, pixels */
} arcpt;

static void arc_point(void *user, float x, float y)
{
    arcpt *a = (arcpt *)user;
    rctx *r = a->r;
    float sx = a->ox + x * r->fscale, sy = a->oy + y * r->fscale;
    if (r->labels)
        label_to(r, sx, sy);
    else
        draw_to(r, to_subpx(sx), to_subpx(sy));
}

static int r_piece(void *user, const mm_piece *p)
{
    rctx *r = (rctx *)user;
    if (p->cls < r->lo || p->cls > r->hi)
        return 1;
    if (r->labels) {
        if (p->name < 0)
            return 1;
        r->best_len = 0.0f;
    } else {
        float w = base_width[p->cls < MM_CLASS_COUNT ? p->cls : MM_ROAD] * r->wfac;
        if (w < 1.0f)
            w = 1.0f;
        int wide = w >= 2.5f;
        r->style.cls = p->cls;
        if (r->pass == MM_PASS_CASING) {
            r->draw = wide;
            r->style.pass = MM_PASS_CASING;
            r->style.width = w + 2.0f;
        } else {
            r->draw = 1;
            r->style.pass = wide ? MM_PASS_FILL : MM_PASS_THIN;
            r->style.width = w;
        }
        if (!r->draw)
            return 1;
        r->st->pieces++;
    }
    if (r->labels)
        screen_of(r, p->sx, p->sy, &r->lastx, &r->lasty);
    else
        screen_subpx(r, p->sx, p->sy, &r->ix, &r->iy);
    return 0;
}

static void r_element(void *user, const mm_piece *p, const mm_element *e)
{
    rctx *r = (rctx *)user;
    (void)p;
    /* An arc stays within its chord's box grown by |s|: arcs that cannot reach the screen
     * are skipped (labels need the true geometry only for visible roads too). */
    if (r->labels) {
        if (e->s == 0.0f) {
            float x, y;
            screen_of(r, e->x1, e->y1, &x, &y);
            label_to(r, x, y);
            return;
        }
        arcpt a = {r, 0, 0};
        float qx, qy;
        screen_of(r, e->x0, e->y0, &a.ox, &a.oy);
        screen_of(r, e->x1, e->y1, &qx, &qy);
        float pad = fabsf(e->s) * r->fscale + 4.0f;
        if ((a.ox < qx ? qx : a.ox) + pad < 0.0f || (a.ox < qx ? a.ox : qx) - pad > 2.0f * r->hw ||
            (a.oy < qy ? qy : a.oy) + pad < 0.0f || (a.oy < qy ? a.oy : qy) - pad > 2.0f * r->hh) {
            r->lastx = qx;
            r->lasty = qy;
            return;
        }
        mm_arc_flatten((float)(e->x1 - e->x0), (float)(e->y1 - e->y0), e->s, 0.5f / r->fscale,
                       arc_point, &a);
        return;
    }
    int32_t x, y;
    screen_subpx(r, e->x1, e->y1, &x, &y);
    if (e->s == 0.0f) {
        draw_to(r, x, y);
        return;
    }
    int32_t pad = to_subpx(fabsf(e->s) * r->fscale + 4.0f);
    if ((r->ix < x ? x : r->ix) + pad < 0 || (r->ix < x ? r->ix : x) - pad > 2 * r->icx ||
        (r->iy < y ? y : r->iy) + pad < 0 || (r->iy < y ? r->iy : y) - pad > 2 * r->icy) {
        r->ix = x;
        r->iy = y;
        return;
    }
    /* flattened in floating point, from the current point; each point goes through draw_to */
    arcpt a = {r, (float)r->ix / SUBPX, (float)r->iy / SUBPX};
    mm_arc_flatten((float)(e->x1 - e->x0), (float)(e->y1 - e->y0), e->s, 0.5f / r->fscale, arc_point, &a);
}

static int boxes_overlap(const int16_t *a, const int16_t *b)
{
    return !(a[2] < b[0] || a[0] > b[2] || a[3] < b[1] || a[1] > b[3]);
}

static void r_piece_end(void *user, const mm_piece *p)
{
    rctx *r = (rctx *)user;
    if (!r->labels || r->best_len <= 0.0f)
        return;
    mm_render_mem *mem = r->mem;
    if (mem->n >= MM_MAX_LABELS)
        return;
    /* the tests that need no text first: decoding a name costs far more than all of them,
     * and most pieces fail one (off screen, too short for any label, name already shown) */
    float cw = r->d->char_w ? r->d->char_w : 6, ch = r->d->char_h ? r->d->char_h : 10;
    float seg = sqrtf(r->best_len);
    if (seg < cw + 8.0f)
        return;                               /* shorter than a label of one character */
    float mx = 0.5f * (r->bx0 + r->bx1), my = 0.5f * (r->by0 + r->by1);
    if (mx < 0 || my < 0 || mx > 2 * r->hw || my > 2 * r->hh)
        return;
    for (int i = 0; i < mem->n; i++) {
        float ddx = mem->pos[i][0] - mx, ddy = mem->pos[i][1] - my;
        if (mem->name[i] == p->name && ddx * ddx + ddy * ddy < 260.0f * 260.0f)
            return;
    }
    char name[MM_NAME_MAX];
    int n = mm_name(r->m, (uint32_t)p->name, name, sizeof(name));
    if (n <= 0)
        return;
    char *text = name;
    char *sep = strchr(name, 0x1f);
    if (sep == name)
        text = name + 1;                      /* only a ref */
    else if (sep)
        *sep = 0;
    int chars = 0;
    for (const char *c = text; *c; c++)
        chars += ((*c & 0xc0) != 0x80);       /* count UTF-8 characters */
    float tw = (float)chars * cw + 8.0f;
    if (chars == 0 || seg < tw)
        return;
    float ang = atan2f(-(r->by1 - r->by0), r->bx1 - r->bx0) * (float)(180.0 / MM_PI);
    if (ang > 90.0f) ang -= 180.0f;
    else if (ang < -90.0f) ang += 180.0f;
    float ca = fabsf(cosf(ang * (float)(MM_PI / 180.0))), sa = fabsf(sinf(ang * (float)(MM_PI / 180.0)));
    float bw = 0.5f * (tw * ca + ch * sa), bh = 0.5f * (tw * sa + ch * ca);
    int16_t box[4] = {(int16_t)(mx - bw), (int16_t)(my - bh), (int16_t)(mx + bw), (int16_t)(my + bh)};
    for (int i = 0; i < mem->n; i++)
        if (boxes_overlap(box, mem->box[i]))
            return;
    memcpy(mem->box[mem->n], box, sizeof(box));
    mem->name[mem->n] = p->name;
    mem->pos[mem->n][0] = (int16_t)mx;
    mem->pos[mem->n][1] = (int16_t)my;
    mem->n++;
    mm_style st = {p->cls, MM_PASS_FILL, 0};
    r->d->text(r->d->user, text, (int16_t)lrintf(mx), (int16_t)lrintf(my), ang, &st);
    r->st->labels++;
}

/* ---------------------------------------------------------------- place labels */
static const float place_mpp[3] = {600.0f, 250.0f, 50.0f};     /* shown up to this m/px */
static const float place_size[3] = {1.5f, 1.25f, 1.0f};        /* estimated size vs char_w/h */

typedef struct {
    rctx *r;
    int type;
} pctx;

static void r_place(void *user, const mm_place *p)
{
    pctx *c = (pctx *)user;
    rctx *r = c->r;
    mm_render_mem *mem = r->mem;
    if (p->type != c->type || mem->n >= MM_MAX_LABELS)
        return;
    float sx, sy;
    screen_of(r, p->x, p->y, &sx, &sy);
    if (sx < 0.0f || sy < 0.0f || sx > 2.0f * r->hw || sy > 2.0f * r->hh)
        return;
    char name[MM_NAME_MAX];
    if (mm_name(r->m, p->name, name, sizeof name) <= 0)
        return;
    char *sep = strchr(name, 0x1f);
    if (sep)
        *sep = 0;
    if (!name[0])
        return;
    mm_style st = {(uint8_t)(MM_PLACE_CLASS + p->type), MM_PASS_FILL, 0};
    float cw = r->d->char_w ? r->d->char_w : 6, ch = r->d->char_h ? r->d->char_h : 10;
    float k = place_size[p->type < 3 ? p->type : 2], tw;
    if (r->d->text_width) {
        tw = (float)r->d->text_width(r->d->user, name, &st);
    } else {
        int chars = 0;
        for (const char *q = name; *q; q++)
            chars += ((*q & 0xc0) != 0x80);
        tw = (float)chars * cw * k;
    }
    float bw = 0.5f * tw + 2.0f, bh = 0.5f * ch * k + 1.0f;
    if (sx - bw < 0 || sy - bh < 0 || sx + bw > 2.0f * r->hw || sy + bh > 2.0f * r->hh)
        return;                               /* only names that fit on the screen completely */
    int16_t box[4] = {(int16_t)(sx - bw), (int16_t)(sy - bh), (int16_t)(sx + bw), (int16_t)(sy + bh)};
    for (int i = 0; i < mem->n; i++)
        if (boxes_overlap(box, mem->box[i]))
            return;
    memcpy(mem->box[mem->n], box, sizeof(box));
    mem->name[mem->n] = -1;
    mem->pos[mem->n][0] = (int16_t)sx;
    mem->pos[mem->n][1] = (int16_t)sy;
    mem->n++;
    r->d->text(r->d->user, name, (int16_t)lrintf(sx), (int16_t)lrintf(sy), 0.0f, &st);
    r->st->places++;
}

/* place names of all maps, cities first; view rectangle in 2^32 units */
static int render_places(rctx *r, mm_map *const *maps, int n_maps, int64_t wx0, int64_t wy0,
                         int64_t wx1, int64_t wy1)
{
    for (int t = 0; t < 3; t++) {
        if (r->mpp > place_mpp[t])
            continue;
        for (int mi = 0; mi < n_maps; mi++) {
            mm_map *m = maps[mi];
            if (!m->plc_blobs)
                continue;
            r->m = m;
            r->shift = 32 - m->h.coord_bits;
            int ts = 32 - m->h.tile_level;
            int64_t tx0 = (wx0 < 0 ? 0 : wx0) >> ts, ty0 = (wy0 < 0 ? 0 : wy0) >> ts;
            int64_t tx1 = wx1 >> ts, ty1 = wy1 >> ts;
            if (tx0 < m->h.tile_x0) tx0 = m->h.tile_x0;
            if (ty0 < m->h.tile_y0) ty0 = m->h.tile_y0;
            if (tx1 > (int64_t)m->h.tile_x0 + m->h.tiles_w - 1) tx1 = (int64_t)m->h.tile_x0 + m->h.tiles_w - 1;
            if (ty1 > (int64_t)m->h.tile_y0 + m->h.tiles_h - 1) ty1 = (int64_t)m->h.tile_y0 + m->h.tiles_h - 1;
            pctx c = {r, t};
            for (int64_t ty = ty0; ty <= ty1; ty++)
                for (int64_t tx = tx0; tx <= tx1; tx++) {
                    int e = mm_places_in_tile(m, (int32_t)tx, (int32_t)ty, r_place, &c);
                    if (e && e != MM_E_NOTILE)
                        return e;
                }
        }
    }
    return MM_OK;
}

/* ---------------------------------------------------------------- house numbers */
typedef struct {
    rctx *r;
    float cw, ch;              /* grid cell size, pixels */
    int gw, gh;                /* grid cells */
    float margin;              /* a number further outside the screen than this cannot be drawn */
} nctx;

static int grid_test_set(nctx *c, float x0, float y0, float x1, float y1, int set)
{
    uint8_t *g = c->r->mem->grid;
    int cx0 = (int)(x0 / c->cw), cx1 = (int)(x1 / c->cw), cy0 = (int)(y0 / c->ch), cy1 = (int)(y1 / c->ch);
    for (int y = cy0; y <= cy1; y++)
        for (int x = cx0; x <= cx1; x++) {
            if (x < 0 || y < 0 || x >= c->gw || y >= c->gh)
                continue;
            int k = y * c->gw + x;
            if (set)
                g[k >> 3] = (uint8_t)(g[k >> 3] | (1u << (k & 7)));
            else if (g[k >> 3] & (1u << (k & 7)))
                return 1;
        }
    return 0;
}

static void r_number(void *user, const mm_address *a)
{
    nctx *c = (nctx *)user;
    rctx *r = c->r;
    const mm_draw *d = r->d;
    float sx, sy;
    screen_of(r, a->x, a->y, &sx, &sy);
    if (sx < -c->margin || sy < -c->margin || sx > 2.0f * r->hw + c->margin || sy > 2.0f * r->hh + c->margin)
        return;
    float ch = d->char_h ? d->char_h : 10, cw = d->char_w ? d->char_w : 6;
    mm_style st = {MM_NUMBER_CLASS, MM_PASS_FILL, 0};
    float tw;
    if (d->text_width) {
        tw = (float)d->text_width(d->user, a->number, &st);
    } else {
        int chars = 0;
        for (const char *q = a->number; *q; q++)
            chars += ((*q & 0xc0) != 0x80);
        tw = (float)chars * cw;
    }
    if (a->side >= 0) {
        /* beside the road as drawn, on its side: half the road width plus how far the
         * text box reaches in the direction of the road's normal */
        float w = base_width[a->cls < MM_CLASS_COUNT ? a->cls : MM_ROAD] * r->wfac + 2.0f;
        float nx = -a->dir_y, ny = a->dir_x, sg = a->side ? 1.0f : -1.0f;
        float off = 0.5f * w + 0.5f * (fabsf(nx) * tw + fabsf(ny) * ch) + 3.0f;   /* +3: arcs vs chords */
        sx += nx * off * sg;
        sy += ny * off * sg;
    }
    float x0 = sx - 0.5f * tw, x1 = sx + 0.5f * tw, y0 = sy - 0.5f * ch, y1 = sy + 0.5f * ch;
    if (x0 < 0 || y0 < 0 || x1 > 2.0f * r->hw || y1 > 2.0f * r->hh)
        return;
    int16_t box[4] = {(int16_t)x0, (int16_t)y0, (int16_t)x1, (int16_t)y1};
    for (int i = 0; i < r->mem->n; i++)
        if (boxes_overlap(box, r->mem->box[i]))
            return;                           /* under a place or street name */
    if (grid_test_set(c, x0, y0, x1, y1, 0))
        return;
    grid_test_set(c, x0, y0, x1, y1, 1);
    d->text(d->user, a->number, (int16_t)lrintf(sx), (int16_t)lrintf(sy), 0.0f, &st);
    r->st->numbers++;
}

static int render_numbers(rctx *r, mm_map *const *maps, int n_maps, int64_t wx0, int64_t wy0,
                          int64_t wx1, int64_t wy1, mm_cache *cache)
{
    float cw = r->d->char_w ? r->d->char_w : 6, ch = r->d->char_h ? r->d->char_h : 10;
    /* overlap grid: about 2 x 1 characters per cell, coarser on screens too large for it */
    nctx c = {r, 2.0f * cw, ch, 0, 0, 0.0f};
    float W = 2.0f * r->hw, H = 2.0f * r->hh;
    /* How far outside the screen can the road point of a visible number lie? Its text box
     * must be on the screen completely, and the centre of the box is moved sideways from the
     * road by off = w/2 + (|nx| tw + |ny| ch)/2 + 3 (r_number). That leaves at most
     * w/2 + 3 + max(tw, ch)/4: taken for the widest road and the longest number text. */
    float wmax = 0.0f, twmax = (float)(MM_ADDR_TEXT - 1) * cw;
    for (int i = 0; i < MM_CLASS_COUNT; i++)
        if (base_width[i] > wmax)
            wmax = base_width[i];
    c.margin = 0.5f * (wmax * r->wfac + 2.0f) + 3.0f + 0.25f * (twmax > ch ? twmax : ch);
    while ((int)(W / c.cw + 1) * (int)(H / c.ch + 1) > MM_NUMBER_GRID * 8) {
        c.cw *= 1.25f;
        c.ch *= 1.25f;
    }
    c.gw = (int)(W / c.cw) + 1;
    c.gh = (int)(H / c.ch) + 1;
    memset(r->mem->grid, 0, sizeof r->mem->grid);
    for (int mi = 0; mi < n_maps; mi++) {
        mm_map *m = maps[mi];
        if (!m->adr_blobs)
            continue;
        r->m = m;
        r->shift = 32 - m->h.coord_bits;
        int ts = 32 - m->h.tile_level, ov = m->h.max_overhang;
        int64_t cx0 = (wx0 < 0 ? 0 : wx0) >> ts, cy0 = (wy0 < 0 ? 0 : wy0) >> ts;   /* tiles in the view */
        int64_t cx1 = wx1 >> ts, cy1 = wy1 >> ts;
        /* the view in file units, grown by the margin (+2 units for rounding): only numbers
         * on pieces that reach into it are placed at all */
        float fscale = r->scale * (float)(1u << r->shift);
        int64_t mg = (int64_t)(c.margin / fscale) + 2;
        mm_rect flt = {(int32_t)((wx0 >> r->shift) - mg), (int32_t)((wy0 >> r->shift) - mg),
                       (int32_t)((wx1 >> r->shift) + mg), (int32_t)((wy1 >> r->shift) + mg)};
        for (int64_t ty = cy0 - ov; ty <= cy1 + ov; ty++)
            for (int64_t tx = cx0 - ov; tx <= cx1 + ov; tx++) {
                if (m->off_extents && (tx < cx0 || tx > cx1 || ty < cy0 || ty > cy1)) {
                    /* neighbouring tile: only if its roads reach into the view (its numbers
                     * without a road lie inside the tile, so never in the view) */
                    mm_rect ext;
                    if (mm_tile_extent(m, (int32_t)tx, (int32_t)ty, &ext) ||
                        ext.x1 < flt.x0 || ext.x0 > flt.x1 || ext.y1 < flt.y0 || ext.y0 > flt.y1)
                        continue;
                }
                int e = addresses_in_tile(m, cache, (int32_t)tx, (int32_t)ty, &flt, r_number, &c);
                if (e && e != MM_E_NOTILE)
                    return e;
            }
    }
    return MM_OK;
}

/* the tiles of one map that a frame looks at */
typedef struct {
    int64_t tx0, ty0, tx1, ty1;               /* all of them: the view and max_overhang around it,
                                               * within the map's grid */
    int64_t cx0, cy0, cx1, cy1;               /* those the view lies in */
    mm_rect flt;                              /* the view in file units, grown by 16 px for line
                                               * widths: what a neighbouring tile must reach */
} frame_span;

static void frame_tiles(const mm_map *m, float scale, int64_t wx0, int64_t wy0, int64_t wx1, int64_t wy1,
                        frame_span *f)
{
    int shift = 32 - m->h.coord_bits;
    int ts = m->h.coord_bits - m->h.tile_level + shift;        /* 2^32 units -> tile */
    int ov = m->h.max_overhang;
    f->cx0 = (wx0 < 0 ? 0 : wx0) >> ts;
    f->cy0 = (wy0 < 0 ? 0 : wy0) >> ts;
    f->cx1 = wx1 >> ts;
    f->cy1 = wy1 >> ts;
    f->tx0 = f->cx0 - ov;
    f->ty0 = f->cy0 - ov;
    f->tx1 = f->cx1 + ov;
    f->ty1 = f->cy1 + ov;
    if (f->tx0 < m->h.tile_x0) f->tx0 = m->h.tile_x0;
    if (f->ty0 < m->h.tile_y0) f->ty0 = m->h.tile_y0;
    if (f->tx1 > (int64_t)m->h.tile_x0 + m->h.tiles_w - 1) f->tx1 = (int64_t)m->h.tile_x0 + m->h.tiles_w - 1;
    if (f->ty1 > (int64_t)m->h.tile_y0 + m->h.tiles_h - 1) f->ty1 = (int64_t)m->h.tile_y0 + m->h.tiles_h - 1;
    int64_t mg = (int64_t)(16.0f / (scale * (float)(1u << shift))) + 1;
    f->flt.x0 = (int32_t)((wx0 >> shift) - mg);
    f->flt.y0 = (int32_t)((wy0 >> shift) - mg);
    f->flt.x1 = (int32_t)((wx1 >> shift) + mg);
    f->flt.y1 = (int32_t)((wy1 >> shift) + mg);
}

static uint32_t tile_decodes(mm_map *const *maps, int n_maps)
{
    uint32_t n = 0;
    for (int i = 0; i < n_maps; i++)
        n += maps[i]->tile_decodes;
    return n;
}

static int render_frame(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
                        mm_render_mem *mem, mm_render_stats *stats, mm_cache *cache);

int mm_render(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
              mm_render_mem *mem, mm_render_stats *stats, mm_cache *cache)
{
    mm_render_stats dummy;
    if (!stats)
        stats = &dummy;
    memset(stats, 0, sizeof(*stats));
    if (!(v->zoom >= MM_ZOOM_MIN && v->zoom <= MM_ZOOM_MAX))     /* also a zoom that is no number */
        return MM_E_LIMIT;
    uint32_t before = tile_decodes(maps, n_maps);
    if (cache && (!cache->buf || !cache->size))
        cache = NULL;                         /* a cache without memory */
    if (cache) {                              /* the frame keeps the tiles it uses */
        cache->hold = cache->clock;
        cache->held = 1;
        cache->full = 0;
    }
    int e = render_frame(maps, n_maps, v, d, mem, stats, cache);
    if (cache) {
        if (cache->full && stats->cache == MM_FRAME_CACHED)
            stats->cache = MM_FRAME_CACHE_TOO_SMALL;
        cache->held = cache->full = 0;
    }
    stats->decodes = tile_decodes(maps, n_maps) - before;
    return e;
}

static int render_frame(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
                        mm_render_mem *mem, mm_render_stats *stats, mm_cache *cache)
{
    rctx r;
    memset(&r, 0, sizeof(r));
    r.d = d;
    r.mem = mem;
    r.st = stats;
    mm_lonlat_to_world(v->lon, v->lat, &r.cx, &r.cy);
    r.scale = (float)pow(2.0, v->zoom - 24.0);           /* 256 * 2^zoom / 2^32 */
    r.hw = v->width * 0.5f;
    r.hh = v->height * 0.5f;
    /* the same scale for the integer path: scale * 256 = mantissa * 2^ex with the mantissa
     * in [0.5, 1), kept with 31 bits whatever the zoom (ishift is 46..24 for zoom 0..22) */
    int ex;
    double mant = frexp((double)r.scale * SUBPX, &ex);
    r.iscale = (int32_t)(mant * 2147483648.0);
    r.ishift = 31 - ex;
    if (r.ishift < 1 || r.ishift > 62) {                  /* a zoom far outside any map */
        r.iscale = 0;
        r.ishift = 1;
    }
    r.icx = v->width * (SUBPX / 2);
    r.icy = v->height * (SUBPX / 2);
    r.ixmax = (v->width + 2) * SUBPX;
    r.iymax = (v->height + 2) * SUBPX;
    r.mpp = mm_view_mpp(v);
    float f = 1.6f / powf(r.mpp > 0.01f ? r.mpp : 0.01f, 0.6f);
    r.wfac = f < 0.18f ? 0.18f : (f > 1.4f ? 1.4f : f);
    int max_class = v->max_class >= 0 ? v->max_class : mm_auto_max_class(r.mpp);
    if (mem)
        mem->n = 0;

    /* visible world rectangle (2^32 units) */
    double half_w = r.hw / r.scale, half_h = r.hh / r.scale;
    int64_t wx0 = (int64_t)r.cx - (int64_t)half_w, wx1 = (int64_t)r.cx + (int64_t)half_w;
    int64_t wy0 = (int64_t)r.cy - (int64_t)half_h, wy1 = (int64_t)r.cy + (int64_t)half_h;

    if (cache)
        stats->cache = MM_FRAME_CACHED;       /* mm_render knows at the end whether all of it */
    int want_labels = mem && d->text && r.mpp < 4.0f && !(d->no_labels & MM_NO_STREET_LABELS);
    int want_places = mem && d->text && !(d->no_labels & MM_NO_PLACE_LABELS);
    int first_lo = -1;                         /* first group drawn: counts the tiles */
    for (int g = 0; g < N_GROUPS && first_lo < 0; g++)
        if (group_lo[g] <= max_class)
            first_lo = group_lo[g];
    int npasses = d->casing ? 2 : 1;
    for (int pass = 0; pass < npasses + want_labels; pass++) {
        int label_pass = pass == npasses;
        if (label_pass && want_places) {
            int e = render_places(&r, maps, n_maps, wx0, wy0, wx1, wy1);   /* before street names */
            want_places = 0;
            if (e)
                return e;
        }
        r.labels = label_pass;
        r.pass = d->casing ? pass : MM_PASS_FILL;
        for (int gi = 0; gi < N_GROUPS; gi++) {
            /* roads: minor first; labels: major first */
            int g = label_pass ? N_GROUPS - 1 - gi : gi;
            if (group_lo[g] > max_class)
                continue;
            r.lo = group_lo[g];
            r.hi = group_hi[g] < max_class ? group_hi[g] : max_class;
            for (int mi = 0; mi < n_maps; mi++) {
                mm_map *m = maps[mi];
                r.m = m;
                r.shift = 32 - m->h.coord_bits;
                r.fscale = r.scale * (float)(1u << r.shift);
                frame_span f;
                frame_tiles(m, r.scale, wx0, wy0, wx1, wy1, &f);
                mm_tile_cb cb = {r_piece, r_element, r_piece_end, &r};
                for (int64_t ty = f.ty0; ty <= f.ty1; ty++)
                    for (int64_t tx = f.tx0; tx <= f.tx1; tx++) {
                        if (m->off_extents && (tx < f.cx0 || tx > f.cx1 || ty < f.cy0 || ty > f.cy1)) {
                            /* neighbouring tile: read it only if its roads reach into the view */
                            mm_rect ext;
                            if (mm_tile_extent(m, (int32_t)tx, (int32_t)ty, &ext) ||
                                ext.x1 < f.flt.x0 || ext.x0 > f.flt.x1 || ext.y1 < f.flt.y0 || ext.y0 > f.flt.y1)
                                continue;
                        }
                        /* with a cache: decode all classes of the frame once, then filter
                         * (pieces outside the view are skipped without any arithmetic).
                         * Once the frame's tiles have filled the cache, a tile that is not
                         * in it is decoded as without one: the classes of this group only */
                        int e;
                        if (cache && (!cache->full || cache_has(cache, m, (int32_t)tx, (int32_t)ty, max_class, 0))) {
                            e = mm_tile_visit(m, cache, (int32_t)tx, (int32_t)ty, max_class, &f.flt, &cb);
                        } else {
                            e = mm_tile_decode(m, (int32_t)tx, (int32_t)ty, r.hi, &cb);
                            if (cache && e == MM_OK)
                                cache->fallbacks++;
                        }
                        if (e == MM_OK) {
                            if (pass == 0 && r.lo == first_lo)
                                stats->tiles++;
                        } else if (e != MM_E_NOTILE) {
                            return e;
                        }
                    }
            }
        }
    }
    if (want_places) {                        /* no street labels at this zoom */
        int e = render_places(&r, maps, n_maps, wx0, wy0, wx1, wy1);
        if (e)
            return e;
    }
    if (mem && d->text && r.mpp < 1.3f && !(d->no_labels & MM_NO_HOUSE_NUMBERS))
        return render_numbers(&r, maps, n_maps, wx0, wy0, wx1, wy1, cache);
    return MM_OK;
}

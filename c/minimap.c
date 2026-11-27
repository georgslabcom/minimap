/*
 * minimap — portable C99 driver for .mmap road maps. See minimap.h and FORMAT.md.
 */
#include "minimap.h"

#include <math.h>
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
    if (H->flags & 0x0f & ~(MM_FLAG_ONEWAY | MM_FLAG_JUNCTIONS))
        return MM_E_FLAGS;
    if (H->coord_bits < H->tile_level || H->coord_bits > 31 || H->file_size < 64)
        return MM_E_FORMAT;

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
            if (!memcmp(ent, "PLAC", 4)) {
                uint8_t ph[16];
                if (rd(m, base, ph, 16))
                    return MM_E_IO;
                m->plc_k = ph[0];
                m->plc_type_bits = ph[1];
                uint32_t ti = base + le32(ph + 4);
                m->plc_search = base + le32(ph + 8);
                m->plc_blobs = base + le32(ph + 12);
                m->plc_bitmap = ti + 4;
                m->plc_rank = m->plc_bitmap + nb + ((4u - ((4 + nb) & 3u)) & 3u);
                m->plc_offsets = m->plc_rank + 4 * ((nb + 63) / 64);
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
    if (x < 0) x = 0;
    if (x > 4294967295.0) x = 4294967295.0;
    if (y < 0) y = 0;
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
    if (index >= m->h.n_names || cap < 2)
        return MM_E_FORMAT;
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
    p.x = tx << shift;
    p.y = ty << shift;
    for (uint32_t i = 0; i < n; i++) {
        p.x += br_seg(&b, m->plc_k);
        p.y += br_seg(&b, m->plc_k);
        p.type = (uint8_t)br_bits(&b, m->plc_type_bits);
        p.name = br_bits(&b, m->h.name_index_bits);
        if (b.err)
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

/* ================================================================ tile decoding */

int mm_tile_decode(mm_map *m, int32_t tx, int32_t ty, int max_class, const mm_tile_cb *cb)
{
    uint32_t off, size;
    int e = mm_tile_find(m, tx, ty, &off, &size);
    if (e)
        return e;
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
    int has_ow = H->flags & MM_FLAG_ONEWAY;
    int has_j = H->flags & MM_FLAG_JUNCTIONS;
    uint32_t index = 0;
    for (uint32_t r = 0; r < nruns; r++) {
        if (rcls[r] > max_class)
            break;
        for (uint32_t i = 0; i < rcnt[r]; i++, index++) {
            mm_piece p;
            px += br_seg(&b, H->k_start);
            py += br_seg(&b, H->k_start);
            p.cls = rcls[r];
            p.oneway = has_ow ? (uint8_t)br_bit(&b) : 0;
            p.name = br_bit(&b) ? (int32_t)br_bits(&b, H->name_index_bits) : -1;
            p.n_elements = br_eg(&b, H->k_count) + 1;
            p.sx = px;
            p.sy = py;
            p.index = index;
            if (b.err)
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
                    s = (float)unzigzag(br_eg(&b, H->k_sag) + 1u);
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
                }
                pdx = dx;
                pdy = dy;
                ps = s;
                el.x0 = x;
                el.y0 = y;
                x += dx;
                y += dy;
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
    uint8_t cls, oneway;
} cpiece;

typedef struct {
    int16_t x, y;
    float s;
    uint8_t type, node, pad[2];
} celem;

typedef char cpiece_size_check[(sizeof(cpiece) % 4 == 0) ? 1 : -1];
typedef char celem_size_check[(sizeof(celem) % 4 == 0) ? 1 : -1];

void mm_cache_init(mm_cache *c, void *buf, uint32_t size)
{
    memset(c, 0, sizeof(*c));
    uintptr_t p = (uintptr_t)buf, a = (p + 3u) & ~(uintptr_t)3u;   /* 4-byte alignment */
    c->buf = (uint8_t *)a;
    c->size = size > (uint32_t)(a - p) ? size - (uint32_t)(a - p) : 0;
}

void mm_cache_clear(mm_cache *c)
{
    c->n = 0;
    c->used = 0;
}

static void cache_evict_lru(mm_cache *c);

void *mm_cache_lend(mm_cache *c, uint32_t bytes)
{
    bytes = (bytes + 3u) & ~3u;
    if (!c || !bytes || c->lent || bytes > c->size)
        return NULL;
    c->size -= bytes;
    c->lent = bytes;
    while (c->n && c->used > c->size)
        cache_evict_lru(c);
    return c->buf + c->size;
}

void mm_cache_return(mm_cache *c)
{
    if (c) {
        c->size += c->lent;
        c->lent = 0;
    }
}

static void cache_remove(mm_cache *c, int i)
{
    mm_cache_entry *e = &c->e[i];
    uint32_t end = e->off + e->len;
    memmove(c->buf + e->off, c->buf + end, c->used - end);
    for (int k = 0; k < c->n; k++)
        if (c->e[k].off > e->off)
            c->e[k].off -= e->len;
    c->used -= e->len;
    c->e[i] = c->e[--c->n];
}

static void cache_evict_lru(mm_cache *c)
{
    int lru = 0;
    for (int k = 1; k < c->n; k++)
        if (c->e[k].stamp < c->e[lru].stamp)
            lru = k;
    cache_remove(c, lru);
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
        c->oneway = p->oneway;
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
    uint8_t cls, oneway;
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
        g->oneway = p->oneway;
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

/* decode a tile into the cache; returns the entry index, or an mm_err */
static int cache_fill(mm_cache *c, mm_map *m, int32_t tx, int32_t ty, int max_class, int kind)
{
    int shift = m->h.coord_bits - m->h.tile_level;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (c->n == MM_CACHE_TILES)
            cache_evict_lru(c);
        cfill f = {c->buf + c->used, c->size - c->used, 0, 0, tx << shift, ty << shift, NULL};
        gfill g = {c->buf + c->used, c->size - c->used, 0, 0, tx << shift, ty << shift, NULL, 0.0f};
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
        if (f.need <= f.cap) {
            mm_cache_entry *n = &c->e[c->n];
            n->map = m;
            n->tx = tx;
            n->ty = ty;
            n->off = c->used;
            n->len = f.need;
            n->stamp = ++c->clock;
            n->max_class = (int8_t)(max_class > 127 ? 127 : max_class);
            n->kind = (uint8_t)kind;
            c->used += f.need;
            return c->n++;
        }
        if (f.need > c->size)
            return MM_E_LIMIT;                /* larger than the whole buffer */
        while (c->n && c->size - c->used < f.need)
            cache_evict_lru(c);
    }
    return MM_E_LIMIT;
}

static void cache_replay(const mm_cache *c, const mm_cache_entry *ce, int max_class,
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
        pc.oneway = cp->oneway;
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
    for (int i = 0; i < c->n; i++) {
        mm_cache_entry *e = &c->e[i];
        if (e->map == m && e->tx == tx && e->ty == ty && e->kind == 0) {
            if (e->max_class >= max_class || e->max_class >= MM_ROAD) {
                e->stamp = ++c->clock;
                c->hits++;
                cache_replay(c, e, max_class, filter, cb);
                return MM_OK;
            }
            cache_remove(c, i);               /* decoded with fewer classes: decode again */
            break;
        }
    }
    int r = cache_fill(c, m, tx, ty, max_class, 0);
    if (r >= 0) {
        c->misses++;
        cache_replay(c, &c->e[r], max_class, filter, cb);
        return MM_OK;
    }
    if (r == MM_E_LIMIT) {
        c->fallbacks++;
        return mm_tile_decode(m, tx, ty, max_class, cb);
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
    g->skip = g->cb->piece ? g->cb->piece(g->cb->user, p->cls, p->oneway, p->sx, p->sy) : 0;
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

static void graph_replay(const mm_cache *c, const mm_cache_entry *ce, int max_class,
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
        if (cb->piece && cb->piece(cb->user, gp->cls, gp->oneway, ox + gp->sx, oy + gp->sy))
            continue;
        if (cb->node)
            for (uint32_t k = 0; k < gp->nn; k++)
                cb->node(cb->user, ox + gn[k].x, oy + gn[k].y, 0.5f * (float)gn[k].len2);
    }
}

int mm_tile_graph(mm_map *m, mm_cache *c, int32_t tx, int32_t ty, int max_class,
                  const mm_rect *filter, const mm_graph_cb *cb)
{
    gdirect gd = {cb, 0.0f, 0};
    mm_tile_cb dcb = {gd_piece, gd_element, NULL, &gd};
    if (!c || !c->buf || !c->size)
        return mm_tile_decode(m, tx, ty, max_class, &dcb);
    for (int i = 0; i < c->n; i++) {
        mm_cache_entry *e = &c->e[i];
        if (e->map == m && e->tx == tx && e->ty == ty && e->kind == 1) {
            if (e->max_class >= max_class || e->max_class >= MM_ROAD) {
                e->stamp = ++c->clock;
                c->hits++;
                graph_replay(c, e, max_class, filter, cb);
                return MM_OK;
            }
            cache_remove(c, i);
            break;
        }
    }
    int r = cache_fill(c, m, tx, ty, max_class, 1);
    if (r >= 0) {
        c->misses++;
        graph_replay(c, &c->e[r], max_class, filter, cb);
        return MM_OK;
    }
    if (r == MM_E_LIMIT) {
        c->fallbacks++;
        return mm_tile_decode(m, tx, ty, max_class, &dcb);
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

/* ================================================================ rendering */

float mm_view_mpp(const mm_view *v)
{
    return (float)(EARTH_M * cos(v->lat * MM_PI / 180.0) / (256.0 * pow(2.0, v->zoom)));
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
    /* current element state */
    float lastx, lasty;
    mm_style style;
    int draw;
    /* label tracking */
    float best_len, bx0, by0, bx1, by1;
} rctx;

static void screen_of(const rctx *r, int32_t x, int32_t y, float *sx, float *sy)
{
    int32_t dx = (int32_t)(((uint32_t)x << r->shift) - r->cx);
    int32_t dy = (int32_t)(((uint32_t)y << r->shift) - r->cy);
    *sx = (float)dx * r->scale + r->hw;
    *sy = (float)dy * r->scale + r->hh;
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

static void seg_to(rctx *r, float x, float y)
{
    float x0 = r->lastx, y0 = r->lasty, x1 = x, y1 = y;
    r->lastx = x;
    r->lasty = y;
    if (r->labels) {
        float L = (x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0);
        if (L > r->best_len) {
            r->best_len = L;
            r->bx0 = x0; r->by0 = y0; r->bx1 = x1; r->by1 = y1;
        }
        return;
    }
    if (!r->draw)
        return;
    if (clip(&x0, &y0, &x1, &y1, 2.0f * r->hw, 2.0f * r->hh)) {
        r->d->line(r->d->user, (int16_t)lrintf(x0), (int16_t)lrintf(y0), (int16_t)lrintf(x1),
                   (int16_t)lrintf(y1), &r->style);
        r->st->lines++;
    }
}

typedef struct {
    rctx *r;
    float ox, oy;              /* screen position of the arc start */
} arcpt;

static void arc_point(void *user, float x, float y)
{
    arcpt *a = (arcpt *)user;
    seg_to(a->r, a->ox + x * a->r->fscale, a->oy + y * a->r->fscale);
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
    screen_of(r, p->sx, p->sy, &r->lastx, &r->lasty);
    return 0;
}

static void r_element(void *user, const mm_piece *p, const mm_element *e)
{
    rctx *r = (rctx *)user;
    (void)p;
    if (e->s == 0.0f) {
        float x, y;
        screen_of(r, e->x1, e->y1, &x, &y);
        seg_to(r, x, y);
    } else {
        arcpt a = {r, 0, 0};
        float qx, qy;
        screen_of(r, e->x0, e->y0, &a.ox, &a.oy);
        screen_of(r, e->x1, e->y1, &qx, &qy);
        /* an arc stays within its chord's box grown by |s|: skip arcs that cannot reach the
         * screen (labels need the true geometry only for visible roads too) */
        float pad = fabsf(e->s) * r->fscale + 4.0f;
        if ((a.ox < qx ? qx : a.ox) + pad < 0.0f || (a.ox < qx ? a.ox : qx) - pad > 2.0f * r->hw ||
            (a.oy < qy ? qy : a.oy) + pad < 0.0f || (a.oy < qy ? a.oy : qy) - pad > 2.0f * r->hh) {
            r->lastx = qx;
            r->lasty = qy;
            return;
        }
        mm_arc_flatten((float)(e->x1 - e->x0), (float)(e->y1 - e->y0), e->s, 0.5f / r->fscale,
                       arc_point, &a);
    }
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
    float cw = r->d->char_w ? r->d->char_w : 6, ch = r->d->char_h ? r->d->char_h : 10;
    float tw = (float)chars * cw + 8.0f, seg = sqrtf(r->best_len);
    if (chars == 0 || seg < tw)
        return;
    float mx = 0.5f * (r->bx0 + r->bx1), my = 0.5f * (r->by0 + r->by1);
    if (mx < 0 || my < 0 || mx > 2 * r->hw || my > 2 * r->hh)
        return;
    for (int i = 0; i < mem->n; i++) {
        float ddx = mem->pos[i][0] - mx, ddy = mem->pos[i][1] - my;
        if (mem->name[i] == p->name && ddx * ddx + ddy * ddy < 260.0f * 260.0f)
            return;
    }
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

int mm_render(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
              mm_render_mem *mem, mm_render_stats *stats)
{
    return mm_render_cached(maps, n_maps, v, d, mem, stats, NULL);
}

int mm_render_cached(mm_map *const *maps, int n_maps, const mm_view *v, const mm_draw *d,
                     mm_render_mem *mem, mm_render_stats *stats, mm_cache *cache)
{
    mm_render_stats dummy;
    if (!stats)
        stats = &dummy;
    memset(stats, 0, sizeof(*stats));
    rctx r;
    memset(&r, 0, sizeof(r));
    r.d = d;
    r.mem = mem;
    r.st = stats;
    mm_lonlat_to_world(v->lon, v->lat, &r.cx, &r.cy);
    r.scale = (float)pow(2.0, v->zoom - 24.0);           /* 256 * 2^zoom / 2^32 */
    r.hw = v->width * 0.5f;
    r.hh = v->height * 0.5f;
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

    /* a frame needs more tiles than the cache holds: drawing through it would drop each
     * tile just before it is needed again, so this frame is decoded directly */
    if (cache) {
        int64_t need = 0;
        for (int mi = 0; mi < n_maps; mi++) {
            const mm_header *H = &maps[mi]->h;
            int ts = H->coord_bits - H->tile_level + 32 - H->coord_bits;
            int64_t w = ((wx1 >> ts) - ((wx0 < 0 ? 0 : wx0) >> ts) + 1 + 2 * H->max_overhang);
            int64_t h = ((wy1 >> ts) - ((wy0 < 0 ? 0 : wy0) >> ts) + 1 + 2 * H->max_overhang);
            need += w * h;
        }
        if (need > MM_CACHE_TILES)
            cache = NULL;
    }
    uint32_t misses0 = cache ? cache->misses + cache->fallbacks : 0;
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
        if (cache && pass == 1 && cache->misses + cache->fallbacks - misses0 > stats->tiles)
            cache = NULL;                     /* too small in bytes for this view: thrashing */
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
                int ts = m->h.coord_bits - m->h.tile_level + r.shift;    /* 2^32 units -> tile */
                int ov = m->h.max_overhang;
                int64_t tx0 = (wx0 < 0 ? 0 : wx0) >> ts, tx1 = wx1 >> ts;
                int64_t ty0 = (wy0 < 0 ? 0 : wy0) >> ts, ty1 = wy1 >> ts;
                int64_t cx0 = tx0, cx1 = tx1, cy0 = ty0, cy1 = ty1;     /* tiles in the view */
                tx0 -= ov; ty0 -= ov; tx1 += ov; ty1 += ov;
                if (tx0 < m->h.tile_x0) tx0 = m->h.tile_x0;
                if (ty0 < m->h.tile_y0) ty0 = m->h.tile_y0;
                if (tx1 > (int64_t)m->h.tile_x0 + m->h.tiles_w - 1) tx1 = (int64_t)m->h.tile_x0 + m->h.tiles_w - 1;
                if (ty1 > (int64_t)m->h.tile_y0 + m->h.tiles_h - 1) ty1 = (int64_t)m->h.tile_y0 + m->h.tiles_h - 1;
                mm_tile_cb cb = {r_piece, r_element, r_piece_end, &r};
                /* view in file units, grown by 16 px for line widths: pieces outside are
                 * skipped by the cache without any arithmetic */
                int fsh = r.shift;
                int64_t mg = (int64_t)(16.0f / r.fscale) + 1;
                mm_rect flt = {(int32_t)((wx0 >> fsh) - mg), (int32_t)((wy0 >> fsh) - mg),
                               (int32_t)((wx1 >> fsh) + mg), (int32_t)((wy1 >> fsh) + mg)};
                for (int64_t ty = ty0; ty <= ty1; ty++)
                    for (int64_t tx = tx0; tx <= tx1; tx++) {
                        if (m->off_extents && (tx < cx0 || tx > cx1 || ty < cy0 || ty > cy1)) {
                            /* neighbouring tile: read it only if its roads reach into the view */
                            mm_rect ext;
                            if (mm_tile_extent(m, (int32_t)tx, (int32_t)ty, &ext) ||
                                ext.x1 < flt.x0 || ext.x0 > flt.x1 || ext.y1 < flt.y0 || ext.y0 > flt.y1)
                                continue;
                        }
                        /* with a cache: decode all classes of the frame once, then filter */
                        int e = cache ? mm_tile_visit(m, cache, (int32_t)tx, (int32_t)ty, max_class, &flt, &cb)
                                      : mm_tile_decode(m, (int32_t)tx, (int32_t)ty, r.hi, &cb);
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
    if (want_places)                          /* no street labels at this zoom */
        return render_places(&r, maps, n_maps, wx0, wy0, wx1, wy1);
    return MM_OK;
}

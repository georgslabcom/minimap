"""minimap — shared definitions for encoder and reader.

Pure Python (standard library only) so the reader runs anywhere, including on
small Python ports. See FORMAT.md for the byte-level specification.
"""
import math
import struct

import numpy as np

MAGIC = b"MMAP"
VERSION = 1
HEADER_SIZE = 64
EARTH_CIRCUMFERENCE_M = 40075016.686

FLAG_ONEWAY = 0x01          # bits 0-3: change the tile bitstream, unknown ones must be rejected
FLAG_JUNCTIONS = 0x02       # junction marker after every element except a piece's last
FLAG_ATTRIBUTES = 0x04      # an attribute field per piece: 1 bit, and ATTR_BITS more if it is set
FLAG_EXTENSIONS = 0x10      # bits 4-7: optional data, may be ignored by a reader
FLAG_ADDRESSES = FLAG_EXTENSIONS   # (name kept for older code)
FLAG_TILE_EXTENTS = 0x20    # tile index carries 4 bytes per tile: where its geometry reaches
FLAGS_TILE_MASK = 0x0F

# piece attributes (FLAG_ATTRIBUTES)
ATTR_BITS = 4
ATTR_ROUNDABOUT = 1         # part of a roundabout
ATTR_NO_THROUGH = 2         # not open to through traffic of cars
ATTR_TUNNEL = 4             # in a tunnel
ATTR_NAMES = ((ATTR_ROUNDABOUT, "roundabout"), (ATTR_NO_THROUGH, "no through traffic"), (ATTR_TUNNEL, "tunnel"))

# Road classes. The numeric id is also the drawing/importance order inside a tile.
CLASSES = [
    "motorway", "trunk", "primary", "secondary", "tertiary",
    "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link",
    "unclassified", "residential", "living_street", "service", "road",
]
CLASS_ID = {c: i for i, c in enumerate(CLASSES)}

NAME_REF_SEP = "\x1f"          # label = name [SEP ref]   or   SEP ref
NAME_BLOCK_SIZE = 16

# Header: see FORMAT.md section 2
HEADER_FMT = "<4sBBBBIIHHBBBBBBBB9I"
HEADER_FIELDS = (
    "magic", "version", "coord_bits", "tile_level", "flags",
    "tile_x0", "tile_y0", "tiles_w", "tiles_h",
    "max_overhang", "k_start", "k_count", "k_delta", "k_sag", "k_prefix",
    "name_index_bits", "reserved0",
    "off_tile_index", "off_names", "off_tiles", "file_size",
    "n_names", "n_pieces", "data_timestamp", "crc32", "off_extensions",
)
assert struct.calcsize(HEADER_FMT) == HEADER_SIZE
assert len(HEADER_FIELDS) == len(struct.unpack(HEADER_FMT, bytes(HEADER_SIZE)))


def pack_extensions(offset, sections):
    """The extension directory and its sections as they lie in a file from 'offset' on
    (a multiple of 4; FORMAT.md, section 5). sections: [(tag, bytes)] in the order stored."""
    pos = offset + 4 + 12 * len(sections)
    directory = struct.pack("<HH", len(sections), 0)
    data = b""
    for tag, sec in sections:
        pad = (-pos) % 4                         # each section starts on a 4-byte boundary
        data += b"\0" * pad
        pos += pad
        directory += tag + struct.pack("<II", pos, len(sec))
        data += sec
        pos += len(sec)
    return directory + data


# ----------------------------------------------------------------- projection

def lonlat_to_merc(lon, lat, bits):
    """Web Mercator in a 2**bits square world (float, not rounded). Y grows south."""
    n = float(1 << bits)
    x = (lon + 180.0) / 360.0 * n
    lr = math.radians(lat)
    y = (1.0 - math.asinh(math.tan(lr)) / math.pi) / 2.0 * n
    return x, y


def merc_to_lonlat(x, y, bits):
    n = float(1 << bits)
    lon = x / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / n))))
    return lon, lat


def unit_metres(lat, bits):
    """ground size of one coordinate unit at a latitude"""
    return EARTH_CIRCUMFERENCE_M * math.cos(math.radians(lat)) / (1 << bits)


# ----------------------------------------------------------------- integer codes

def zigzag(v):
    return (v << 1) if v >= 0 else ((-v << 1) - 1)


def unzigzag(u):
    return (u >> 1) if not (u & 1) else -((u + 1) >> 1)


def eg_len(u, k):
    return 2 * ((u >> k) + 1).bit_length() - 1 + k


def best_k(values, kmax=20):
    """exp-Golomb order minimising total length"""
    if len(values) == 0:
        return 0
    u = np.asarray(values, dtype=np.int64) if not isinstance(values, np.ndarray) else values.astype(np.int64)
    if int(u.max()) >= 1 << 52:                  # beyond exact float bit lengths: plain Python
        best = None
        for k in range(kmax + 1):
            tot = sum(eg_len(int(x), k) for x in values)
            if best is None or tot < best[0]:
                best = (tot, k)
        return best[1]
    best = None
    for k in range(kmax + 1):
        bl = np.frexp(((u >> k) + 1).astype(np.float64))[1]     # bit_length, exact below 2^53
        tot = int(bl.sum()) * 2 + len(u) * (k - 1)
        if best is None or tot < best[0]:
            best = (tot, k)
    return best[1]


def varint(u):
    out = bytearray()
    while u >= 0x80:
        out.append((u & 0x7F) | 0x80)
        u >>= 7
    out.append(u)
    return bytes(out)


def read_varint(buf, pos):
    shift = val = 0
    while True:
        b = buf[pos]
        pos += 1
        val |= (b & 0x7F) << shift
        if not (b & 0x80):
            return val, pos
        shift += 7


class BitWriter:
    """MSB-first bit writer"""
    __slots__ = ("acc", "n", "out")

    def __init__(self):
        self.acc = 0
        self.n = 0
        self.out = bytearray()

    def bits(self, value, count):
        if count == 0:
            return
        self.acc = (self.acc << count) | (value & ((1 << count) - 1))
        self.n += count
        while self.n >= 8:
            self.n -= 8
            self.out.append((self.acc >> self.n) & 0xFF)
        self.acc &= (1 << self.n) - 1

    def eg(self, u, k):
        w = u + (1 << k)
        nb = w.bit_length()
        self.bits(0, nb - 1 - k)
        self.bits(w, nb)

    def seg(self, v, k):
        self.eg(zigzag(v), k)

    def bitlen(self):
        return len(self.out) * 8 + self.n

    def getbytes(self):
        if self.n:
            return bytes(self.out) + bytes([(self.acc << (8 - self.n)) & 0xFF])
        return bytes(self.out)


class BitReader:
    """MSB-first bit reader over a bytes-like object"""
    __slots__ = ("buf", "pos")

    def __init__(self, buf, bitpos=0):
        self.buf = buf
        self.pos = bitpos

    def bit(self):
        p = self.pos
        self.pos = p + 1
        return (self.buf[p >> 3] >> (7 - (p & 7))) & 1

    def bits(self, count):
        v = 0
        for _ in range(count):
            v = (v << 1) | self.bit()
        return v

    def eg(self, k):
        z = 0
        while self.bit() == 0:
            z += 1
        # the 1 just read is the top bit of w = u + 2^k, which has z+k+1 bits
        w = 1
        for _ in range(z + k):
            w = (w << 1) | self.bit()
        return w - (1 << k)

    def seg(self, k):
        return unzigzag(self.eg(k))


# ----------------------------------------------------------------- canonical Huffman

def huffman_lengths(counts, maxlen=15):
    """counts: {symbol: count}. returns {symbol: code length}, lengths <= maxlen"""
    syms = [s for s, c in counts.items() if c > 0]
    if len(syms) == 1:
        return {syms[0]: 1}
    work = dict(counts)
    while True:
        import heapq
        heap = [(c, i, [s]) for i, (s, c) in enumerate(sorted(work.items())) if c > 0]
        heapq.heapify(heap)
        depth = {s: 0 for s in syms}
        uid = len(heap)
        while len(heap) > 1:
            c1, _, a = heapq.heappop(heap)
            c2, _, b = heapq.heappop(heap)
            for s in a + b:
                depth[s] += 1
            heapq.heappush(heap, (c1 + c2, uid, a + b))
            uid += 1
        if max(depth.values()) <= maxlen:
            return depth
        work = {s: (c >> 1) + 1 for s, c in work.items() if c > 0}


def canonical_codes(lengths):
    """{symbol: length} -> {symbol: (code, length)} ; order = (length, symbol)"""
    code = 0
    prev = 0
    out = {}
    for s, l in sorted(lengths.items(), key=lambda kv: (kv[1], kv[0])):
        code <<= (l - prev)
        out[s] = (code, l)
        code += 1
        prev = l
    return out


class HuffmanDecoder:
    """canonical decoder: per length, first code and symbol list"""

    def __init__(self, lengths):
        order = sorted(lengths.items(), key=lambda kv: (kv[1], kv[0]))
        self.maxlen = max(lengths.values())
        self.first = [0] * (self.maxlen + 2)
        self.count = [0] * (self.maxlen + 2)
        self.offset = [0] * (self.maxlen + 2)
        self.symbols = [s for s, _ in order]
        for _, l in order:
            self.count[l] += 1
        code = 0
        idx = 0
        for l in range(1, self.maxlen + 1):
            self.first[l] = code
            self.offset[l] = idx
            code = (code + self.count[l]) << 1
            idx += self.count[l]

    def decode(self, br):
        code = 0
        for l in range(1, self.maxlen + 1):
            code = (code << 1) | br.bit()
            d = code - self.first[l]
            if d < self.count[l]:
                return self.symbols[self.offset[l] + d]
        raise ValueError("bad Huffman code")


# ----------------------------------------------------------------- arc geometry
#
# An arc element is (P, Q, s): chord from P to Q, signed sagitta s.
# With c = |Q-P|, unit chord e = (Q-P)/c and normal n = (-e.y, e.x),
# the arc midpoint is (P+Q)/2 + s*n.  s = 0 is a straight line.
# u = 2s/c = tan(a/2), where a is the angle between chord and tangents:
#   start tangent t0 = cos(a) e + sin(a) n
#   end tangent   t1 = cos(a) e - sin(a) n
#   cos(a) = (1-u^2)/(1+u^2),  sin(a) = 2u/(1+u^2)
# A tangent arc (type T) takes t0 from the previous element's end tangent:
#   cos(a) = t0.e, sin(a) = t0.n, s = c/2 * sin(a)/(1+cos(a))

MAX_U = 6.0          # |2s/c| limit (half angle a < ~161 deg)


def chord(P, Q):
    dx = Q[0] - P[0]
    dy = Q[1] - P[1]
    c = math.sqrt(dx * dx + dy * dy)
    ex, ey = dx / c, dy / c
    return c, ex, ey, -ey, ex


def tangent_sagitta(t, P, Q):
    """sagitta of the arc from P to Q that starts with tangent t, or None"""
    c, ex, ey, nx, ny = chord(P, Q)
    ca = t[0] * ex + t[1] * ey
    sa = t[0] * nx + t[1] * ny
    if 1.0 + ca < 1e-9:
        return None
    u = sa / (1.0 + ca)
    if abs(u) > MAX_U:
        return None
    return 0.5 * c * u


def end_tangent(P, Q, s):
    c, ex, ey, nx, ny = chord(P, Q)
    u = 2.0 * s / c
    d = 1.0 + u * u
    ca = (1.0 - u * u) / d
    sa = 2.0 * u / d
    return (ca * ex - sa * nx, ca * ey - sa * ny)


def arc_flatten(P, Q, s, max_err):
    """points along the arc from P (excluded) to Q (included), chord error <= max_err"""
    if s == 0:
        return [tuple(Q)]
    c, ex, ey, nx, ny = chord(P, Q)
    u = 2.0 * s / c
    a = 2.0 * math.atan(u)                 # signed half angle
    R = c / (2.0 * abs(math.sin(a))) if abs(math.sin(a)) > 1e-12 else 1e18
    # number of segments so that R(1-cos(da/2)) <= max_err for sweep 2|a|
    if R <= max_err:
        nseg = 8
    else:
        step = 2.0 * math.acos(max(-1.0, 1.0 - max_err / R))
        nseg = max(1, int(math.ceil(2.0 * abs(a) / max(step, 1e-9))))
    nseg = min(nseg, 256)
    # rotate the start tangent progressively: chord to point k subtends angle k*2a/nseg
    pts = []
    t0x = math.cos(a) * ex + math.sin(a) * nx
    t0y = math.cos(a) * ey + math.sin(a) * ny
    for k in range(1, nseg):
        phi = 2.0 * a * k / nseg              # turned so far
        # chord from P at angle (a - phi/2)... use circle param: point = P + 2R sin(phi/2) * dir
        half = phi / 2.0
        L = 2.0 * R * math.sin(abs(half))
        # direction of chord P->point = t0 rotated by -half (towards the chord side)
        ch, sh = math.cos(half), math.sin(half)
        dx = ch * t0x + sh * t0y
        dy = -sh * t0x + ch * t0y
        pts.append((P[0] + L * dx, P[1] + L * dy))
    pts.append((float(Q[0]), float(Q[1])))
    return pts

#!/usr/bin/env python3
"""minimap reader — standard library only.

Library:
    from minimap_read import MiniMap, MapSet
    m = MiniMap("hamburg.mmap")
    for piece in m.pieces_in_bbox(9.95, 53.54, 10.01, 53.56):
        print(piece.class_name, m.name(piece.name_index), piece.lonlat(m, max_err_m=0.5))

    maps = MapSet(["hamburg.mmap", "schleswig-holstein.mmap"])   # several regions
    pieces = maps.pieces_in_bbox(...)

CLI:
    minimap_read.py info    FILE...
    minimap_read.py verify  FILE...                 (CRC + full decode)
    minimap_read.py geojson FILE... -o out.geojson [--bbox minlon,minlat,maxlon,maxlat]

The reader only seeks and reads the parts it needs (header, index, one tile), the
same access pattern a microcontroller would use on SPI flash.
"""
import math
import os
import struct
import sys
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from minimap_common import (  # noqa: E402
    ATTR_BITS, ATTR_NAMES, CLASSES, FLAG_ADDRESSES, FLAG_ATTRIBUTES, FLAG_JUNCTIONS, FLAG_ONEWAY, FLAG_TILE_EXTENTS, FLAGS_TILE_MASK, HEADER_FIELDS, HEADER_FMT, HEADER_SIZE, MAGIC, NAME_REF_SEP,
    VERSION, BitReader, HuffmanDecoder, arc_flatten, end_tangent, lonlat_to_merc,
    merc_to_lonlat, read_varint, tangent_sagitta, unit_metres,
)

LINE, FREE_ARC, TANGENT_ARC = 0, 1, 2


class Piece:
    """one decoded road piece. Coordinates are global integer Web Mercator units.
    elements: list of (type, end_x, end_y, sagitta)   sagitta 0 for lines"""
    __slots__ = ("cls", "name_index", "oneway", "start", "elements", "nodes", "attr")

    def __init__(self, cls, name_index, oneway, start, elements, nodes=None, attr=0):
        self.cls = cls
        self.name_index = name_index
        self.oneway = oneway
        self.attr = attr          # ATTR_ROUNDABOUT | ATTR_NO_THROUGH | ATTR_TUNNEL; 0 without FLAG_ATTRIBUTES
        self.start = start
        self.elements = elements
        # per element: True if its end is a connection point (junction). The piece start
        # and the last element's end always are. None if the file has no junction markers.
        self.nodes = nodes

    def intersects(self, x0, y0, x1, y1):
        """bounding-box test in mercator units (arcs widened by their sagitta)"""
        bx0 = bx1 = self.start[0]
        by0 = by1 = self.start[1]
        pad = 0
        for _, x, y, s in self.elements:
            bx0, bx1 = min(bx0, x), max(bx1, x)
            by0, by1 = min(by0, y), max(by1, y)
            pad = max(pad, abs(s))
        return bx0 - pad <= x1 and bx1 + pad >= x0 and by0 - pad <= y1 and by1 + pad >= y0

    @property
    def class_name(self):
        return CLASSES[self.cls] if self.cls < len(CLASSES) else "class%d" % self.cls

    def points(self, max_err_units=0.5):
        """flattened polyline in mercator units (floats)"""
        pts = [self.start]
        P = self.start
        for typ, x, y, s in self.elements:
            Q = (x, y)
            pts.extend(arc_flatten(P, Q, s, max_err_units) if s else [Q])
            P = Q
        return pts

    def lonlat(self, mm, max_err_m=0.5):
        lat = merc_to_lonlat(self.start[0], self.start[1], mm.bits)[1]
        e = max_err_m / unit_metres(lat, mm.bits)
        return [merc_to_lonlat(x, y, mm.bits) for x, y in self.points(e)]


class MiniMap:
    def __init__(self, path, verify_crc=False):
        self.path = path
        self.f = open(path, "rb")
        h = dict(zip(HEADER_FIELDS, struct.unpack(HEADER_FMT, self.f.read(HEADER_SIZE))))
        if h["magic"] != MAGIC:
            raise ValueError("not a minimap file")
        if h["version"] != VERSION:
            raise ValueError("unsupported minimap version %d" % h["version"])
        if h["flags"] & FLAGS_TILE_MASK & ~(FLAG_ONEWAY | FLAG_JUNCTIONS | FLAG_ATTRIBUTES):
            raise ValueError("unknown tile flags 0x%02x" % h["flags"])
        self.h = h
        self.bits = h["coord_bits"]
        self.tile_level = h["tile_level"]
        self.tile_shift = self.bits - self.tile_level
        n = self.f.read(1)[0]
        self.region_id = self.f.read(n).decode("utf-8")
        if verify_crc:
            self.f.seek(HEADER_SIZE)
            body = self.f.read(h["file_size"] - HEADER_SIZE)
            if zlib.crc32(body) & 0xFFFFFFFF != h["crc32"]:
                raise ValueError("CRC mismatch in %s" % path)
        # tile index (small; a microcontroller may also read it on demand)
        W, H = h["tiles_w"], h["tiles_h"]
        self.f.seek(h["off_tile_index"])
        self.n_tiles = struct.unpack("<I", self.f.read(4))[0]
        nb = (W * H + 7) // 8
        self.bitmap = self.f.read(nb)
        pad = (-(4 + nb)) % 4
        self.f.read(pad)
        nr = (nb + 63) // 64
        self.rank = struct.unpack("<%dI" % nr, self.f.read(4 * nr))
        self.off_offsets = h["off_tile_index"] + 4 + nb + pad + 4 * nr
        self.off_extents = self.off_offsets + 4 * (self.n_tiles + 1) if h["flags"] & FLAG_TILE_EXTENTS else 0
        # name table header
        self._names = None
        self._name_cache = {}

    # ------------------------------------------------------------ geometry helpers
    @property
    def tile_bounds(self):
        h = self.h
        return h["tile_x0"], h["tile_y0"], h["tile_x0"] + h["tiles_w"] - 1, h["tile_y0"] + h["tiles_h"] - 1

    @property
    def bbox_lonlat(self):
        x0, y0, x1, y1 = self.tile_bounds
        s = self.tile_shift
        lon0, lat1 = merc_to_lonlat(x0 << s, y0 << s, self.bits)
        lon1, lat0 = merc_to_lonlat((x1 + 1) << s, (y1 + 1) << s, self.bits)
        return lon0, lat0, lon1, lat1

    # ------------------------------------------------------------ tile index
    def tile_location(self, tx, ty):
        """(absolute offset, size) of a tile, or None if the file has no data there"""
        h = self.h
        cx, cy = tx - h["tile_x0"], ty - h["tile_y0"]
        if not (0 <= cx < h["tiles_w"] and 0 <= cy < h["tiles_h"]):
            return None
        c = cy * h["tiles_w"] + cx
        byte, bit = c >> 3, c & 7
        if not (self.bitmap[byte] >> bit) & 1:
            return None
        k = self.rank[byte >> 6]
        for b in range(byte & ~63, byte):
            k += bin(self.bitmap[b]).count("1")
        k += bin(self.bitmap[byte] & ((1 << bit) - 1)).count("1")
        self._last_rank = k
        self.f.seek(self.off_offsets + 4 * k)
        o0, o1 = struct.unpack("<II", self.f.read(8))
        return h["off_tiles"] + o0, o1 - o0

    def tile_extent(self, tx, ty):
        """(x0, y0, x1, y1) in file units: where the tile's road geometry reaches, or None"""
        if not self.off_extents or self.tile_location(tx, ty) is None:
            return None
        k = self._last_rank
        self.f.seek(self.off_extents + 4 * k)
        e = struct.unpack("<4b", self.f.read(4))
        s = self.tile_shift
        T = 1 << s
        ox, oy = tx << s, ty << s
        return (ox + (e[0] * T >> 5), oy + (e[1] * T >> 5), ox + (e[2] * T >> 5), oy + (e[3] * T >> 5))

    def tiles(self):
        h = self.h
        for c in range(h["tiles_w"] * h["tiles_h"]):
            if (self.bitmap[c >> 3] >> (c & 7)) & 1:
                yield h["tile_x0"] + c % h["tiles_w"], h["tile_y0"] + c // h["tiles_w"]

    # ------------------------------------------------------------ tile decoding
    def read_tile(self, tx, ty, max_class=255):
        """decode all pieces of a tile; stop after class max_class (cheap zoom-out)"""
        loc = self.tile_location(tx, ty)
        if loc is None:
            return []
        self.f.seek(loc[0])
        buf = self.f.read(loc[1])
        return decode_tile(buf, self.h, tx, ty, max_class)

    def pieces_in_bbox(self, lon0, lat0, lon1, lat1, max_class=255):
        """pieces whose tile is within the bbox grown by the file's max overhang.
        (pieces are not filtered individually; callers may clip)"""
        x0, y0 = lonlat_to_merc(lon0, lat1, self.bits)
        x1, y1 = lonlat_to_merc(lon1, lat0, self.bits)
        m = self.h["max_overhang"]
        s = self.tile_shift
        out = []
        for ty in range((int(y0) >> s) - m, (int(y1) >> s) + m + 1):
            for tx in range((int(x0) >> s) - m, (int(x1) >> s) + m + 1):
                for p in self.read_tile(tx, ty, max_class):
                    if p.intersects(x0, y0, x1, y1):
                        out.append(p)
        return out

    # ------------------------------------------------------------ names
    def _load_name_header(self):
        self.f.seek(self.h["off_names"])
        ntok = struct.unpack("<H", self.f.read(2))[0]
        self.tokens = []
        for _ in range(ntok):
            n = self.f.read(1)[0]
            self.tokens.append(self.f.read(n))
        nsym = struct.unpack("<H", self.f.read(2))[0]
        lengths = {}
        for _ in range(nsym):
            sym, l = struct.unpack("<HB", self.f.read(3))
            lengths[sym] = l
        bs, nblocks = struct.unpack("<HI", self.f.read(6))
        offs_pos = self.f.tell()
        data_pos = offs_pos + 4 * (nblocks + 1)
        self._names = (HuffmanDecoder(lengths) if lengths else None, bs, nblocks, offs_pos, data_pos)

    def name(self, index):
        """label string ('' for None). name and ref are separated by NAME_REF_SEP"""
        if index is None:
            return ""
        if index in self._name_cache:
            return self._name_cache[index]
        if self._names is None:
            self._load_name_header()
        dec, bs, nblocks, offs_pos, data_pos = self._names
        b = index // bs
        self.f.seek(offs_pos + 4 * b)
        o0, o1 = struct.unpack("<II", self.f.read(8))
        self.f.seek(data_pos + o0)
        br = BitReader(self.f.read(o1 - o0))
        prev = b""
        for i in range(b * bs, min((b + 1) * bs, self.h["n_names"])):
            p = br.eg(self.h["k_prefix"]) if i != b * bs else 0
            out = bytearray(prev[:p])
            while True:
                sym = dec.decode(br)
                if sym == 0:
                    break
                if sym < 256:
                    out.append(sym)
                else:
                    out += self.tokens[sym - 256]
            prev = bytes(out)
            self._name_cache[i] = prev.decode("utf-8")
        return self._name_cache[index]

    def name_and_ref(self, index):
        s = self.name(index)
        if NAME_REF_SEP in s:
            n, r = s.split(NAME_REF_SEP, 1)
            return n, r
        return s, ""

    def close(self):
        self.f.close()

    # ------------------------------------------------------------ addresses (optional section)
    def extensions(self):
        """optional sections: {tag: (absolute offset, size)}"""
        if getattr(self, "_ext", None) is None:
            self._ext = {}
            if self.h["flags"] & FLAG_ADDRESSES and self.h["off_extensions"]:
                self.f.seek(self.h["off_extensions"])
                n = struct.unpack("<HH", self.f.read(4))[0]
                for _ in range(n):
                    tag = self.f.read(4).decode("ascii", "replace")
                    self._ext[tag] = struct.unpack("<II", self.f.read(8))
        return self._ext

    @property
    def has_addresses(self):
        return "ADDR" in self.extensions()

    @property
    def country(self):
        """the country the map lies in (ISO 3166-1 alpha-2, "DE"), "" if the file does not say"""
        off, size = self.extensions().get("CTRY", (0, 0))
        if size != 2:
            return ""
        self.f.seek(off)
        cc = self.f.read(2).decode("ascii", "replace")
        return cc if len(cc) == 2 and all("A" <= ch <= "Z" for ch in cc) else ""

    @property
    def has_places(self):
        return "PLAC" in self.extensions()

    def _addr_header(self):
        if getattr(self, "_ah", None):
            return self._ah
        base = self.extensions()["ADDR"][0]
        self.f.seek(base)
        v = struct.unpack("<BBBBBBBBBBBB", self.f.read(12))
        ah = dict(zip(("pos_shift", "pc_bits", "k_piece", "k_first", "k_s", "k_span", "k_len", "k_ppos",
                       "k_cnt", "k_cell", "k_sfxn", "k_sfxo"), v))
        n = struct.unpack("<H", self.f.read(2))[0]
        pcs = []
        for _ in range(n):
            l = self.f.read(1)[0]
            pcs.append(self.f.read(l).decode("utf-8"))
        ah["postcodes"] = pcs
        pos = self.f.tell() - base
        self.f.read((-pos) % 4)
        off_ti, off_search, off_blobs = struct.unpack("<III", self.f.read(12))
        ah["off_search"] = base + off_search
        ah["off_blobs"] = base + off_blobs
        W, H = self.h["tiles_w"], self.h["tiles_h"]
        self.f.seek(base + off_ti)
        ah["n_tiles"] = struct.unpack("<I", self.f.read(4))[0]
        nb = (W * H + 7) // 8
        ah["bitmap"] = self.f.read(nb)
        pad = (-(4 + nb)) % 4
        self.f.read(pad)
        nr = (nb + 63) // 64
        ah["rank"] = struct.unpack("<%dI" % nr, self.f.read(4 * nr))
        ah["off_offsets"] = base + off_ti + 4 + nb + pad + 4 * nr
        self._ah = ah
        return ah

    def _addr_blob(self, tx, ty):
        ah = self._addr_header()
        h = self.h
        cx, cy = tx - h["tile_x0"], ty - h["tile_y0"]
        if not (0 <= cx < h["tiles_w"] and 0 <= cy < h["tiles_h"]):
            return None
        c = cy * h["tiles_w"] + cx
        bm = ah["bitmap"]
        if not (bm[c >> 3] >> (c & 7)) & 1:
            return None
        k = ah["rank"][c >> 9]
        for b in range((c >> 3) & ~63, c >> 3):
            k += bin(bm[b]).count("1")
        k += bin(bm[c >> 3] & ((1 << (c & 7)) - 1)).count("1")
        self.f.seek(ah["off_offsets"] + 4 * k)
        o0, o1 = struct.unpack("<II", self.f.read(8))
        self.f.seek(ah["off_blobs"] + o0)
        return self.f.read(o1 - o0)

    def address_records(self, tx, ty):
        """raw records of a tile: (ranges, points)
        range: (piece_index, side, step, first, last, s_first, s_last, postcode, [(number, letter)])
               s in units; the letter list adds numbers like 12a at the position of 12
        point: (x, y, name_index or None, postcode, number_text)"""
        buf = self._addr_blob(tx, ty)
        if buf is None:
            return [], []
        ah = self._addr_header()
        nr, pos = read_varint(buf, 0)
        npt, pos = read_varint(buf, pos)
        br = BitReader(buf, pos * 8)
        unit = 1 << ah["pos_shift"]
        pcs = ah["postcodes"]
        ranges, points = [], []
        idx = 0
        pc = None
        for _ in range(nr):
            idx += br.eg(ah["k_piece"])
            side = br.bit()
            parity = br.bits(2)
            first = br.eg(ah["k_first"])
            s0 = br.eg(ah["k_s"])
            if parity == 0:
                step, last, s1 = 0, first, s0
            else:
                step = 2 if parity == 1 else 1
                last = first + step * (br.eg(ah["k_span"]) + 1)
                s1 = s0 + br.seg(ah["k_len"])
            pc = pc if br.bit() else pcs[br.bits(ah["pc_bits"])]
            sfx = []
            o = 0
            for _ in range(br.eg(ah["k_sfxn"])):
                o += br.eg(ah["k_sfxo"])
                letter = chr(br.bits(5) + 97) if br.bit() == 0 else chr(br.bits(8))
                sfx.append((first + o * step, letter))
            ranges.append((idx, side, step, first, last, s0 * unit, s1 * unit, pc, sfx))
        shift = self.tile_shift
        px, py = tx << shift, ty << shift
        nbits = self.h["name_index_bits"]
        for _ in range(npt):
            px += br.seg(ah["k_ppos"])
            py += br.seg(ah["k_ppos"])
            name = br.bits(nbits) if br.bit() else None
            pc = pc if br.bit() else pcs[br.bits(ah["pc_bits"])]
            n = br.eg(2)
            text = bytes(br.bits(8) for _ in range(n)).decode("utf-8", "replace")
            points.append((px, py, name, pc, text))
        return ranges, points

    def addresses_in_tile(self, tx, ty):
        """every house number of a tile:
            [(x, y, number_text, name_index, postcode, side, dir_x, dir_y)]
        x, y in mercator units. Ranges are expanded to interpolated positions on the road;
        side is 0/1 (which side of the road direction dir), None for individual points,
        which are stored at their own position."""
        ranges, points = self.address_records(tx, ty)
        out = []
        if ranges:
            pieces = self.read_tile(tx, ty)
            polys = {}
            for idx, side, step, first, last, s0, s1, pc, sfx in ranges:
                p = pieces[idx]
                if idx not in polys:
                    polys[idx] = _chord_polyline(p)
                poly = polys[idx]
                nums = [(n, "") for n in ([first] if step == 0 else range(first, last + 1, step))] + sfx
                for n, letter in nums:
                    s = s0 if last == first else s0 + (n - first) * (s1 - s0) / (last - first)
                    x, y, dx, dy = _point_at(poly, s)
                    out.append((x, y, str(n) + letter, p.name_index, pc, side, dx, dy))
        for x, y, name, pc, text in points:
            out.append((x, y, text, name, pc, None, 0.0, 0.0))
        return out

    def address_tiles(self):
        """tiles that carry address data"""
        if not self.has_addresses:
            return
        ah = self._addr_header()
        W = self.h["tiles_w"]
        for c in range(W * self.h["tiles_h"]):
            if (ah["bitmap"][c >> 3] >> (c & 7)) & 1:
                yield self.h["tile_x0"] + c % W, self.h["tile_y0"] + c // W

    def has_address_tile(self, tx, ty):
        if not self.has_addresses:
            return False
        ah = self._addr_header()
        cx, cy = tx - self.h["tile_x0"], ty - self.h["tile_y0"]
        if not (0 <= cx < self.h["tiles_w"] and 0 <= cy < self.h["tiles_h"]):
            return False
        c = cy * self.h["tiles_w"] + cx
        return bool((ah["bitmap"][c >> 3] >> (c & 7)) & 1)

    def street_names(self, prefix, limit=50):
        """street names (with addresses or roads) starting with prefix, sorted, unique.
        The first letter is tried as typed and capitalised."""
        out = []
        for pf in dict.fromkeys((prefix, prefix[:1].upper() + prefix[1:])):
            if not pf:
                continue
            target = pf.encode("utf-8")
            n = self.h["n_names"]
            lo, hi = 0, (n + 15) // 16 - 1
            while lo < hi:
                mid = (lo + hi + 1) // 2
                if self.name(mid * 16).encode("utf-8") < target:
                    lo = mid
                else:
                    hi = mid - 1
            i = lo * 16
            while i < n and len(out) < limit:
                nm = self.name(i).split(NAME_REF_SEP)[0]
                enc = nm.encode("utf-8")
                if enc.startswith(target):
                    if nm and nm not in out:
                        out.append(nm)
                elif enc > target:
                    break
                i += 1
        return sorted(out)[:limit]

    def _search_cells(self, label_index):
        ah = self._addr_header()
        bs = 16
        b = label_index // bs
        self.f.seek(ah["off_search"])
        nblocks = struct.unpack("<I", self.f.read(4))[0]
        self.f.seek(ah["off_search"] + 4 + 4 * b)
        o0, o1 = struct.unpack("<II", self.f.read(8))
        self.f.seek(ah["off_search"] + 4 + 4 * (nblocks + 1) + o0)
        br = BitReader(self.f.read(o1 - o0))
        for li in range(b * bs, label_index + 1):
            n = br.eg(ah["k_cnt"])
            cells = []
            prev = -1
            for _ in range(n):
                prev += br.eg(ah["k_cell"]) + 1
                cells.append(prev)
            if li == label_index:
                return cells
        return []

    def find_labels(self, name):
        """label indices whose street name equals name (binary search on block heads)"""
        target = name.encode("utf-8")
        n = self.h["n_names"]
        lo, hi = 0, (n + 15) // 16 - 1
        while lo < hi:                           # last block whose first label <= target
            mid = (lo + hi + 1) // 2
            if self.name(mid * 16).encode("utf-8") <= target:
                lo = mid
            else:
                hi = mid - 1
        out = []
        i = lo * 16
        while i < n:
            lab = self.name(i)
            nm = lab.split(NAME_REF_SEP)[0]
            enc = lab.encode("utf-8")
            if nm == name:
                out.append(i)
            elif enc > target and not enc.startswith(target):
                break
            i += 1
        return out

    def search(self, street, number=None, postcode=None):
        """find addresses: [(lon, lat, street_label, number_text, postcode)]"""
        if not self.has_addresses:
            return []
        res = []
        W = self.h["tiles_w"]
        for li in self.find_labels(street):
            for c in self._search_cells(li):
                tx, ty = self.h["tile_x0"] + c % W, self.h["tile_y0"] + c // W
                for x, y, text, name, pc, *_ in self.addresses_in_tile(tx, ty):
                    if name != li:
                        continue
                    if number is not None and norm_number(text) != norm_number(number):
                        continue
                    if postcode and pc != postcode:
                        continue
                    lon, lat = merc_to_lonlat(x, y, self.bits)
                    res.append((lon, lat, self.name(li).split(NAME_REF_SEP)[0], text, pc))
        return res


PLACE_TYPES = ["city", "town", "village"]


def _read_index(f, base, off_ti, W, H):
    """tile index (bitmap, rank, offsets position) of an extension section"""
    f.seek(base + off_ti)
    n = struct.unpack("<I", f.read(4))[0]
    nb = (W * H + 7) // 8
    bitmap = f.read(nb)
    pad = (-(4 + nb)) % 4
    nr = (nb + 63) // 64
    f.read(pad)
    rank = struct.unpack("<%dI" % nr, f.read(4 * nr))
    return {"n": n, "bitmap": bitmap, "rank": rank, "off_offsets": base + off_ti + 4 + nb + pad + 4 * nr}


def _index_lookup(f, ix, h, tx, ty):
    """(rank k) of tile in an index, or None"""
    cx, cy = tx - h["tile_x0"], ty - h["tile_y0"]
    if not (0 <= cx < h["tiles_w"] and 0 <= cy < h["tiles_h"]):
        return None
    c = cy * h["tiles_w"] + cx
    bm = ix["bitmap"]
    if not (bm[c >> 3] >> (c & 7)) & 1:
        return None
    k = ix["rank"][c >> 9]
    for b in range((c >> 3) & ~63, c >> 3):
        k += bin(bm[b]).count("1")
    return k + bin(bm[c >> 3] & ((1 << (c & 7)) - 1)).count("1")


def _places_header(m):
    if getattr(m, "_ph", None):
        return m._ph
    base = m.extensions()["PLAC"][0]
    m.f.seek(base)
    k_pos, type_bits, _ = struct.unpack("<BBH", m.f.read(4))
    off_ti, off_search, off_blobs = struct.unpack("<III", m.f.read(12))
    ph = {"k_pos": k_pos, "type_bits": type_bits, "base": base, "off_search": base + off_search,
          "off_blobs": base + off_blobs}
    ph["index"] = _read_index(m.f, base, off_ti, m.h["tiles_w"], m.h["tiles_h"])
    m._ph = ph
    return ph


def places_in_tile(m, tx, ty):
    """[(x, y, type_name, name)] of a tile (mercator units)"""
    if not m.has_places:
        return []
    ph = _places_header(m)
    k = _index_lookup(m.f, ph["index"], m.h, tx, ty)
    if k is None:
        return []
    m.f.seek(ph["index"]["off_offsets"] + 4 * k)
    o0, o1 = struct.unpack("<II", m.f.read(8))
    m.f.seek(ph["off_blobs"] + o0)
    buf = m.f.read(o1 - o0)
    n, pos = read_varint(buf, 0)
    br = BitReader(buf, pos * 8)
    px, py = tx << m.tile_shift, ty << m.tile_shift
    out = []
    for _ in range(n):
        px += br.seg(ph["k_pos"])
        py += br.seg(ph["k_pos"])
        t = br.bits(ph["type_bits"])
        name = m.name(br.bits(m.h["name_index_bits"]))
        out.append((px, py, PLACE_TYPES[t] if t < len(PLACE_TYPES) else "place", name))
    return out


def find_places(m, name):
    """places called name: [(lon, lat, type_name, name)]"""
    if not m.has_places:
        return []
    ph = _places_header(m)
    m.f.seek(ph["off_search"])
    n = struct.unpack("<I", m.f.read(4))[0]
    out = []
    W = m.h["tiles_w"]
    for li in m.find_labels(name):
        lo, hi = 0, n                       # binary search on name index (8-byte records)
        while lo < hi:
            mid = (lo + hi) // 2
            m.f.seek(ph["off_search"] + 4 + 8 * mid)
            if struct.unpack("<I", m.f.read(4))[0] < li:
                lo = mid + 1
            else:
                hi = mid
        while lo < n:
            m.f.seek(ph["off_search"] + 4 + 8 * lo)
            nidx, cell = struct.unpack("<II", m.f.read(8))
            if nidx != li:
                break
            tx, ty = m.h["tile_x0"] + cell % W, m.h["tile_y0"] + cell // W
            for x, y, t, nm in places_in_tile(m, tx, ty):
                if nm == name:
                    lon, lat = merc_to_lonlat(x, y, m.bits)
                    out.append((lon, lat, t, nm))
            lo += 1
    return out


MiniMap.places_in_tile = places_in_tile
MiniMap.find_places = find_places


def _chord_polyline(piece):
    pts = [piece.start] + [(x, y) for _, x, y, _ in piece.elements]
    sag = [0.0] + [s for _, _, _, s in piece.elements]
    cum = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(x1 - x0, y1 - y0))
    return pts, cum, sag


def norm_number(text):
    """house numbers compare without spaces and case: '6 A' == '6a'"""
    return str(text).replace(" ", "").lower()


def _point_at(poly, s):
    """point at distance s along the chord polyline (clamped), moved onto the element's arc
    (as drawn: offset 4 s t (1 - t) along the normal), with the unit road direction there"""
    pts, cum, sag = poly
    s = max(0.0, s)
    for i in range(1, len(pts)):
        if s <= cum[i] or i == len(pts) - 1:
            seg = cum[i] - cum[i - 1]
            t = 0.0 if seg == 0 else min(1.0, (s - cum[i - 1]) / seg)
            dx = pts[i][0] - pts[i - 1][0]
            dy = pts[i][1] - pts[i - 1][1]
            L = math.hypot(dx, dy) or 1.0
            nx, ny = -dy / L, dx / L
            off = 4.0 * sag[i] * t * (1.0 - t)
            slope = 4.0 * sag[i] * (1.0 - 2.0 * t) / L
            tx, ty = dx / L + nx * slope, dy / L + ny * slope
            tl = math.hypot(tx, ty)
            return (pts[i - 1][0] + t * dx + nx * off, pts[i - 1][1] + t * dy + ny * off, tx / tl, ty / tl)
    return float(pts[0][0]), float(pts[0][1]), 1.0, 0.0


def decode_tile(buf, h, tx, ty, max_class=255):
    nruns, pos = read_varint(buf, 0)
    runs = []
    for _ in range(nruns):
        cls = buf[pos]
        cnt, pos = read_varint(buf, pos + 1)
        runs.append((cls, cnt))
    br = BitReader(buf, pos * 8)
    shift = h["coord_bits"] - h["tile_level"]
    px, py = tx << shift, ty << shift
    ks, kc, kd, ka = h["k_start"], h["k_count"], h["k_delta"], h["k_sag"]
    nbits = h["name_index_bits"]
    has_ow = h["flags"] & FLAG_ONEWAY
    has_j = h["flags"] & FLAG_JUNCTIONS
    has_at = h["flags"] & FLAG_ATTRIBUTES
    out = []
    for cls, cnt in runs:
        if cls > max_class:
            break
        for _ in range(cnt):
            px += br.seg(ks)
            py += br.seg(ks)
            ow = br.bit() if has_ow else 0
            at = br.bits(ATTR_BITS) if has_at and br.bit() else 0
            name = br.bits(nbits) if br.bit() else None
            n = br.eg(kc) + 1
            P = (px, py)
            tan = None
            els = []
            nodes = [] if has_j else None
            for e in range(n):
                if br.bit() == 0:
                    typ = LINE
                elif e == 0:
                    typ = FREE_ARC
                else:
                    typ = TANGENT_ARC if br.bit() else FREE_ARC
                Q = (P[0] + br.seg(kd), P[1] + br.seg(kd))
                if typ == LINE:
                    s = 0
                elif typ == FREE_ARC:
                    u = br.eg(ka) + 1                   # zigzag(s) - 1 was stored
                    s = (u >> 1) if not (u & 1) else -((u + 1) >> 1)
                else:
                    s = tangent_sagitta(tan, P, Q)
                    if s is None:
                        raise ValueError("corrupt tangent arc")
                els.append((typ, Q[0], Q[1], s))
                if has_j:
                    nodes.append(bool(br.bit()) if e < n - 1 else True)
                if s:
                    tan = end_tangent(P, Q, s)
                else:
                    dx, dy = Q[0] - P[0], Q[1] - P[1]
                    c = math.hypot(dx, dy)
                    tan = (dx / c, dy / c)
                P = Q
            out.append(Piece(cls, name, ow, (px, py), els, nodes, at))
    return out


class MapSet:
    """several region files used together; each file is queried independently"""

    def __init__(self, paths, verify_crc=False):
        self.maps = [MiniMap(p, verify_crc) for p in paths]

    def covering(self, lon, lat):
        return [m for m in self.maps if m.tile_location(*m_tile(m, lon, lat)) is not None]

    def search(self, street, number=None, postcode=None):
        """address search over all region files: [(map, lon, lat, street, number, postcode)]"""
        return [(m,) + r for m in self.maps for r in m.search(street, number, postcode)]

    def find_places(self, name):
        return [(m,) + p for m in self.maps for p in m.find_places(name)]

    def street_names(self, prefix, limit=50):
        names = set()
        for m in self.maps:
            names.update(m.street_names(prefix, limit))
        return sorted(names)[:limit]

    def pieces_in_bbox(self, lon0, lat0, lon1, lat1, max_class=255):
        out = []
        for m in self.maps:
            b = m.bbox_lonlat
            if b[0] > lon1 or b[2] < lon0 or b[1] > lat1 or b[3] < lat0:
                continue
            out.extend((m, p) for p in m.pieces_in_bbox(lon0, lat0, lon1, lat1, max_class))
        return out


def m_tile(m, lon, lat):
    x, y = lonlat_to_merc(lon, lat, m.bits)
    return int(x) >> m.tile_shift, int(y) >> m.tile_shift


# ---------------------------------------------------------------- CLI

def _cmd_info(paths):
    for p in paths:
        m = MiniMap(p, verify_crc=True)
        h = m.h
        lat = (m.bbox_lonlat[1] + m.bbox_lonlat[3]) / 2
        print(f"{p}: region '{m.region_id}', country {m.country or 'not given'}, {h['file_size'] / 1024:.1f} KiB, CRC ok")
        print(f"  grid {unit_metres(lat, m.bits):.2f} m (coord_bits {m.bits}), tile level {m.tile_level} "
              f"({unit_metres(lat, m.bits) * (1 << m.tile_shift) / 1000:.2f} km), "
              f"{m.n_tiles} tiles in {h['tiles_w']}x{h['tiles_h']}, max overhang {h['max_overhang']}")
        print(f"  {h['n_pieces']} pieces, {h['n_names']} names, one-way bits: "
              f"{'yes' if h['flags'] & FLAG_ONEWAY else 'no'}, piece attributes: "
              f"{'yes' if h['flags'] & FLAG_ATTRIBUTES else 'no'}")
        print("  bbox lon/lat %.5f %.5f %.5f %.5f" % m.bbox_lonlat)
        if h["data_timestamp"]:
            import time
            print("  OSM data", time.strftime("%Y-%m-%d %H:%M UTC", time.gmtime(h["data_timestamp"])))


def _cmd_verify(paths):
    for p in paths:
        m = MiniMap(p, verify_crc=True)
        n = 0
        names = set()
        for t in m.tiles():
            for pc in m.read_tile(*t):
                n += 1
                if pc.name_index is not None:
                    names.add(pc.name_index)
        for i in names:
            m.name(i)
        assert n == m.h["n_pieces"], (n, m.h["n_pieces"])
        print(f"{p}: CRC ok, {n} pieces and {len(names)} names decoded")


def _cmd_geojson(paths, out, bbox):
    import json
    ms = MapSet(paths, verify_crc=True)
    feats = []
    for m in ms.maps:
        if bbox:
            items = [(m, p) for p in m.pieces_in_bbox(*bbox)]
        else:
            items = [(m, p) for t in m.tiles() for p in m.read_tile(*t)]
        for mm, pc in items:
            name, ref = mm.name_and_ref(pc.name_index)
            feats.append({"type": "Feature",
                          "properties": {"class": pc.class_name, "name": name, "ref": ref,
                                         "oneway": pc.oneway, "region": mm.region_id,
                                         "attributes": [n for b, n in ATTR_NAMES if pc.attr & b]},
                          "geometry": {"type": "LineString",
                                       "coordinates": [[round(x, 7), round(y, 7)] for x, y in pc.lonlat(mm)]}})
    with open(out, "w") as f:
        json.dump({"type": "FeatureCollection", "features": feats}, f)
    print(f"wrote {len(feats)} features to {out}")


def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description="minimap reader")
    ap.add_argument("command", choices=["info", "verify", "geojson", "search"])
    ap.add_argument("files", nargs="+")
    ap.add_argument("-o", "--output", default="out.geojson")
    ap.add_argument("--bbox")
    ap.add_argument("--street")
    ap.add_argument("--number")
    ap.add_argument("--postcode")
    a = ap.parse_args(argv)
    if a.command == "info":
        _cmd_info(a.files)
    elif a.command == "verify":
        _cmd_verify(a.files)
    elif a.command == "search":
        ms = MapSet(a.files)
        if not a.number:
            for m, lon, lat, t, nm in ms.find_places(a.street):
                print(f"{nm} ({t}, {m.region_id})  {lat:.6f} N {lon:.6f} E")
        res = ms.search(a.street, a.number, a.postcode)
        for m, lon, lat, st, num, pc in res:
            print(f"{st} {num}, {pc or '-'}  ({m.region_id})  {lat:.6f} N {lon:.6f} E")
        if not res:
            print("no match; streets starting like that:", ", ".join(ms.street_names(a.street, 10)) or "none")
    else:
        _cmd_geojson(a.files, a.output, tuple(map(float, a.bbox.split(","))) if a.bbox else None)


if __name__ == "__main__":
    main(sys.argv[1:])

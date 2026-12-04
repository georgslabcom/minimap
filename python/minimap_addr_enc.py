"""minimap encoder part for house numbers (optional address section, format 1.1).

Addresses with a plain number (e.g. "12") and a street that exists in the file are
stored as anchored ranges along a road piece: first/last number, odd/even/all, start
and end position along the piece. The encoder splits ranges so that every real house
is placed within --addr-error metres of its true position on the road.
Everything else ("12a", "12-14", addr:place villages, no road nearby) is stored as an
individual point with its number text.
"""
import bisect
import collections
import re
import struct

import numpy as np

from minimap_common import NAME_REF_SEP, BitWriter, best_k, eg_len, varint, zigzag

PARITY_SINGLE, PARITY_STEP2, PARITY_ALL = 0, 1, 2


def parse_number(s):
    """'12' -> (12, ''), '12a' / '12 A' -> (12, 'a'/'A'); anything else -> None"""
    m = re.fullmatch(r"\s*(\d{1,6})\s*([A-Za-z]?)\s*", s)
    return (int(m.group(1)), m.group(2)) if m else None


def piece_polyline(fit):
    """element end points (chord polyline) of a fitted piece, int64 (n,2)"""
    start, els = fit
    pts = [start]
    x, y = start
    for _, dx, dy, _ in els:
        x += dx
        y += dy
        pts.append((x, y))
    return np.array(pts, dtype=np.float64)


def _project(points, A, B, cum):
    """project points (m,2) on segments A->B (S,2); returns per point:
    best segment, distance, position along the polyline, side (cross > 0)"""
    AB = B - A
    L2 = (AB * AB).sum(1)
    L2[L2 == 0] = 1e-12
    AP = points[:, None, :] - A[None, :, :]
    t = np.clip((AP * AB[None]).sum(2) / L2[None], 0, 1)
    proj = A[None] + t[..., None] * AB[None]
    d = np.sqrt(((points[:, None, :] - proj) ** 2).sum(2))
    j = d.argmin(1)
    r = np.arange(len(points))
    s = cum[j] + t[r, j] * np.sqrt(L2[j])
    cross = AB[j, 0] * AP[r, j, 1] - AB[j, 1] * AP[r, j, 0]
    return j, d[r, j], s, cross > 0


def fit_ranges(items, limit_q, taken=frozenset()):
    """items: [(number, s_q)] for one (piece, side, postcode), s in quantised units.
    taken: real numbers of the same street stored elsewhere; a range never implies one
    of them (otherwise a search would find that number twice).
    returns runs [(first, last, step, s_first, s_last, n_real)]"""
    items = sorted(dict(sorted(items, reverse=True)).items())     # unique numbers
    runs = []
    i = 0
    n = len(items)
    while i < n:
        best = i
        for j in range(i + 1, n):
            n0, s0 = items[i]
            n1, s1 = items[j]
            step = 2 if all((nm - n0) % 2 == 0 for nm, _ in items[i:j + 1]) else 1
            if taken and any(v in taken for v in range(n0 + step, n1, step)):
                break
            ok = True
            for nm, sm in items[i + 1:j]:
                pred = s0 + (nm - n0) * (s1 - s0) / (n1 - n0)
                if abs(round(pred) - sm) > limit_q:
                    ok = False
                    break
            if not ok:
                break
            best = j
        seg = items[i:best + 1]
        n0, s0 = seg[0]
        n1, s1 = seg[-1]
        if len(seg) == 1:
            step = 0
        else:
            step = 2 if all((nm - n0) % 2 == 0 for nm, _ in seg) else 1
        runs.append((n0, n1, step, s0, s1, len(seg)))
        i = best + 1
    return runs


def build(addresses, pieces, fits, tile_order, bits, tile_shift, unit_m, region_contains,
          limit_m=100.0, attach_m=100.0, pos_shift=3):
    """returns an AddressData with ranges/points per tile and new labels.
    addresses: [(lon, lat, number_text, street, place, postcode)]
    tile_order: {tile: [piece k in stored order]}"""
    from minimap_common import lonlat_to_merc
    unit = float(1 << pos_shift)
    limit_q = limit_m / unit_m / unit
    attach = attach_m / unit_m

    # piece -> (tile, index in tile), polylines grouped by street name
    where = {}
    for tile, ks in tile_order.items():
        for i, k in enumerate(ks):
            where[k] = (tile, i)
    segs = collections.defaultdict(lambda: ([], [], [], []))      # name -> A, B, cum, k
    for k in where:
        label = pieces[k][2]
        if not label:
            continue
        name = label.split(NAME_REF_SEP)[0]
        if not name:
            continue
        P = piece_polyline(fits[k])
        if len(P) < 2:
            continue
        d = np.sqrt(((P[1:] - P[:-1]) ** 2).sum(1))
        cum = np.concatenate([[0.0], np.cumsum(d)[:-1]])
        a, b, c, kk = segs[name]
        a.append(P[:-1]); b.append(P[1:]); c.append(cum); kk.append(np.full(len(d), k))
    segs = {n: tuple(np.concatenate(v) for v in vals) for n, vals in segs.items()}

    # dedupe: identical addresses, and copies without postcode of an address that also
    # exists with a postcode within 150 m (common in OSM: node + building)
    with_pc = collections.defaultdict(list)
    for lon, lat, hn, street, place, pc in addresses:
        if pc:
            with_pc[(street or place, hn.strip())].append((lon, lat))
    seen = set()
    by_street = collections.defaultdict(list)
    points = []                # (x, y, text, name, postcode)
    stats = collections.Counter()
    # region test for all addresses at once (one call per outline, not per address)
    inside = None
    if region_contains is not None:
        if hasattr(region_contains, "many"):
            inside = region_contains.many(np.array([a[0] for a in addresses], dtype=np.float64),
                                          np.array([a[1] for a in addresses], dtype=np.float64))
        else:
            inside = [region_contains(a[0], a[1]) for a in addresses]
    for ai, (lon, lat, hn, street, place, pc) in enumerate(addresses):
        key = (street or place, pc, hn.strip())
        if key in seen:
            stats["duplicate"] += 1
            continue
        seen.add(key)
        if not pc and any(abs(lon - a) < 0.0025 and abs(lat - b) < 0.0014
                          for a, b in with_pc.get((street or place, hn.strip()), ())):
            stats["duplicate without postcode"] += 1
            continue
        if inside is not None and not inside[ai]:
            stats["outside region"] += 1
            continue
        x, y = lonlat_to_merc(lon, lat, bits)
        num = parse_number(hn)
        if street and num is not None and street in segs:
            by_street[street].append((x, y, num, pc, hn))
        else:
            stats["point: " + ("irregular number" if num is None else
                               ("no street (addr:place)" if not street else "street not in file"))] += 1
            points.append((x, y, hn.strip(), street or place or "", pc))

    groups = collections.defaultdict(list)      # (k, side, pc) -> [(num, s_q)]
    for street, lst in by_street.items():
        A, B, cum, kk = segs[street]
        xy = np.array([(a[0], a[1]) for a in lst])
        for c0 in range(0, len(lst), 256):
            j, d, s, side = _project(xy[c0:c0 + 256], A, B, cum)
            for m in range(len(j)):
                x, y, num, pc, hn = lst[c0 + m]
                if d[m] > attach:
                    stats["point: no road within %d m" % attach_m] += 1
                    points.append((x, y, hn.strip(), street, pc))
                    continue
                k = int(kk[j[m]])
                groups[(k, int(side[m]), pc)].append((num[0], num[1], int(round(s[m] / unit)), x, y, hn))

    # real plain numbers per street over all groups (pieces, sides, postcodes)
    street_of = {}
    for name, (A, B, cum, kk) in segs.items():
        for k in set(kk.tolist()):
            street_of[int(k)] = name
    real = collections.defaultdict(collections.Counter)   # plain numbers, incl. houses stored as points
    for street, lst in by_street.items():
        for b in {a[2][0] for a in lst if not a[2][1]}:
            real[street][b] += 1
    claimed = collections.defaultdict(set)                # plain numbers created from 12a-only anchors

    polys = {}

    def _xy_at(k, sp):
        """point at distance sp (grid units) along piece k's chord polyline"""
        if k not in polys:
            P = piece_polyline(fits[k])
            d = np.sqrt(((P[1:] - P[:-1]) ** 2).sum(1))
            polys[k] = (P.tolist(), np.concatenate([[0.0], np.cumsum(d)]).tolist())
        P, cum = polys[k]
        sp = min(max(sp, 0.0), cum[-1])
        i = min(bisect.bisect_right(cum, sp), len(P) - 1)
        seg = cum[i] - cum[i - 1]
        t = 0.0 if seg == 0 else (sp - cum[i - 1]) / seg
        return (P[i - 1][0] + t * (P[i][0] - P[i - 1][0]), P[i - 1][1] + t * (P[i][1] - P[i - 1][1]))

    leftover = []
    # ranges per tile
    tile_ranges = collections.defaultdict(list)
    fabricated = 0
    for (k, side, pc), items in groups.items():
        street = street_of[k]
        plain = [(b, sq) for b, sfx, sq, *_ in items if not sfx]
        bases = {b for b, _ in plain}
        # numbers that only exist with a letter (12a, 12b) may anchor a range with their
        # base, but only if that plain number exists nowhere on the street
        extra = {}
        for b, sfx, sq, *_ in items:
            if sfx and b not in bases and real[street][b] == 0 and b not in claimed[street] and b not in extra:
                extra[b] = sq
        claimed[street].update(extra)
        anchors = plain + list(extra.items())
        tile, idx = where[k]
        own = collections.Counter(bases)
        taken = {b for b, c in (real[street] - own).items() if c > 0} | (claimed[street] - set(extra))
        runs = fit_ranges(anchors, limit_q, taken)
        sfx_left = [it for it in items if it[1]]
        for first, last, step, s0, s1, nreal in runs:
            sfx = []
            rest = []
            for b, letter, sq, x, y, hn in sfx_left:
                inside = first <= b <= last and (step == 0 and b == first or step and (b - first) % step == 0)
                if inside:
                    pred = s0 if last == first else s0 + (b - first) * (s1 - s0) / (last - first)
                    inside = abs(pred - sq) <= limit_q
                if inside:
                    sfx.append((b, letter))
                else:
                    rest.append((b, letter, sq, x, y, hn))
            sfx_left = rest
            sfx = sorted(set(sfx))
            tile_ranges[tile].append([idx, s0, side, first, last, step, s1, pc, k, sfx])
            stats["in ranges"] += nreal + len(sfx)
            if step:
                fabricated += (abs(last - first) // step + 1) - len({b for b, _ in plain if first <= b <= last})
        for b, letter, sq, x, y, hn in sfx_left:
            leftover.append((street, pc, b, letter, _xy_at(k, sq * unit), x, y, hn))

    # second pass: a letter number may join any range of its street and postcode that
    # contains its base number, if the base's position is within the limit
    by_base = collections.defaultdict(list)
    wanted = {(street, pc, b) for street, pc, b, *_ in leftover}    # only bases someone asks for
    for tile, rl in tile_ranges.items():
        for r in rl:
            idx, s0, side, first, last, step, s1, pc, k, sfx = r
            nums = [first] if step == 0 else range(first, last + 1, step)
            for b in nums:
                if (street_of[k], pc, b) not in wanted:
                    continue
                sp = s0 if last == first else s0 + (b - first) * (s1 - s0) / (last - first)
                by_base[(street_of[k], pc, b)].append((r, _xy_at(k, sp * unit)))
    for street, pc, b, letter, (qx, qy), x, y, hn in leftover:
        best = None
        for r, (px, py) in by_base.get((street, pc, b), ()):
            d = ((px - qx) ** 2 + (py - qy) ** 2) ** 0.5
            if d <= limit_q * unit and (best is None or d < best[0]):
                best = (d, r)
        if best:
            best[1][9].append((b, letter))
            stats["in ranges"] += 1
        else:
            stats["point: letter number without a range in reach"] += 1
            points.append((x, y, hn.strip(), street, pc))
    for rl in tile_ranges.values():
        for r in rl:
            r[9] = tuple(sorted(set(r[9])))
    stats["ranges"] = sum(len(v) for v in tile_ranges.values())
    stats["plain numbers implied by ranges but not in OSM"] = fabricated

    tile_points = collections.defaultdict(list)
    for x, y, text, name, pc in points:
        tile_points[(int(x) >> tile_shift, int(y) >> tile_shift)].append((int(round(x)), int(round(y)), text, name, pc))
    new_labels = {p[3] for p in points if p[3]}
    postcodes = sorted({g[2] for g in groups} | {p[4] for p in points})
    return AddressData(tile_ranges, tile_points, new_labels, postcodes, pos_shift, stats)


class AddressData:
    def __init__(self, tile_ranges, tile_points, new_labels, postcodes, pos_shift, stats):
        self.tile_ranges = tile_ranges
        self.tile_points = tile_points
        self.new_labels = new_labels
        self.postcodes = postcodes
        self.pos_shift = pos_shift
        self.stats = stats

    def tiles(self):
        return set(self.tile_ranges) | set(self.tile_points)

    def write(self, grid, lab_idx, name_bits, n_names, block_size, tile_shift, piece_labels):
        """section bytes. grid = (tx0, ty0, W, H). piece_labels: k -> label"""
        from minimap_encode import hilbert
        tx0, ty0, W, H = grid
        pc_idx = {p: i for i, p in enumerate(self.postcodes)}
        pc_bits = max(1, (len(self.postcodes) - 1).bit_length()) if self.postcodes else 0

        # order + collect symbols for k choice
        sym = collections.defaultdict(list)
        for tile, rl in self.tile_ranges.items():
            rl.sort()
            prev = 0
            for idx, s0, side, first, last, step, s1, pc, k, sfx in rl:
                sym["sfxn"].append(len(sfx))
                po = 0
                for b, letter in sfx:
                    o = (b - first) // step if step else 0
                    sym["sfxo"].append(o - po)
                    po = o
                sym["piece"].append(idx - prev)
                prev = idx
                sym["first"].append(first)
                sym["s"].append(s0)
                if step:
                    sym["span"].append(abs(last - first) // step - 1)
                    sym["len"].append(zigzag(s1 - s0))
        for tile, pl in self.tile_points.items():
            ox, oy = tile[0] << tile_shift, tile[1] << tile_shift
            pl.sort(key=lambda p: hilbert(p[0] - ox, p[1] - oy, tile_shift))
            px, py = ox, oy
            for x, y, text, name, pc in pl:
                sym["ppos"] += [zigzag(x - px), zigzag(y - py)]
                px, py = x, y
        ks = {n: best_k(sym[n]) for n in ("piece", "first", "s", "span", "len", "ppos", "sfxn", "sfxo")}

        blobs = {}
        for tile in self.tiles():
            rl = self.tile_ranges.get(tile, [])
            pl = self.tile_points.get(tile, [])
            bw = BitWriter()
            prev = 0
            prev_pc = None
            for idx, s0, side, first, last, step, s1, pc, k, sfx in rl:
                bw.eg(idx - prev, ks["piece"])
                prev = idx
                bw.bits(side, 1)
                bw.bits({0: PARITY_SINGLE, 2: PARITY_STEP2, 1: PARITY_ALL}[step], 2)
                bw.eg(first, ks["first"])
                bw.eg(s0, ks["s"])
                if step:
                    bw.eg((last - first) // step - 1, ks["span"])
                    bw.seg(s1 - s0, ks["len"])
                prev_pc = _write_pc(bw, pc, prev_pc, pc_idx, pc_bits)
                bw.eg(len(sfx), ks["sfxn"])
                po = 0
                for b, letter in sfx:
                    o = (b - first) // step if step else 0
                    bw.eg(o - po, ks["sfxo"])
                    po = o
                    if "a" <= letter <= "z":
                        bw.bits(0, 1)
                        bw.bits(ord(letter) - 97, 5)
                    else:
                        bw.bits(1, 1)
                        bw.bits(ord(letter), 8)
            ox, oy = tile[0] << tile_shift, tile[1] << tile_shift
            px, py = ox, oy
            for x, y, text, name, pc in pl:
                bw.seg(x - px, ks["ppos"])
                bw.seg(y - py, ks["ppos"])
                px, py = x, y
                if name:
                    bw.bits(1, 1)
                    bw.bits(lab_idx[name], name_bits)
                else:
                    bw.bits(0, 1)
                prev_pc = _write_pc(bw, pc, prev_pc, pc_idx, pc_bits)
                t = text.encode("utf-8")[:255]
                bw.eg(len(t), 2)
                for ch in t:
                    bw.bits(ch, 8)
            blobs[tile] = varint(len(rl)) + varint(len(pl)) + bw.getbytes()

        # tile index (same grid as the road tiles)
        cells = sorted(((t[1] - ty0) * W + (t[0] - tx0), t) for t in blobs)
        idx = _tile_index(cells, blobs, W, H)

        # search index: label -> cells with ranges (via piece label) or points
        lab_cells = collections.defaultdict(set)
        for tile, rl in self.tile_ranges.items():
            c = (tile[1] - ty0) * W + (tile[0] - tx0)
            for r in rl:
                lab_cells[lab_idx[piece_labels[r[8]]]].add(c)
        for tile, pl in self.tile_points.items():
            c = (tile[1] - ty0) * W + (tile[0] - tx0)
            for p in pl:
                if p[3]:
                    lab_cells[lab_idx[p[3]]].add(c)
        allc = [len(v) for v in lab_cells.values()]
        deltas = []
        for v in lab_cells.values():
            v = sorted(v)
            deltas.append(v[0])
            deltas += [b - a - 1 for a, b in zip(v, v[1:])]
        k_cnt, k_cell = best_k(allc), best_k(deltas)
        nblocks = (n_names + block_size - 1) // block_size
        sblocks = []
        for b in range(nblocks):
            bw = BitWriter()
            for li in range(b * block_size, min((b + 1) * block_size, n_names)):
                v = sorted(lab_cells.get(li, ()))
                bw.eg(len(v), k_cnt)
                prev = -1
                for c in v:
                    bw.eg(c - prev - 1, k_cell)
                    prev = c
            sblocks.append(bw.getbytes())
        soffs = [0]
        for sb in sblocks:
            soffs.append(soffs[-1] + len(sb))

        head = bytearray()
        head += struct.pack("<BBBBBBBBBBBB", self.pos_shift, pc_bits, ks["piece"], ks["first"], ks["s"],
                            ks["span"], ks["len"], ks["ppos"], k_cnt, k_cell, ks["sfxn"], ks["sfxo"])
        head += struct.pack("<H", len(self.postcodes))
        for p in self.postcodes:
            b = p.encode("utf-8")[:255]
            head += bytes([len(b)]) + b
        while len(head) % 4:
            head.append(0)
        # layout: head | u32 off_tile_index | u32 off_search | u32 off_blobs (relative to section start)
        fixed = 12
        off_ti = len(head) + fixed
        off_search = off_ti + len(idx)
        search = struct.pack("<I", nblocks) + struct.pack("<%dI" % len(soffs), *soffs) + b"".join(sblocks)
        off_blobs = off_search + len(search)
        out = bytes(head) + struct.pack("<III", off_ti, off_search, off_blobs) + idx + search \
            + b"".join(blobs[t] for _, t in cells)
        sizes = {"ranges+points (tiles)": sum(len(b) for b in blobs.values()), "tile index": len(idx),
                 "search index": len(search), "postcodes+header": len(head) + fixed}
        return out, sizes


def _write_pc(bw, pc, prev_pc, pc_idx, pc_bits):
    if pc == prev_pc:
        bw.bits(1, 1)
    else:
        bw.bits(0, 1)
        bw.bits(pc_idx[pc], pc_bits)
    return pc


def _tile_index(cells, blobs, W, H):
    bitmap = bytearray((W * H + 7) // 8)
    for c, _ in cells:
        bitmap[c >> 3] |= 1 << (c & 7)
    idx = bytearray(struct.pack("<I", len(cells)))
    idx += bitmap
    while len(idx) % 4:
        idx.append(0)
    acc = 0
    ranks = []
    for b0 in range(0, len(bitmap), 64):
        ranks.append(acc)
        acc += sum(bin(x).count("1") for x in bitmap[b0:b0 + 64])
    idx += struct.pack("<%dI" % len(ranks), *ranks)
    off = 0
    offs = []
    for _, t in cells:
        offs.append(off)
        off += len(blobs[t])
    offs.append(off)
    idx += struct.pack("<%dI" % len(offs), *offs)
    return bytes(idx)

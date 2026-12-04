#!/usr/bin/env python3
"""minimap encoder: OpenStreetMap .osm.pbf  ->  .mmap (one file per region)

    python3 minimap_encode.py hamburg.osm.pbf hamburg.mmap --region-id hamburg --country DE \
            --poly hamburg.poly --tol 2.0

Requirements: pyosmium, numpy, shapely  (the reader needs none of these)

Pipeline
  1. read drivable highways (name, ref, oneway, attributes: roundabout, access, tunnel)
  2. project to integer Web Mercator (2**coord_bits world), merge ways into chains
  3. clip to the region outline (.poly or bbox) so neighbouring files meet exactly
  4. split chains into pieces at tile borders (a piece starts inside its tile)
  5. fit each piece with lines / tangent arcs / free arcs within --tol metres,
     simulating the decoder exactly
  6. write header, tile index, name table, tile data (see FORMAT.md)
"""
import argparse
import collections
import math
import os
import pickle
import struct
import sys
import time
import zlib
from multiprocessing import Pool

import numpy as np
import osmium
import osmium.filter
import shapely
import shapely.prepared
import calendar
from shapely.geometry import LineString, Polygon, MultiPolygon, box

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from minimap_common import (  # noqa: E402
    ATTR_BITS, ATTR_NAMES, ATTR_NO_THROUGH, ATTR_ROUNDABOUT, ATTR_TUNNEL,
    CLASSES, CLASS_ID, FLAG_ADDRESSES, FLAG_ATTRIBUTES, FLAG_EXTENSIONS, FLAG_JUNCTIONS, FLAG_ONEWAY, FLAG_TILE_EXTENTS, HEADER_FMT, HEADER_SIZE, MAGIC, NAME_BLOCK_SIZE,
    NAME_REF_SEP, VERSION, EARTH_CIRCUMFERENCE_M, MAX_U, BitWriter, arc_flatten,
    best_k, canonical_codes, end_tangent, eg_len, huffman_lengths, lonlat_to_merc, pack_extensions,
    merc_to_lonlat, tangent_sagitta, unit_metres, varint, zigzag,
)

# ---------------------------------------------------------------- OSM input


# OSM access values that keep through traffic out. Everything else, and no tag, is open.
NO_THROUGH_VALUES = frozenset(("no", "private", "destination", "delivery", "customers", "agricultural",
                               "forestry", "permit", "military", "emergency"))


def way_attributes(tags):
    """the attribute bits of a way (FORMAT.md 3.3)"""
    at = 0
    if tags.get("junction") in ("roundabout", "circular"):
        at |= ATTR_ROUNDABOUT
    for key in ("motorcar", "motor_vehicle", "vehicle", "access"):    # the most specific tag decides
        v = tags.get(key)
        if v is not None:
            if v in NO_THROUGH_VALUES:
                at |= ATTR_NO_THROUGH
            break
    if tags.get("tunnel") in ("yes", "true", "1"):                    # not a passage through a building
        at |= ATTR_TUNNEL
    return at


class RoadHandler(osmium.SimpleHandler):
    def __init__(self, classes, addresses=False):
        super().__init__()
        self.classes = classes
        # (class, label, mode, [(lon, lat), ...]). mode = one-way bit | attributes << 1: one
        # value all the way to write_file, so that ways are joined only if both agree
        self.ways = []
        self.addresses = [] if addresses else None   # (lon, lat, number, street, place, postcode)
        self.place_types = {}                         # OSM place value -> type code
        self.places = []                              # (lon, lat, type code, name)

    def _addr(self, tags, lon, lat):
        self.addresses.append((lon, lat, tags.get("addr:housenumber"), tags.get("addr:street") or "",
                               tags.get("addr:place") or "", tags.get("addr:postcode") or ""))

    def node(self, n):
        if self.place_types:
            p = n.tags.get("place")
            if p in self.place_types and n.tags.get("name"):
                self.places.append((n.location.lon, n.location.lat, self.place_types[p], n.tags.get("name")))
        if self.addresses is not None and "addr:housenumber" in n.tags:
            self._addr(n.tags, n.location.lon, n.location.lat)

    def way(self, w):
        if self.addresses is not None and "addr:housenumber" in w.tags:
            try:
                pts = [(n.lon, n.lat) for n in w.nodes]
                if len(pts) > 1 and pts[0] == pts[-1]:
                    pts = pts[:-1]
                self._addr(w.tags, sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
            except osmium.InvalidLocationError:
                pass
        hw = w.tags.get("highway")
        if hw not in self.classes or w.tags.get("area") == "yes":
            return
        # nodes missing from the extract (outside its outline): split the way there, so no
        # segment jumps over the gap
        runs, cur = [], []
        for n in w.nodes:
            if n.location.valid():
                cur.append((n.lon, n.lat))
            else:
                if len(cur) >= 2:
                    runs.append(cur)
                cur = []
        if len(cur) >= 2:
            runs.append(cur)
        if not runs:
            return
        name = w.tags.get("name") or ""
        ref = w.tags.get("ref") or ""
        label = name + (NAME_REF_SEP + ref if ref else "")
        ow = w.tags.get("oneway")
        rev = False
        if ow in ("yes", "1", "true"):
            oneway = 1
        elif ow in ("-1", "reverse"):
            oneway = 1
            rev = True
        elif ow == "no":
            oneway = 0
        else:
            oneway = 1 if (hw == "motorway" or w.tags.get("junction") == "roundabout") else 0
        for coords in runs:
            if rev:
                coords.reverse()
            self.ways.append((CLASS_ID[hw], label, oneway | way_attributes(w.tags) << 1, coords))


def read_timestamp(path):
    try:
        r = osmium.io.Reader(path, osmium.osm.osm_entity_bits.NOTHING)
        ts = r.header().get("osmosis_replication_timestamp")
        r.close()
        if ts:
            return calendar.timegm(time.strptime(ts.replace("Z", ""), "%Y-%m-%dT%H:%M:%S"))
    except Exception:
        pass
    return 0


def read_poly(path):
    """osmosis .poly file -> shapely (Multi)Polygon in lon/lat"""
    polys, holes = [], []
    with open(path) as f:
        lines = [l.strip() for l in f]
    i = 1                                    # first line: file name
    while i < len(lines):
        if lines[i] == "END":
            break
        hole = lines[i].startswith("!")
        i += 1
        ring = []
        while lines[i] != "END":
            x, y = lines[i].split()[:2]
            ring.append((float(x), float(y)))
            i += 1
        i += 1
        (holes if hole else polys).append(ring)
    shapes = [Polygon(r) for r in polys]
    geom = shapely.union_all(shapes)
    for h in holes:
        geom = geom.difference(Polygon(h))
    return geom


# ---------------------------------------------------------------- chains

def merge_chains(ways):
    """join ways with the same (class, label, mode) end to end; mode = one-way | attributes << 1"""
    groups = collections.defaultdict(list)
    for cls, label, mode, pts in ways:
        groups[(cls, label, mode)].append(pts)
    chains = []
    for (cls, label, mode), wl in groups.items():
        ow = mode & 1
        ends = collections.defaultdict(list)
        for k, w in enumerate(wl):
            ends[w[0]].append(k)
            ends[w[-1]].append(k)
        used = [False] * len(wl)
        for k in range(len(wl)):
            if used[k]:
                continue
            used[k] = True
            seq = list(wl[k])
            for direction in (0, 1):
                while seq[0] != seq[-1]:
                    tail = seq[-1]
                    if len(ends[tail]) != 2:
                        break
                    cand = [m for m in ends[tail] if not used[m]]
                    if len(cand) != 1:
                        break
                    w = wl[cand[0]]
                    if w[0] == tail:
                        seq += w[1:]
                    elif not ow:
                        seq += w[::-1][1:]
                    else:
                        break                  # one-way chains keep their direction
                    used[cand[0]] = True
                if ow:
                    break                      # only extend forward... and backward below
                seq.reverse()
            if ow:                             # extend one-way chains backwards
                while seq[0] != seq[-1]:
                    head = seq[0]
                    if len(ends[head]) != 2:
                        break
                    cand = [m for m in ends[head] if not used[m]]
                    if len(cand) != 1 or wl[cand[0]][-1] != head:
                        break
                    seq = wl[cand[0]][:-1] + seq
                    used[cand[0]] = True
            chains.append((cls, label, mode, seq))
    return chains


def to_merc(chains, bits):
    out = []
    for cls, label, ow, seq in chains:
        xy = np.array([lonlat_to_merc(lon, lat, bits) for lon, lat in seq])
        out.append((cls, label, ow, xy))
    return out


def clip_region(chains, region):
    """clip chains to a region geometry (mercator floats)"""
    if region is None:
        return chains
    prepared = shapely.prepared.prep(region)
    out = []
    for cls, label, ow, xy in chains:
        line = LineString(xy)
        if prepared.contains(line):
            out.append((cls, label, ow, xy))
            continue
        if not prepared.intersects(line):
            continue
        g = line.intersection(region)
        parts = getattr(g, "geoms", [g])
        for p in parts:
            if p.geom_type == "LineString" and not p.is_empty and len(p.coords) >= 2:
                out.append((cls, label, ow, np.asarray(p.coords)))
            elif p.geom_type == "MultiLineString":
                for q in p.geoms:
                    out.append((cls, label, ow, np.asarray(q.coords)))
    return out


def read_partition(paths, own_path):
    """--partition: the outlines of all regions that are encoded as neighbours (.poly files or
    folders of them), own outline included. Returns ([(name, lon/lat geometry)] in the fixed
    order, index of the own region)."""
    files = []
    for p in paths:
        if os.path.isdir(p):
            files += [os.path.join(p, f) for f in os.listdir(p) if f.endswith(".poly")]
        else:
            files.append(p)
    own = os.path.realpath(own_path)
    files = {os.path.realpath(f) for f in files} | {own}
    # the order decides who owns an overlap: alphabetical by file name, the same in every run
    order = sorted(files, key=lambda f: (os.path.basename(f), f))
    return [(os.path.basename(f), read_poly(f)) for f in order], order.index(own)


class Partition:
    """Every point belongs to the first region (in the fixed order) whose outline contains
    it. Geofabrik's outlines of neighbouring regions overlap; with this rule each file keeps
    only its own share, and all files decide the same way."""

    def __init__(self, polys_ll, own_k, to_merc):
        own = polys_ll[own_k][1]
        # the regions that touch this one, in the fixed order (own one included)
        near = [(k, g) for k, (_, g) in enumerate(polys_ll) if k == own_k or g.intersects(own)]
        self.own_pos = [k for k, _ in near].index(own_k)
        self.ll = [g for _, g in near]
        self.merc = [to_merc(g) for g in self.ll]
        for g in self.ll + self.merc:
            shapely.prepare(g)
        self.n_earlier = self.own_pos

    def mine_ll(self, lon, lat):
        """a point (house number, place): owned by the first region containing it"""
        return bool(self.mine_many(np.array([lon]), np.array([lat]))[0])

    def mine_many(self, lon, lat):
        """the same for arrays of points"""
        free = np.ones(len(lon), bool)
        mine = np.zeros(len(lon), bool)
        for i, g in enumerate(self.ll):
            if not free.any():
                break
            hit = np.zeros(len(lon), bool)
            hit[free] = shapely.contains_xy(g, lon[free], lat[free])
            if i == self.own_pos:
                mine |= hit
            free &= ~hit
        return mine

    def chains(self, chains):
        """Cut the chains at OSM nodes. A road segment belongs to the first region whose
        outline contains both of its nodes (then that region's extract has both nodes), else
        to the first region containing its middle. Neighbours decide the same way for every
        segment, so one file's road ends exactly at the node where the other file's road
        begins. Returns (chains, border nodes)."""
        if not chains:
            return chains, set()
        xy_all = np.concatenate([xy for _, _, _, xy in chains])
        starts = np.cumsum([0] + [len(xy) for _, _, _, xy in chains])
        # segment k joins vertex k and k+1 of the concatenation (not across chains)
        a = np.ones(len(xy_all), bool)
        a[starts[1:] - 1] = False                    # last vertex of a chain starts no segment
        ia = np.nonzero(a)[0]
        mid = (xy_all[ia] + xy_all[ia + 1]) * 0.5
        owner = np.full(len(ia), -1)
        for i, g in enumerate(self.merc):            # first region with both nodes inside
            inside = shapely.contains_xy(g, xy_all[:, 0], xy_all[:, 1])
            both = inside[ia] & inside[ia + 1] & (owner < 0)
            owner[both] = i
        for i, g in enumerate(self.merc):            # else: first region with the middle
            free = owner == -1
            if not free.any():
                break
            hit = np.zeros(len(ia), bool)
            hit[free] = shapely.contains_xy(g, mid[free, 0], mid[free, 1])
            owner[hit] = i + len(self.merc)          # marked, resolved below
        owner[owner >= len(self.merc)] -= len(self.merc)
        keep_all = owner == self.own_pos
        out, border = [], set()
        pos = 0
        for cls, label, ow, xy in chains:
            keep = keep_all[pos:pos + len(xy) - 1]
            pos += len(xy) - 1
            if keep.all():
                out.append((cls, label, ow, xy))
                continue
            i = 0
            n = len(keep)
            while i < n:
                if not keep[i]:
                    i += 1
                    continue
                j = i
                while j < n and keep[j]:
                    j += 1
                part = xy[i:j + 1]                   # segments i .. j-1
                out.append((cls, label, ow, part))
                if i > 0:
                    border.add((float(part[0][0]), float(part[0][1])))
                if j < n:
                    border.add((float(part[-1][0]), float(part[-1][1])))
                i = j
        return out, border


def split_tiles(chains, tile_shift):
    """split so every piece starts in the tile it is stored in; a piece ends at the
    first vertex outside that tile (that vertex also starts the next piece)."""
    pieces = []
    for cls, label, ow, xy in chains:
        q = np.round(xy).astype(np.int64)
        keep = np.ones(len(q), bool)
        keep[1:] = (q[1:] != q[:-1]).any(1)
        xy, q = xy[keep], q[keep]
        if len(q) < 2:
            continue
        t = q >> tile_shift
        i = 0
        n = len(q)
        while i < n - 1:
            j = i + 1
            while j < n - 1 and t[j][0] == t[i][0] and t[j][1] == t[i][1]:
                j += 1
            pieces.append(((int(t[i][0]), int(t[i][1])), cls, label, ow, xy[i:j + 1]))
            i = j
    return pieces


# ---------------------------------------------------------------- fitting

def _seg_dist(p, a, b):
    ab = b - a
    ap = p[:, None, :] - a[None, :, :]
    L2 = (ab * ab).sum(1)
    L2[L2 == 0] = 1e-12
    t = np.clip((ap * ab[None]).sum(2) / L2[None], 0, 1)
    proj = a[None] + t[..., None] * ab[None]
    return np.sqrt(((p[:, None, :] - proj) ** 2).sum(2)).min(1)


def _near(pts, poly, lim):
    """every point within lim of the polyline? Same arithmetic as _seg_dist (so the same
    decisions), in plain Python: the inputs are small and it stops at the first point that
    is too far, which is much faster than numpy here."""
    sqrt = math.sqrt
    segs = []
    for i in range(len(poly) - 1):
        ax, ay = poly[i]
        bx, by = poly[i + 1]
        abx, aby = bx - ax, by - ay
        L2 = abx * abx + aby * aby
        segs.append((ax, ay, abx, aby, L2 if L2 != 0 else 1e-12))
    for px, py in pts:
        best = math.inf
        for ax, ay, abx, aby, L2 in segs:
            t = ((px - ax) * abx + (py - ay) * aby) / L2
            t = 0.0 if t < 0 else (1.0 if t > 1 else t)
            dx = px - (ax + t * abx)
            dy = py - (ay + t * aby)
            d = sqrt(dx * dx + dy * dy)
            if d < best:
                best = d
                if best <= lim:
                    break
        if best > lim:
            return False
    return True


def _ok(P, Q, s, orig, tol):
    """decoded element within tol of the source polyline, both ways. The arc is
    flattened with error f, so the check uses tol - f to bound the true arc.
    orig: list of (x, y)"""
    f = tol * 0.03
    lim = tol - f
    pts = [(float(P[0]), float(P[1]))] + arc_flatten(P, Q, s, f)
    if len(orig) > 2 and not _near(orig[1:-1], pts, lim):
        return False
    return _near(pts, orig, lim)


def _circle_sagitta(P, v, Q):
    dx, dy = Q[0] - P[0], Q[1] - P[1]
    c = math.hypot(dx, dy)
    ex, ey = dx / c, dy / c
    mx, my = (P[0] + Q[0]) / 2, (P[1] + Q[1]) / 2
    a = (v[0] - mx) * ex + (v[1] - my) * ey
    b = (v[0] - mx) * -ey + (v[1] - my) * ex
    if abs(b) < 1e-9 or abs(a) >= c / 2:
        return None
    k = (a * a + b * b - c * c / 4) / (2 * b)
    R = math.sqrt(c * c / 4 + k * k)
    return k + math.copysign(R, b)


def fit_piece(xy, tol, pins=None, override=None):
    """xy: float mercator points (n,2). tol: units. Mirrors the decoder.
    pins: per vertex, True = junction: it must become an element end (exact junctions).
    override: {(x, y) float vertex: (qx, qy)} quantisation chosen instead of rounding.
    Returns (start, [(type, dx, dy, s)], [end vertex index per element])
    type 0 = line, 1 = free arc (integer s), 2 = tangent arc."""
    q = np.round(xy).astype(np.int64)
    if override:
        for i in range(len(xy)):
            o = override.get((float(xy[i][0]), float(xy[i][1])))
            if o is not None:
                q[i] = o
    n = len(q)
    xyl = [(float(a), float(b)) for a, b in xy]
    stops = [k for k in range(1, n) if pins is not None and pins[k]] + [n - 1]
    P = (int(q[0][0]), int(q[0][1]))
    tan = None
    els, ends = [], []
    i = 0
    si = 0
    while i < n - 1:
        while stops[si] <= i:
            si += 1
        limit = stops[si]                    # the next junction must be an element end
        best = None
        fails = 0
        for j in range(i + 1, limit + 1):
            Q = (int(q[j][0]), int(q[j][1]))
            if Q == P:
                fails += 1
                if fails >= 3:
                    break
                continue
            orig = xyl[i:j + 1]
            found = None
            if _ok(P, Q, 0, orig, tol):
                found = (0, 0)
            if found is None and tan is not None:
                s = tangent_sagitta(tan, P, Q)
                if s is not None and _ok(P, Q, s, orig, tol):
                    found = (2, s)
            if found is None and j - i >= 2:
                cand = [c for c in (_circle_sagitta(P, v, Q) for v in xyl[i + 1:j]) if c is not None]
                if cand:
                    s = int(round(0.5 * (min(cand) + max(cand))))
                    c = math.hypot(Q[0] - P[0], Q[1] - P[1])
                    if s != 0 and abs(2 * s / c) <= MAX_U and _ok(P, Q, s, orig, tol):
                        found = (1, s)
            if found:
                best = (j, Q, found)
                fails = 0
            else:
                fails += 1
                if fails >= 3:
                    break
        if best is None:
            if (int(q[limit][0]), int(q[limit][1])) == P:
                if ends:
                    ends[-1] = limit             # the junction rounds onto the current point
                i = limit
                continue
            raise RuntimeError("no primitive fits; tolerance smaller than grid?")
        j, Q, (typ, s) = best
        els.append((typ, Q[0] - P[0], Q[1] - P[1], s if typ == 1 else 0))
        ends.append(j)
        tan = end_tangent(P, Q, s) if s != 0 else _unit(P, Q)
        P = Q
        i = j
    return (int(q[0][0]), int(q[0][1])), els, ends


def _unit(P, Q):
    dx, dy = Q[0] - P[0], Q[1] - P[1]
    c = math.hypot(dx, dy)
    return (dx / c, dy / c)


def _fit_job(args):
    xy, tol, pins, override = args
    return fit_piece(xy, tol, pins, override)


def junction_nodes(chains):
    """OSM nodes where roads connect: used 3+ times, or the end of a chain that meets
    another chain (or itself). Returned as the vertex coordinates of the chains."""
    use, ends = collections.Counter(), collections.Counter()
    for _, _, _, seq in chains:
        use[seq[0]] += 1
        use[seq[-1]] += 1
        ends[seq[0]] += 1
        ends[seq[-1]] += 1
        for v in seq[1:-1]:
            use[v] += 2
    return {v for v, n in use.items() if n >= 3 or (ends[v] and n >= 2)}


def fit_all(pieces, tol_of, pinned, jobs_n, tile_shift, fixed=frozenset()):
    """fit every piece; then make sure that two pieces share a connection point only where
    they are connected in OSM: an unconnected node that rounds onto the same grid point
    (a bridge above a road) is moved by one grid step. Vertices joined by a road that is
    shorter than the grid (both ends round to one point) count as connected. fixed: points
    that must not move (where roads cross the region border: the neighbouring file has
    them too). Returns fits, node flags, stats."""
    override = {}
    vid = lambda v: (float(v[0]), float(v[1]))
    parent = {}

    def root(v):
        while parent.get(v, v) != v:
            parent[v] = parent.get(parent[v], parent[v])
            v = parent[v]
        return v
    for p in pieces:
        xy = p[4]
        q = np.round(xy)
        for j in range(len(xy) - 1):
            if q[j][0] == q[j + 1][0] and q[j][1] == q[j + 1][1]:
                a, b = root(vid(xy[j])), root(vid(xy[j + 1]))
                if a != b:
                    parent[max(a, b)] = min(a, b)

    def run(idx):
        jobs = []
        for k in idx:
            xy = pieces[k][4]
            pins = [vid(v) in pinned for v in xy]
            jobs.append((xy, tol_of(xy), pins, override))
        if jobs_n > 1 and len(jobs) > 64:
            with Pool(jobs_n) as pool:
                return pool.map(_fit_job, jobs, chunksize=256)
        return [_fit_job(j) for j in jobs]

    res = run(range(len(pieces)))
    moved = 0
    for _ in range(4):
        # connection points: piece start and end, and every junction inside a piece
        at = collections.defaultdict(set)            # grid point -> OSM vertices there
        users = collections.defaultdict(list)        # OSM vertex -> pieces using it
        for k, (start, els, ends) in enumerate(res):
            xy = pieces[k][4]
            pts = [(start, 0)]
            x, y = start
            for (typ, dx, dy, s), j in zip(els, ends):
                x += dx
                y += dy
                if j == len(xy) - 1 or vid(xy[j]) in pinned:
                    pts.append(((x, y), j))
            for p, j in pts:
                at[p].add(vid(xy[j]))
                users[vid(xy[j])].append(k)
        used = set(at)
        redo = set()
        for p, ids in at.items():
            if len(ids) < 2:
                continue
            groups = collections.defaultdict(list)
            for v in ids:
                groups[root(v)].append(v)
            if len(groups) < 2:
                continue
            # keep the group with a border point (or the first), move the other groups
            order = sorted(groups.values(), key=lambda g: (not any(v in fixed for v in g), min(g)))
            for v in [v for g in order[1:] for v in g if v not in fixed]:
                for r in (1, 2, 3):
                    cands = [(p[0] + dx, p[1] + dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1)
                             if max(abs(dx), abs(dy)) == r]
                    cands = [c for c in cands if c not in used and
                             (c[0] >> tile_shift, c[1] >> tile_shift) == (p[0] >> tile_shift, p[1] >> tile_shift)]
                    if cands:
                        override[v] = min(cands, key=lambda c: math.hypot(c[0] - v[0], c[1] - v[1]))
                        used.add(override[v])
                        redo.update(users[v])
                        moved += 1
                        break
        if not redo:
            break
        redo = sorted(redo)
        for k, r in zip(redo, run(redo)):
            res[k] = r
    fits, nodes = [], []
    for k, (start, els, ends) in enumerate(res):
        xy = pieces[k][4]
        fits.append((start, els))
        nodes.append([j == len(xy) - 1 or vid(xy[j]) in pinned for j in ends])
    fit_all.ends = [r[2] for r in res]
    fit_all.override = override          # for --dump-reference
    return fits, nodes, {"junction nodes": len(pinned), "unconnected nodes moved apart": moved}


# ---------------------------------------------------------------- writer

def hilbert(x, y, order):
    d = 0
    s = 1 << (order - 1)
    while s > 0:
        rx = 1 if (x & s) else 0
        ry = 1 if (y & s) else 0
        d += s * s * ((3 * rx) ^ ry)
        if ry == 0:
            if rx == 1:
                x = s - 1 - x
                y = s - 1 - y
            x, y = y, x
        s >>= 1
    return d


def _tokenize(s, by_first):
    """bytes -> symbols: 1..255 = byte, 256+i = token i (greedy, longest first)"""
    out = []
    j = 0
    n = len(s)
    while j < n:
        for t, sym in by_first.get(s[j], ()):
            if s.startswith(t, j):
                out.append(sym)
                j += len(t)
                break
        else:
            out.append(s[j])
            j += 1
    return out


def _by_first(tokens):
    d = collections.defaultdict(list)
    for i, t in enumerate(tokens):
        d[t[0]].append((t, 256 + i))
    for v in d.values():
        v.sort(key=lambda ts: -len(ts[0]))
    return d


def _table_cost(suffixes, tokens):
    by_first = _by_first(tokens)
    cnt = collections.Counter()
    for s in suffixes:
        cnt.update(_tokenize(s, by_first))
        cnt[0] += 1
    L = huffman_lengths(cnt)
    return sum(cnt[s] * L[s] for s in cnt) + 24 * len(cnt) + 8 * sum(1 + len(t) for t in tokens)


def choose_tokens(suffixes, max_tokens=255):
    """pick frequent words, word endings and leading words ('Am ') of this file's
    names as single symbols; the number of tokens is chosen by measured size"""
    cnt = collections.Counter()
    for s in suffixes:
        words = s.split(b" ")
        for wi, w in enumerate(words):
            if len(w) >= 3:
                cnt[w] += 1
                for k in range(3, len(w)):
                    cnt[w[-k:]] += 1
            if wi < len(words) - 1 and w:
                cnt[w + b" "] += 1
    cands = sorted((c * (len(t) - 1), t) for t, c in cnt.items() if c >= 4 and len(t) >= 2)
    cands = [t for _, t in reversed(cands)]
    best = (_table_cost(suffixes, []), [])
    for n in (16, 32, 64, 96, 128, 192, 255):
        if n > max_tokens or n > len(cands):
            break
        cost = _table_cost(suffixes, cands[:n])
        if cost < best[0]:
            best = (cost, cands[:n])
    return best[1]


def build_name_table(labels, k_prefix=None):
    """labels sorted bytewise. returns (bytes, k_prefix). See FORMAT.md 3.3"""
    enc = [l.encode("utf-8") for l in labels]
    prefixes, suffixes = [], []
    for i, b in enumerate(enc):
        if i % NAME_BLOCK_SIZE == 0:
            p = 0
        else:
            prev = enc[i - 1]
            p = 0
            while p < min(len(b), len(prev), 255) and b[p] == prev[p]:
                p += 1
            prefixes.append(p)
        suffixes.append(b[p:])
    if k_prefix is None:
        k_prefix = best_k(prefixes)
    out = bytearray()
    if not enc:
        out += struct.pack("<HHHI", 0, 0, NAME_BLOCK_SIZE, 0) + struct.pack("<I", 0)
        return bytes(out), k_prefix
    tokens = choose_tokens(suffixes)
    by_first = _by_first(tokens)
    sym_lists = [_tokenize(s, by_first) for s in suffixes]
    counts = collections.Counter()
    for sl in sym_lists:
        counts.update(sl)
        counts[0] += 1
    lengths = huffman_lengths(counts)
    codes = canonical_codes(lengths)
    out += struct.pack("<H", len(tokens))
    for t in tokens:
        out += bytes([len(t)]) + t
    out += struct.pack("<H", len(lengths))
    for sym in sorted(lengths):
        out += struct.pack("<HB", sym, lengths[sym])
    nblocks = (len(enc) + NAME_BLOCK_SIZE - 1) // NAME_BLOCK_SIZE
    out += struct.pack("<HI", NAME_BLOCK_SIZE, nblocks)
    blocks = []
    pi = 0
    for b0 in range(0, len(enc), NAME_BLOCK_SIZE):
        bw = BitWriter()
        for i in range(b0, min(b0 + NAME_BLOCK_SIZE, len(enc))):
            if i != b0:
                bw.eg(prefixes[pi], k_prefix)
                pi += 1
            for sym in sym_lists[i]:
                bw.bits(*codes[sym])
            bw.bits(*codes[0])
        blocks.append(bw.getbytes())
    off = 0
    offs = []
    for b in blocks:
        offs.append(off)
        off += len(b)
    offs.append(off)
    out += struct.pack("<%dI" % len(offs), *offs)
    for b in blocks:
        out += b
    return bytes(out), k_prefix


def write_file(path, region_id, bits, tile_level, pieces, fits, flags, timestamp, addr_builder=None,
               places=None, nodes=None, country=None):
    tile_shift = bits - tile_level
    extent = {}                                  # tile -> [minx, miny, maxx, maxy] incl. arc bulges

    # group per tile, order by class then Hilbert position of the start point
    tiles = collections.defaultdict(list)
    overhang = 0
    for k, (tile, cls, label, ow, _) in enumerate(pieces):
        start, els = fits[k]
        if not els:
            continue
        tx, ty = tile
        lx, ly = start[0] - (tx << tile_shift), start[1] - (ty << tile_shift)
        tiles[tile].append((cls, hilbert(lx, ly, tile_shift), k))
        # how far the piece reaches outside its tile (vertices + sagitta)
        x, y = start
        ext = 0
        E = extent.setdefault(tile, [x, y, x, y])
        tan = None
        for typ, dx, dy, s in els:
            px_, py_ = x, y
            x += dx
            y += dy
            if typ == 2:                         # replay the decoder: sagitta from the tangent
                s = tangent_sagitta(tan, (px_, py_), (x, y))
            pad = int(math.ceil(abs(s))) if typ else 0
            ext = max(ext, pad)
            tan = end_tangent((px_, py_), (x, y), s) if s else _unit((px_, py_), (x, y))
            for vx, vy in ((px_, py_), (x, y)):
                E[0] = min(E[0], vx - pad)
                E[1] = min(E[1], vy - pad)
                E[2] = max(E[2], vx + pad)
                E[3] = max(E[3], vy + pad)
            for v, t in ((x, tx), (y, ty)):
                lo = t << tile_shift
                hi = (t + 1) << tile_shift
                d = max(lo - v, v - hi + 1, 0) + ext
                overhang = max(overhang, d)
    max_overhang = min(255, int(math.ceil(overhang / (1 << tile_shift))))

    for lst in tiles.values():
        lst.sort()
    addr = None
    if addr_builder is not None:
        addr = addr_builder({t: [k for _, _, k in lst] for t, lst in tiles.items()})
        flags |= FLAG_ADDRESSES
    places = places or []
    if places:
        flags |= FLAG_EXTENSIONS
    label_set = ({p[2] for p in pieces if p[2]} | (addr.new_labels if addr else set())
                 | {p[3] for p in places})
    labels = sorted(label_set, key=lambda s: s.encode("utf-8"))
    lab_idx = {l: i for i, l in enumerate(labels)}
    name_bits = max(1, (len(labels) - 1).bit_length()) if labels else 0

    # choose exp-Golomb orders from all symbols
    sym_start, sym_count, sym_delta, sym_sag = [], [], [], []
    for tile, lst in tiles.items():
        lst.sort()
        px, py = tile[0] << tile_shift, tile[1] << tile_shift
        for cls, _, k in lst:
            start, els = fits[k]
            sym_start += [zigzag(start[0] - px), zigzag(start[1] - py)]
            px, py = start
            sym_count.append(len(els) - 1)
            for typ, dx, dy, s in els:
                sym_delta += [zigzag(dx), zigzag(dy)]
                if typ == 1:
                    sym_sag.append(zigzag(s) - 1)
    k_start, k_count, k_delta, k_sag = map(best_k, (sym_start, sym_count, sym_delta, sym_sag))

    # tile blobs
    blobs = {}
    n_pieces = 0
    for tile, lst in tiles.items():
        runs = []
        for cls, _, k in lst:
            if runs and runs[-1][0] == cls:
                runs[-1][1] += 1
            else:
                runs.append([cls, 1])
        head = bytearray(varint(len(runs)))
        for cls, cnt in runs:
            head.append(cls)
            head += varint(cnt)
        bw = BitWriter()
        px, py = tile[0] << tile_shift, tile[1] << tile_shift
        for cls, _, k in lst:
            _, _, label, ow, _ = pieces[k]
            start, els = fits[k]
            bw.seg(start[0] - px, k_start)
            bw.seg(start[1] - py, k_start)
            px, py = start
            if flags & FLAG_ONEWAY:
                bw.bits(ow & 1, 1)
            if flags & FLAG_ATTRIBUTES:
                if ow >> 1:
                    bw.bits(1, 1)
                    bw.bits(ow >> 1, ATTR_BITS)
                else:
                    bw.bits(0, 1)
            if label:
                bw.bits(1, 1)
                bw.bits(lab_idx[label], name_bits)
            else:
                bw.bits(0, 1)
            bw.eg(len(els) - 1, k_count)
            for e, (typ, dx, dy, s) in enumerate(els):
                if e == 0:
                    bw.bits(1 if typ == 1 else 0, 1)       # 0 line, 1 free arc
                elif typ == 0:
                    bw.bits(0, 1)
                elif typ == 1:
                    bw.bits(0b10, 2)
                else:
                    bw.bits(0b11, 2)
                bw.seg(dx, k_delta)
                bw.seg(dy, k_delta)
                if typ == 1:
                    bw.eg(zigzag(s) - 1, k_sag)
                if flags & FLAG_JUNCTIONS and e < len(els) - 1:
                    bw.bits(1 if nodes[k][e] else 0, 1)    # element end is a junction
            n_pieces += 1
        blobs[tile] = bytes(head) + bw.getbytes()

    # tile index (grid covers road tiles and address tiles)
    all_tiles = (set(blobs) | (addr.tiles() if addr else set())
                 | {(p[0] >> tile_shift, p[1] >> tile_shift) for p in places})
    tx0 = min(t[0] for t in all_tiles)
    ty0 = min(t[1] for t in all_tiles)
    W = max(t[0] for t in all_tiles) - tx0 + 1
    H = max(t[1] for t in all_tiles) - ty0 + 1
    if W > 65535 or H > 65535:
        raise SystemExit("region too large for this tile level")
    cells = sorted(((t[1] - ty0) * W + (t[0] - tx0), t) for t in blobs)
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
    # tile extents: where each tile's geometry reaches, relative to the tile, in 1/32 tile,
    # signed bytes (min x, min y, max x, max y). Lets a reader skip neighbouring tiles.
    flags |= FLAG_TILE_EXTENTS
    T = float(1 << tile_shift)
    for _, t in cells:
        E = extent[t]
        ox, oy = t[0] << tile_shift, t[1] << tile_shift
        v = (math.floor((E[0] - ox) * 32 / T), math.floor((E[1] - oy) * 32 / T),
             math.ceil((E[2] - ox + 1) * 32 / T), math.ceil((E[3] - oy + 1) * 32 / T))
        idx += struct.pack("<4b", *(max(-128, min(127, int(c))) for c in v))

    names, k_prefix = build_name_table(labels)

    rid = region_id.encode("utf-8")[:255]
    meta = bytes([len(rid)]) + rid
    while (HEADER_SIZE + len(meta)) % 4:
        meta += b"\0"
    off_tile_index = HEADER_SIZE + len(meta)
    off_names = off_tile_index + len(idx)
    off_names += (-off_names) % 4
    pad1 = off_names - (off_tile_index + len(idx))
    off_tiles = off_names + len(names)
    body = meta + bytes(idx) + b"\0" * pad1 + names + b"".join(blobs[t] for _, t in cells)
    # optional extensions: directory of (tag, offset, size) — see FORMAT.md
    off_ext = 0
    addr_sizes = {}
    ext = []
    if addr:
        sec, addr_sizes = addr.write((tx0, ty0, W, H), lab_idx, name_bits, len(labels), NAME_BLOCK_SIZE,
                                     tile_shift, {k: pieces[k][2] for k in range(len(pieces))})
        ext.append((b"ADDR", sec))
    if places:
        import minimap_places_enc
        ext.append((b"PLAC", minimap_places_enc.build_section(places, lab_idx, name_bits,
                                                                (tx0, ty0, W, H), tile_shift)))
        addr_sizes["places (%d)" % len(places)] = len(ext[-1][1])
    if country:
        ext.append((b"CTRY", country.encode("ascii")))       # FORMAT.md, section 8
        flags |= FLAG_EXTENSIONS
    if ext:
        body += b"\0" * ((-(HEADER_SIZE + len(body))) % 4)
        off_ext = HEADER_SIZE + len(body)
        body += pack_extensions(off_ext, ext)
    file_size = HEADER_SIZE + len(body)
    crc = zlib.crc32(body) & 0xFFFFFFFF
    header = struct.pack(
        HEADER_FMT, MAGIC, VERSION, bits, tile_level, flags,
        tx0, ty0, W, H, max_overhang, k_start, k_count, k_delta, k_sag, k_prefix,
        name_bits, 0, off_tile_index, off_names, off_tiles, file_size,
        len(labels), n_pieces, timestamp, crc, off_ext)
    with open(path, "wb") as f:
        f.write(header + body)
    return {
        "file_size": file_size, "tiles": len(cells), "pieces": n_pieces, "names": len(labels),
        "index_bytes": len(idx), "name_bytes": len(names),
        "tile_bytes": sum(len(b) for b in blobs.values()),
        "k": (k_start, k_count, k_delta, k_sag, k_prefix), "max_overhang": max_overhang,
        "grid": (W, H, tx0, ty0), "addr_sizes": addr_sizes, "addr_stats": addr.stats if addr else {},
    }


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description="OSM .pbf -> minimap .mmap")
    ap.add_argument("input")
    ap.add_argument("output")
    ap.add_argument("--region-id", default=None, help="short region name stored in the file")
    ap.add_argument("--country", default=None, metavar="CC",
                    help="country the map lies in, ISO 3166-1 alpha-2 (DE, DK, NL): stored in the file, so that an "
                         "application knows for example in which language to speak the road names")
    ap.add_argument("--poly", help="region outline (.poly, e.g. from Geofabrik); roads are clipped to it")
    ap.add_argument("--bbox", help="region outline as minlon,minlat,maxlon,maxlat")
    ap.add_argument("--partition", nargs="+", metavar="POLY",
                    help="outlines (.poly files or folders) of all neighbouring regions, own one "
                         "included: overlaps are split so that every road, house number and place is "
                         "in exactly one file, and roads join exactly at shared OSM nodes. Use the "
                         "same set for every region (needs --poly)")
    ap.add_argument("--tol", type=float, default=2.0, help="max deviation from OSM in metres (default 2)")
    ap.add_argument("--grid", type=float, default=1.0,
                    help="target coordinate grid in metres; actual grid is the next power of two (default 1)")
    ap.add_argument("--coord-bits", type=int, help="override coordinate resolution (2**bits world)")
    ap.add_argument("--tile-level", type=int, help="tile grid zoom level (default: ~2.5 km tiles)")
    ap.add_argument("--classes", default=",".join(CLASSES), help="comma list of highway classes")
    ap.add_argument("--exclude", default="", help="comma list of classes to drop, e.g. service")
    ap.add_argument("--oneway", action="store_true", help="store a one-way bit per piece")
    ap.add_argument("--routing", action="store_true",
                    help="store junction markers and one-way bits for route search (implies --oneway)")
    ap.add_argument("--no-attributes", action="store_true",
                    help="do not store piece attributes (roundabout, no through traffic, tunnel): "
                         "a file that C drivers before version 2026-11-30.8 can read")
    ap.add_argument("--addresses", action="store_true", help="store house numbers (address section)")
    ap.add_argument("--addr-error", type=float, default=100.0,
                    help="max position error of interpolated house numbers along the road, metres")
    ap.add_argument("--addr-attach", type=float, default=100.0,
                    help="max distance from an address to its street to use ranges, metres")
    ap.add_argument("--places", action="store_true", help="store place names (cities, towns, villages)")
    ap.add_argument("--place-types", default="city,town,village",
                    help="which OSM place types to store with --places (of city,town,village)")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--dump-reference", help="pickle the clipped source pieces (for verification)")
    a = ap.parse_args()
    if a.country is not None:
        a.country = a.country.upper()
        if len(a.country) != 2 or not all("A" <= ch <= "Z" for ch in a.country):
            raise SystemExit(f"--country {a.country}: two letters, ISO 3166-1 alpha-2 (DE, DK, NL)")

    t0 = time.time()
    classes = [c for c in a.classes.split(",") if c and c not in a.exclude.split(",")]
    for c in classes:
        if c not in CLASS_ID:
            raise SystemExit(f"unknown class {c}; known: {', '.join(CLASSES)}")
    h = RoadHandler(set(classes), addresses=a.addresses)
    if a.places:
        import minimap_places_enc
        for t in a.place_types.split(","):
            if t not in minimap_places_enc.PLACE_TYPES:
                raise SystemExit(f"unknown place type {t}; use {', '.join(minimap_places_enc.PLACE_TYPES)}")
            h.place_types[t] = minimap_places_enc.PLACE_TYPES.index(t)
    # osmium passes only roads, house numbers and places on to Python (filtered in C++)
    keys = ["highway"] + (["addr:housenumber"] if a.addresses else []) + (["place"] if a.places else [])
    h.apply_file(a.input, locations=True, idx="flex_mem", filters=[osmium.filter.KeyFilter(*keys)])
    print(f"read {len(h.ways)} ways in {time.time() - t0:.0f} s")

    region_ll = None
    if a.poly:
        region_ll = read_poly(a.poly)
    elif a.bbox:
        x0, y0, x1, y1 = map(float, a.bbox.split(","))
        region_ll = box(x0, y0, x1, y1)
    if region_ll is not None:
        lat_c = (region_ll.bounds[1] + region_ll.bounds[3]) / 2
    else:
        lats = [p[1] for w in h.ways for p in (w[3][0], w[3][-1])]
        lat_c = (min(lats) + max(lats)) / 2

    bits = a.coord_bits or min(31, max(16, math.ceil(math.log2(
        EARTH_CIRCUMFERENCE_M * math.cos(math.radians(lat_c)) / a.grid))))
    tile_level = a.tile_level or max(1, min(bits, round(math.log2(
        EARTH_CIRCUMFERENCE_M * math.cos(math.radians(lat_c)) / 2500.0))))
    unit = unit_metres(lat_c, bits)
    if a.tol < 0.75 * unit:
        raise SystemExit(f"--tol must be >= 0.75 * grid ({unit:.2f} m)")
    print(f"coord_bits {bits} (grid {unit:.2f} m), tile_level {tile_level} "
          f"(tile {unit * (1 << (bits - tile_level)) / 1000:.2f} km)")

    if a.routing:
        a.oneway = True
    keep = (1 if a.oneway else 0) | (0 if a.no_attributes else ~1)    # of mode: one-way bit, attributes
    ways = [(c, l, o & keep, p) for c, l, o, p in h.ways]
    if not a.no_attributes:
        print("attributes: " + ", ".join("%d ways %s" % (sum(1 for w in ways if w[2] >> 1 & bit), name)
                                         for bit, name in ATTR_NAMES))
    merged = merge_chains(ways)
    pinned = {lonlat_to_merc(lon, lat, bits) for lon, lat in junction_nodes(merged)}
    chains = to_merc(merged, bits)
    region = None
    if region_ll is not None:
        region = shapely.transform(region_ll, lambda c: np.array(
            [lonlat_to_merc(x, y, bits) for x, y in c]))
    part = None
    if a.partition:
        if not a.poly:
            raise SystemExit("--partition needs --poly (the own outline)")
        polys, own_k = read_partition(a.partition, a.poly)
        part = Partition(polys, own_k, lambda g: shapely.transform(g, lambda c: np.array(
            [lonlat_to_merc(x, y, bits) for x, y in c])))
        print(f"partition: {len(polys)} outlines, this region is no. {own_k + 1} ({polys[own_k][0]}), "
              f"{len(part.ll) - 1} neighbour(s) overlap it")
        chains, border = part.chains(chains)
    else:
        seen = {(float(x), float(y)) for c in chains for x, y in c[3]}
        chains = clip_region(chains, region)
        border = {(float(x), float(y)) for c in chains for x, y in (c[3][0], c[3][-1])} - seen
    pieces = split_tiles(chains, bits - tile_level)
    print(f"{len(chains)} chains -> {len(pieces)} pieces")

    t1 = time.time()

    def tol_of(xy):
        return a.tol / unit_metres(merc_to_lonlat(xy[0][0], xy[0][1], bits)[1], bits)
    fits, nodes, jstats = fit_all(pieces, tol_of, pinned, a.jobs, bits - tile_level, border)
    print(f"fitted in {time.time() - t1:.0f} s; " + ", ".join(f"{k} {v}" for k, v in jstats.items()))

    flags = ((FLAG_ONEWAY if a.oneway else 0) | (FLAG_JUNCTIONS if a.routing else 0) |
             (0 if a.no_attributes else FLAG_ATTRIBUTES))
    rid = a.region_id or os.path.basename(a.input).split(".")[0]
    builder = None
    if a.addresses:
        import minimap_addr_enc
        contains = None                         # region test; .many tests arrays at once
        if region_ll is not None or part:
            def contains(lon, lat):
                return bool(contains.many(np.array([lon]), np.array([lat]))[0])
            if part:
                contains.many = part.mine_many
            else:
                shapely.prepare(region_ll)
                contains.many = lambda lon, lat: shapely.contains_xy(region_ll, lon, lat)

        def builder(tile_order):
            return minimap_addr_enc.build(h.addresses, pieces, fits, tile_order, bits, bits - tile_level,
                                          unit_metres(lat_c, bits), contains, a.addr_error, a.addr_attach)
    places = []
    if a.places:
        prep = shapely.prepared.prep(region_ll) if region_ll is not None else None
        for lon, lat, t, name in h.places:
            if (part.mine_ll(lon, lat) if part else prep is None or prep.contains(shapely.Point(lon, lat))):
                x, y = lonlat_to_merc(lon, lat, bits)
                places.append((int(round(x)), int(round(y)), t, name))
    st = write_file(a.output, rid, bits, tile_level, pieces, fits, flags, read_timestamp(a.input), builder,
                    places, nodes, a.country)
    nel = sum(len(f[1]) for f in fits)
    print(f"wrote {a.output}: {st['file_size'] / 1024:.1f} KiB  "
          f"(tiles {st['tile_bytes'] / 1024:.1f}, names {st['name_bytes'] / 1024:.1f}, "
          f"index {st['index_bytes'] / 1024:.1f})  {st['tiles']} tiles, {st['pieces']} pieces, "
          f"{nel} elements, {st['names']} names, max overhang {st['max_overhang']} tile(s), "
          f"total {time.time() - t0:.0f} s")
    if st["max_overhang"] > 16:
        print(f"WARNING: max overhang {st['max_overhang']} tiles: the C driver refuses a map above 16 "
              f"(MM_MAX_OVERHANG). Use a lower --tile-level (larger tiles).")
    if st["addr_sizes"]:
        print("extras: " + ", ".join(f"{k} {v / 1024:.1f} KiB" for k, v in st["addr_sizes"].items()))
        for k, v in sorted(st["addr_stats"].items()):
            print(f"  {k}: {v}")
    if a.dump_reference:
        with open(a.dump_reference, "wb") as f:
            pickle.dump({"bits": bits, "tol": a.tol,
                         "pieces": [(p[0], p[1], p[2], p[3], p[4]) for p in pieces],
                         "pinned": pinned, "fits": fits, "nodes": nodes, "ends": fit_all.ends,
                         "override": dict(fit_all.override)}, f)


if __name__ == "__main__":
    main()

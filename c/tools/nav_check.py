"""Check the navigation (mm_nav_snap, run through mm_nav_test) against a Python reference.
usage: nav_check.py map.mmap [n_fixes] [n_drives] [cache_kb]

 1. Reference: random fixes near roads with random course and speed. The reference tests
    every road element of the tiles around a fix in double precision and has no shortcuts.
    Every field of the result is compared. Must report 0 mismatches.
 2. Simulated drives: fastest paths between random junctions are driven at the speed of
    their road class, one fix per second, with noise on position and course. Reports how
    often a fix lands on the driven road, with the course and without it.
 3. Following a route (mm_nav_route_follow) on routes the driver searched itself:
    a reference for single fixes (0 mismatches), drives along the route with noise, with
    few fixes and with a gap (progress error, false "left the route"), and drives that
    leave their route (how soon it is reported).

Fails (exit code 1) on a mismatch, and when a drive without noise is not followed exactly,
a drive with up to 5 m of noise counts as having left its route, or a drive that leaves its
route is not reported.

Environment: MINIMAP_PY (folder of the Python reader), MM_NAV_TEST (the C tool),
NAV_DRIVE_FILE (write one drive that leaves its route as a file of fixes for
sdl_demo --fixes; the goal for --to is printed)."""
import collections
import heapq
import math
import os
import random
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.environ.get("MINIMAP_PY", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "python")))
from minimap_read import MiniMap                      # noqa: E402
from minimap_common import arc_flatten, merc_to_lonlat  # noqa: E402

path = sys.argv[1]
n_fixes = int(sys.argv[2]) if len(sys.argv) > 2 else 3000
n_drives = int(sys.argv[3]) if len(sys.argv) > 3 else 40
cache_kb = sys.argv[4] if len(sys.argv) > 4 else "200"
TOOL = os.environ.get("MM_NAV_TEST", "./mm_nav_test")
RADIUS_M, MIN_SPEED, MAX_ANGLE = 50.0, 2.0, 45.0     # the defaults of minimap_nav.h
SPEED = [110, 80, 60, 50, 50, 60, 50, 40, 40, 40, 40, 30, 10, 15, 30]   # km/h per class
TOL = 0.02                                             # file units
F = np.float32

m = MiniMap(path)
B, SH, OV = m.bits, m.tile_shift, m.h["max_overhang"]
tiles = sorted(m.tiles())
random.seed(5)


def to_units(lon, lat):
    """position of a fix in file units, as the driver computes it"""
    wx = int((lon + 180.0) / 360.0 * 4294967296.0)
    wy = int((1.0 - math.asinh(math.tan(lat * math.pi / 180.0)) / math.pi) / 2.0 * 4294967296.0)
    return wx >> (32 - B), wy >> (32 - B)


def unit_m(lat):
    return 40075016.686 * math.cos(lat * math.pi / 180.0) / 2 ** B


def flatten32(dx, dy, s):
    """mm_arc_flatten in single precision: the points of an arc, relative to its start"""
    out = []
    err = F(0.5)

    def rec(px, py, qx, qy, s, depth):
        if abs(s) <= err or depth >= 12:
            out.append((qx, qy))
            return
        ex, ey = qx - px, qy - py
        c = np.sqrt(ex * ex + ey * ey)
        if c <= 0:
            out.append((qx, qy))
            return
        nx, ny = -ey / c, ex / c
        ax, ay = F(0.5) * (px + qx) + s * nx, F(0.5) * (py + qy) + s * ny
        u = F(2.0) * s / c
        up = u / (F(1.0) + np.sqrt(F(1.0) + u * u))
        h = np.sqrt((ax - px) * (ax - px) + (ay - py) * (ay - py))
        sp = F(0.5) * up * h
        rec(px, py, ax, ay, sp, depth + 1)
        rec(ax, ay, qx, qy, sp, depth + 1)

    rec(F(0), F(0), F(dx), F(dy), F(s), 0)
    return out


def elem_len(P, Q, s):
    """mm_element_length"""
    c = math.hypot(Q[0] - P[0], Q[1] - P[1])
    if s == 0 or c == 0:
        return c
    u = 2 * abs(s) / c
    if u < 0.25:
        return c * (1 + 0.6667 * u * u)
    a = 2 * math.atan(u)
    return c * a / math.sin(a)


_pieces, _segs = {}, {}


def pieces(t):
    if t not in _pieces:
        _pieces[t] = m.read_tile(*t)
    return _pieces[t]


def segs(t):
    """every straight stretch of the tile's roads: ax ay bx by piece element oneway"""
    if t not in _segs:
        rows = []
        for pi, p in enumerate(pieces(t)):
            P = p.start
            for k, (_, x, y, s) in enumerate(p.elements):
                pts = [(x - P[0], y - P[1])] if s == 0 else flatten32(x - P[0], y - P[1], s)
                a = (0.0, 0.0)
                for q in pts:
                    rows.append((P[0] + float(a[0]), P[1] + float(a[1]), P[0] + float(q[0]), P[1] + float(q[1]),
                                 pi, k, 1 if p.oneway else 0))
                    a = q
                P = (x, y)
        _segs[t] = np.array(rows, dtype=np.float64).reshape(-1, 7)
    return _segs[t]


class Near:
    """all road stretches around a position, with their distance to it"""

    def __init__(self, x, y, R):
        parts, tags = [], []
        self.tile_list = []
        self.n = 0
        for ty in range(((y - R) >> SH) - OV, ((y + R) >> SH) + OV + 1):
            for tx in range(((x - R) >> SH) - OV, ((x + R) >> SH) + OV + 1):
                s = segs((tx, ty)) if m.tile_location(tx, ty) is not None else None
                if s is not None and len(s):
                    parts.append(s)
                    tags.append(np.full(len(s), len(tags)))
                    self.tile_list.append((tx, ty))
        if not parts:
            return
        s = np.concatenate(parts)
        self.n = len(s)
        self.tile = np.concatenate(tags)
        self.piece, self.elem, self.oneway = s[:, 4].astype(int), s[:, 5].astype(int), s[:, 6] > 0
        ax, ay = s[:, 0] - x, s[:, 1] - y
        self.dx, self.dy = s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]
        self.l2 = self.dx * self.dx + self.dy * self.dy
        t = np.where(self.l2 > 0, -(ax * self.dx + ay * self.dy) / np.where(self.l2 > 0, self.l2, 1), 0.0)
        t = np.clip(t, 0.0, 1.0)
        self.qx, self.qy = ax + t * self.dx, ay + t * self.dy
        self.d = np.hypot(self.qx, self.qy)

    def fits(self, course, margin):
        """stretches that run within MAX_ANGLE of the course; margin widens (-) or narrows (+)"""
        c = course * math.pi / 180.0
        ln = np.sqrt(np.where(self.l2 > 0, self.l2, 1))
        cosang = (self.dx * math.sin(c) - self.dy * math.cos(c)) / ln
        cs = math.cos(MAX_ANGLE * math.pi / 180.0) + margin
        return (self.l2 > 0) & ((cosang >= cs) | ((-cosang >= cs) & ~self.oneway)), cosang


def run(fixes, env=None):
    inp = "".join("%.9f %.9f %.3f %.3f %d\n" % f for f in fixes)
    e = dict(os.environ)
    e.update(env or {})
    out = subprocess.run([TOOL, cache_kb, path], input=inp, capture_output=True, text=True, env=e, check=True)
    rows = [l.replace("|", " ").split() for l in out.stdout.splitlines()]
    assert len(rows) == len(fixes), "the tool returned %d lines for %d fixes" % (len(rows), len(fixes))
    return rows, out.stderr.strip()


# ---------------------------------------------------------------- 1. reference
def random_fix(i):
    t = random.choice(tiles)
    while not pieces(t):
        t = random.choice(tiles)
    p = random.choice(pieces(t))
    pts = [p.start] + [(e[1], e[2]) for e in p.elements]
    k = random.randrange(len(pts) - 1)
    x, y = pts[k + 1]
    road = math.degrees(math.atan2(pts[k + 1][0] - pts[k][0], -(pts[k + 1][1] - pts[k][1])))
    x += random.randint(-100, 100)
    y += random.randint(-100, 100)
    r = random.random()
    if r < 0.15:
        course = -1.0
    elif r < 0.40:
        course = random.uniform(0, 360)
    else:                                   # along the road or against it, up to 60 degrees off
        course = (road + random.choice((0, 180)) + random.uniform(-60, 60)) % 360
    speed = random.choice((-1.0, 0.5, 1.9, 2.0, 2.1, 8.0, 30.0))
    lon, lat = merc_to_lonlat(x + 0.5, y + 0.5, B)
    return round(lon, 9), round(lat, 9), speed, round(course, 3), 1700000000000 + 1000 * i


def check(fix, row):
    """None if the driver's answer is right, else the reason"""
    lon, lat, speed, course, _ = fix
    x, y = to_units(lon, lat)
    um = unit_m(lat)
    radius = float(F(RADIUS_M / um))
    nb = Near(x, y, int(radius) + 1)
    use_course = course >= 0 and not (0 <= speed < MIN_SPEED)
    d_all = nb.d.min() if nb.n else math.inf
    if use_course and nb.n:
        sure, _ = nb.fits(course, 1e-4)
        maybe, cosang = nb.fits(course, -1e-4)
        d_sure = nb.d[sure].min() if sure.any() else math.inf
        d_maybe = nb.d[maybe].min() if maybe.any() else math.inf
    else:
        d_sure = d_maybe = math.inf
    err = int(row[0])
    if err == -8:
        return None if d_all > radius - TOL else "no road reported, but one is %.2f units away" % d_all
    if err:
        return "error %d" % err
    flags = int(row[1])
    clon, clat, dist_m, bearing = (float(v) for v in row[2:6])
    cls, oneway, name, along = (int(v) for v in row[6:10])
    _, tx, ty, piece, elem = (int(v) for v in row[10:15])
    t = float(row[15])
    cx, cy, ax, ay, bx, by = (int(v) for v in row[16:22])
    la, lb = float(row[22]), float(row[23])
    d_c = dist_m / um
    if d_c > radius + TOL:
        return "outside the radius"
    if (tx, ty) not in nb.tile_list:
        return "tile not in reach"
    on = (nb.tile == nb.tile_list.index((tx, ty))) & (nb.piece == piece) & (nb.elem == elem)
    if not on.any():
        return "no such element"
    if use_course and d_sure <= radius - TOL:
        if flags != 1:
            return "a road fits the course, flags %d" % flags
        on &= maybe
        if not on.any():
            return "the element does not fit the course"
        if d_c > d_sure + TOL or d_c < d_maybe - TOL:
            return "not the nearest fitting road: %.3f, reference %.3f..%.3f" % (d_c, d_maybe, d_sure)
    else:
        if use_course and d_maybe <= radius + TOL and flags == 1:
            on &= maybe                     # on the limit of angle or radius: either answer is right
            if not on.any() or d_c < d_maybe - TOL:
                return "limit case, but the element does not fit"
        else:
            if flags != (2 if use_course else 0):
                return "flags %d, expected %d" % (flags, 2 if use_course else 0)
            if d_c > d_all + TOL:
                return "not the nearest road: %.3f, reference %.3f" % (d_c, d_all)
    d_el = nb.d[on].min()
    if abs(d_el - d_c) > TOL:
        return "distance %.3f, reference for that element %.3f" % (d_c, d_el)
    best = on & (nb.d <= d_el + TOL)
    if not ((np.abs(nb.qx[best] + x - cx) <= 0.6) & (np.abs(nb.qy[best] + y - cy) <= 0.6)).any():
        return "point on the road"
    plon, plat = merc_to_lonlat(cx, cy, B)
    if abs(plon - clon) > 2e-8 or abs(plat - clat) > 2e-8:
        return "lon/lat of the point"
    ok = False
    for i in np.nonzero(best)[0]:
        sign = 0 if flags != 1 else (1 if cosang[i] >= 0 else -1)
        b = math.degrees(math.atan2(nb.dx[i], -nb.dy[i])) + (180 if sign < 0 else 0)
        if along == sign and abs((b - bearing + 180) % 360 - 180) < 0.05:
            ok = True
    if not ok:
        return "bearing %.2f or direction %d" % (bearing, along)
    p = pieces((tx, ty))[piece]
    if (cls, oneway, name) != (p.cls, 1 if p.oneway else 0, -1 if p.name_index is None else p.name_index):
        return "class, one-way or name"
    # connection points around the point, and the road lengths to them
    nodes = p.nodes or [False] * (len(p.elements) - 1) + [True]
    pts = [p.start] + [(e[1], e[2]) for e in p.elements]
    ln = [elem_len(pts[k], pts[k + 1], p.elements[k][3]) for k in range(len(p.elements))]
    ka = max([k + 1 for k in range(elem) if nodes[k]] or [0])
    kb = min(k for k in range(elem, len(nodes)) if nodes[k])
    ra = sum(ln[ka:elem]) + t * ln[elem]
    rb = (1 - t) * ln[elem] + sum(ln[elem + 1:kb + 1])
    if (ax, ay) != pts[ka] or (bx, by) != pts[kb + 1]:
        return "connection points"
    if abs(ra - la) > 0.05 + 1e-4 * ra or abs(rb - lb) > 0.05 + 1e-4 * rb:
        return "road lengths %.3f %.3f, reference %.3f %.3f" % (la, lb, ra, rb)
    return None


fixes = [random_fix(i) for i in range(n_fixes)]
rows, info = run(fixes)
bad = 0
kinds = collections.Counter()
for f, r in zip(fixes, rows):
    why = check(f, r)
    kinds["no road" if r[0] != "0" else ("nearest road", "with the course", "course fits no road")[int(r[1])]] += 1
    if why:
        bad += 1
        if bad <= 10:
            print("MISMATCH", "%.7f %.7f speed %.1f course %.1f:" % f[:4], why)
print("reference: %d fixes %s, MISMATCHES %d" % (n_fixes, dict(kinds), bad))
print("          ", info)

# ---------------------------------------------------------------- 2. simulated drives
G = collections.defaultdict(list)          # junction -> [(junction, length, class, points of the road between)]
for t in tiles:
    for p in pieces(t):
        P = p.start
        a, L, line = P, 0.0, [P]
        nodes = p.nodes or [False] * (len(p.elements) - 1) + [True]
        for (_, x, y, s), nd in zip(p.elements, nodes):
            L += elem_len(P, (x, y), s)
            line.extend(arc_flatten(P, (x, y), s, 0.5) if s else [(x, y)])
            P = (x, y)
            if nd:
                G[a].append((P, L, p.cls, line))
                if not p.oneway:
                    G[P].append((a, L, p.cls, line[::-1]))
                a, L, line = P, 0.0, [P]
junctions = list(G)


def fastest(s, g):
    d, par, done = {s: 0.0}, {}, set()
    h = [(0.0, s)]
    while h:
        du, u = heapq.heappop(h)
        if u in done:
            continue
        done.add(u)
        if u == g:
            way = []
            while u != s:
                u, e = par[u]
                way.append(e)
            return way[::-1]
        for e in G[u]:
            w = du + e[1] * 3.6 / SPEED[e[2]]
            if w < d.get(e[0], 1e30):
                d[e[0]] = w
                par[e[0]] = (u, e)
                heapq.heappush(h, (w, e[0]))
    return None


drives = []                                # per drive: its polyline and the true fixes on it
while len(drives) < n_drives:
    a, b = random.choice(junctions), random.choice(junctions)
    if not 2000 < math.hypot(a[0] - b[0], a[1] - b[1]) * 0.71 < 8000:
        continue
    way = fastest(a, b)
    if not way:
        continue
    um = unit_m(merc_to_lonlat(a[0], a[1], B)[1])
    line, true, left = [], [], 0.0
    for _, _, cls, pts in way:
        v = SPEED[cls] / 3.6
        for P, Q in zip(pts, pts[1:]):
            L = math.hypot(Q[0] - P[0], Q[1] - P[1])
            line.append((P[0], P[1], Q[0], Q[1]))
            while L > 0 and left < L:      # one fix per second of driving
                f = left / L
                true.append((P[0] + f * (Q[0] - P[0]), P[1] + f * (Q[1] - P[1]),
                             math.degrees(math.atan2(Q[0] - P[0], -(Q[1] - P[1]))) % 360, v))
                left += v / um
            left -= L
    drives.append((np.array(line), true, um))
km = sum(np.hypot(d[0][:, 2] - d[0][:, 0], d[0][:, 3] - d[0][:, 1]).sum() * d[2] for d in drives) / 1000
print("drives: %d, %.0f km, %d fixes per run" % (len(drives), km, sum(len(d[1]) for d in drives)))


def dist_to_line(line, x, y):
    ax, ay = line[:, 0] - x, line[:, 1] - y
    dx, dy = line[:, 2] - line[:, 0], line[:, 3] - line[:, 1]
    l2 = dx * dx + dy * dy
    t = np.clip(np.where(l2 > 0, -(ax * dx + ay * dy) / np.where(l2 > 0, l2, 1), 0.0), 0.0, 1.0)
    return np.hypot(ax + t * dx, ay + t * dy).min()


def drive_run(sigma_m, sigma_course, with_course):
    rng = random.Random(1000 + int(sigma_m * 10))
    fixes, truth = [], []
    for line, true, um in drives:
        for i, (x, y, c, v) in enumerate(true):
            nx, ny = x + rng.gauss(0, sigma_m / um), y + rng.gauss(0, sigma_m / um)
            nc = (c + rng.gauss(0, sigma_course)) % 360
            lon, lat = merc_to_lonlat(nx + 0.5, ny + 0.5, B)
            fixes.append((lon, lat, v, nc if with_course else -1.0, 1700000000000 + 1000 * i))
            truth.append((line, c))
    rows, _ = run(fixes)
    on = noroad = misfit = way = 0
    for (line, c), r in zip(truth, rows):
        if r[0] != "0":
            noroad += 1
            continue
        misfit += r[1] == "2"
        if dist_to_line(line, int(r[16]), int(r[17])) <= 2.0:        # the point lies on the driven road
            on += 1
            way += abs((float(r[5]) - c + 180) % 360 - 180) <= 45  # and the road is taken the right way
    n = len(fixes)
    return 100.0 * on / n, 100.0 * way / n, 100.0 * noroad / n, 100.0 * misfit / n


print("noise      with the course: on the road / right way / no road / misfit      without: on the road / no road")
low = 0
for sigma in (0.0, 5.0, 10.0, 15.0):
    a = drive_run(sigma, 5.0 if sigma else 0.0, True)
    b = drive_run(sigma, 0.0, False)
    print("%4.0f m          %5.1f %%  %5.1f %%  %5.1f %%  %5.1f %%                               %5.1f %%  %5.1f %%"
          % (sigma, a[0], a[1], a[2], a[3], b[0], b[2]))
    if sigma == 0.0 and a[0] < 99.0:
        low = 1
if low:
    print("FAILED: without noise fewer than 99 % of the fixes are on the driven road")

# ---------------------------------------------------------------- 3. following a route
OFF_M, OFF_S, ARRIVE_M = 25.0, 5.0, 30.0             # the defaults of minimap_nav.h
ON, LEFT, ARRIVED = 16, 32, 64                       # MM_NAV_ON_ROUTE, MM_NAV_OFF_ROUTE, MM_NAV_ARRIVED


def tool(lines):
    out = subprocess.run([TOOL, cache_kb, path], input="".join(lines), capture_output=True, text=True, check=True)
    return out.stdout.splitlines()


class Route:
    """a route as the driver found it: its points, and every straight stretch of it"""

    def __init__(self, a, b):
        self.req = "route %.9f %.9f %.9f %.9f\n" % (merc_to_lonlat(a[0] + .5, a[1] + .5, B) + merc_to_lonlat(b[0] + .5, b[1] + .5, B))
        out = tool([self.req])
        head = out[0].split()
        self.ok = head[1] == "0" and int(head[2]) > 1
        if not self.ok:
            return
        self.length_m, self.time_s = float(head[3]), float(head[4])
        self.pts = [(int(f[1]), int(f[2]), float(f[3])) for f in (l.split() for l in out[1:]) if f[0] == "P"]
        rows, self.len, self.cum = [], [0.0], [0.0]      # per element i (ending at point i): length, length before it
        for i in range(1, len(self.pts)):
            P, Q = self.pts[i - 1], self.pts[i]
            flat = [(Q[0] - P[0], Q[1] - P[1])] if Q[2] == 0 else flatten32(Q[0] - P[0], Q[1] - P[1], Q[2])
            a0 = (0.0, 0.0)
            for k, q in enumerate(flat):
                rows.append((P[0] + float(a0[0]), P[1] + float(a0[1]), P[0] + float(q[0]), P[1] + float(q[1]),
                             i, k / len(flat), (k + 1) / len(flat)))
                a0 = q
            self.cum.append(self.cum[-1] + self.len[-1])
            self.len.append(elem_len(P, Q, Q[2]))
        self.total = self.cum[-1] + self.len[-1]
        s = np.array(rows)
        self.ax, self.ay, self.bx, self.by = s[:, 0], s[:, 1], s[:, 2], s[:, 3]
        self.el, self.t0, self.t1 = s[:, 4].astype(int), s[:, 5], s[:, 6]
        self.dx, self.dy = self.bx - self.ax, self.by - self.ay
        self.l2 = self.dx * self.dx + self.dy * self.dy
        self.um = unit_m(merc_to_lonlat(self.pts[0][0], self.pts[0][1], B)[1])

    def near(self, x, y):
        """per stretch: distance of (x, y), fraction of its element at the nearest point, that point"""
        ax, ay = self.ax - x, self.ay - y
        t = np.clip(np.where(self.l2 > 0, -(ax * self.dx + ay * self.dy) / np.where(self.l2 > 0, self.l2, 1), 0.0), 0.0, 1.0)
        qx, qy = ax + t * self.dx, ay + t * self.dy
        return np.hypot(qx, qy), self.t0 + t * (self.t1 - self.t0), qx + x, qy + y

    def fits(self, course, margin):
        c = course * math.pi / 180.0
        cosang = (self.dx * math.sin(c) - self.dy * math.cos(c)) / np.sqrt(np.where(self.l2 > 0, self.l2, 1))
        return (self.l2 > 0) & (cosang >= math.cos(MAX_ANGLE * math.pi / 180.0) + margin)

    def at(self, part):
        """point and bearing at a fraction 0..1 of the route's length, along its straight stretches"""
        if not hasattr(self, "along"):
            self.along = np.concatenate(([0.0], np.cumsum(np.sqrt(self.l2))))
        s = min(max(part, 0.0), 1.0) * self.along[-1]
        i = min(int(np.searchsorted(self.along, s, side="right")) - 1, len(self.l2) - 1)
        f = (s - self.along[i]) / math.sqrt(self.l2[i]) if self.l2[i] > 0 else 0.0
        return (self.ax[i] + f * self.dx[i], self.ay[i] + f * self.dy[i],
                math.degrees(math.atan2(self.dx[i], -self.dy[i])) % 360)


def frow(row):
    f = row.replace("|", " ").split()
    return None if f[1] != "0" else (int(f[2]), float(f[3]), float(f[4]), float(f[5]), float(f[6]), int(f[7]),
                                     float(f[8]), float(f[9]), float(f[10]))


def check_follow(rt, fix, res):
    """a fix placed on the route with a fresh state: None if the driver's answer is right"""
    lon, lat, speed, course, _ = fix
    if res is None:
        return "error"
    flags, clon, clat, dist_m, bearing, index, done_m, left_m, left_s = res
    x, y = to_units(lon, lat)
    um = unit_m(lat)
    off = float(F(OFF_M / um))
    d, tt, qx, qy = rt.near(x, y)
    use_course = course >= 0 and not (0 <= speed < MIN_SPEED)
    sure = rt.fits(course, 1e-4) if use_course else np.ones(len(d), bool)
    maybe = rt.fits(course, -1e-4) if use_course else sure
    d_sure = d[sure].min() if sure.any() else math.inf
    d_maybe = d[maybe].min() if maybe.any() else math.inf
    d_c = dist_m / um
    on = bool(flags & ON)
    if d_sure <= off - TOL and not on:
        return "on the route (%.2f of %.2f units), flags %d" % (d_sure, off, flags)
    if d_maybe > off + TOL and on:
        return "not on the route (%.2f of %.2f units), flags %d" % (d_maybe, off, flags)
    mine = rt.el == index
    if not mine.any():
        return "no such route element"
    if on:
        mine &= maybe
        if not mine.any():
            return "the element does not run the way of the course"
        # the part of the route around its start is searched first (the state is fresh), the
        # whole route only if the fix is not on the route there
        inner = sure & (np.array(rt.cum)[rt.el] <= 150.0 / um) & (d <= off - TOL)
        if inner.any():
            if rt.cum[index] > 215.0 / um or d_c > d[inner].min() + TOL:
                return "a nearer part at the start of the route was passed over"
        elif d_c > d_sure + TOL and not (np.array(rt.cum)[rt.el][maybe & (d <= off + TOL)] <= 215.0 / um).any():
            return "not the nearest part of the route: %.3f, reference %.3f" % (d_c, d_sure)
        if flags & LEFT:
            return "on the route and left it"
    else:
        if flags:
            return "flags %d for a fresh state off the route" % flags
        if abs(d_c - d.min()) > TOL:
            return "nearest point of the route %.3f, reference %.3f" % (d_c, d.min())
    d_el = d[mine].min()
    if abs(d_el - d_c) > TOL:
        return "distance %.3f, reference for that element %.3f" % (d_c, d_el)
    best = np.nonzero(mine & (d <= d_el + TOL))[0]
    cx, cy = to_units(clon, clat)
    # (the driver rounds the point to a whole unit, and turning its lon/lat back into units
    # can lose one more)
    if not any(abs(qx[i] - cx) <= 1.6 and abs(qy[i] - cy) <= 1.6 for i in best):
        return "point on the route %d %d, reference %s" % (cx, cy, [(round(qx[i], 1), round(qy[i], 1)) for i in best][:3])
    if not any(abs((math.degrees(math.atan2(rt.dx[i], -rt.dy[i])) - bearing + 180) % 360 - 180) < 0.05 for i in best):
        return "bearing %.2f" % bearing
    if on:
        ok = False
        for i in best:
            part = (rt.cum[index] + tt[i] * rt.len[index]) / rt.total
            ref_done = rt.length_m * part
            if (abs(done_m - ref_done) <= 0.3 + 1e-4 * ref_done and abs(left_m - (rt.length_m - ref_done)) <= 0.3 + 1e-4 * rt.length_m
                    and abs(left_s - rt.time_s * (1 - part)) <= 0.05 + 1e-4 * rt.time_s):
                ok = True
                arrived = rt.length_m - ref_done
                if abs(arrived - ARRIVE_M) > 0.5 and bool(flags & ARRIVED) != (arrived <= ARRIVE_M):
                    return "arrival flag with %.1f m left" % arrived
        if not ok:
            return "progress %.2f m done, %.2f m and %.2f s left" % (done_m, left_m, left_s)
    elif abs(done_m) > 0.01:
        return "progress of a route not joined yet"
    return None


def drift_noise(rng, n, sigma, um, white):
    """position errors in file units: independent per fix, or drifting over 30 s with 1.5 m of jitter"""
    if white:
        return [(rng.gauss(0, sigma / um), rng.gauss(0, sigma / um)) for _ in range(n)]
    a = math.exp(-1.0 / 30.0)
    ex, ey, out = rng.gauss(0, sigma), rng.gauss(0, sigma), []
    for _ in range(n):
        ex = a * ex + math.sqrt(1 - a * a) * rng.gauss(0, sigma)
        ey = a * ey + math.sqrt(1 - a * a) * rng.gauss(0, sigma)
        out.append(((ex + rng.gauss(0, 1.5)) / um, (ey + rng.gauss(0, 1.5)) / um))
    return out


def fix_line(x, y, speed, course, t_s):
    lon, lat = merc_to_lonlat(x + 0.5, y + 0.5, B)
    return (round(lon, 9), round(lat, 9), speed, round(course, 3), 1700000000000 + int(round(1000 * t_s)))


# routes: from the start to the end of the first simulated drives
routes = []
for line, true, um in drives:
    rt = Route((int(true[0][0]), int(true[0][1])), (int(true[-1][0]), int(true[-1][1])))
    if rt.ok:
        routes.append(rt)
    if len(routes) == 10:
        break

# 3a. reference: single fixes with a fresh state
rng = random.Random(21)
bad3 = n3 = 0
kinds3 = collections.Counter()
for rt in routes:
    lines, fixes3 = [rt.req], []
    for k in range(max(1, n_fixes // (2 * len(routes)))):
        x, y, brg = rt.at(rng.random())
        x += rng.uniform(-60, 60) / rt.um
        y += rng.uniform(-60, 60) / rt.um
        r = rng.random()
        course = -1.0 if r < 0.15 else rng.uniform(0, 360) if r < 0.35 else (brg + rng.uniform(-70, 70)) % 360
        fx = fix_line(x, y, rng.choice((-1.0, 1.0, 2.0, 10.0)), course, k)
        fixes3.append(fx)
        lines += ["restart\n", "%.9f %.9f %.3f %.3f %d\n" % fx]
    res = [frow(l) for l in tool(lines) if l.startswith("F")]
    assert len(res) == len(fixes3)
    for fx, r in zip(fixes3, res):
        why = check_follow(rt, fx, r)
        n3 += 1
        kinds3["on the route" if r and r[0] & ON else "off the route"] += 1
        if why:
            bad3 += 1
            if bad3 <= 10:
                print("MISMATCH route", rt.req.split()[1:3], "fix %.7f %.7f speed %.1f course %.1f:" % fx[:4], why)
print("route following, reference: %d routes, %d fixes %s, MISMATCHES %d" % (len(routes), n3, dict(kinds3), bad3))


# 3b. driving the route: one fix per 'step' seconds at 50 km/h, with noise
def follow_drive(sigma, white, step, gap=None):
    rng = random.Random(300 + int(sigma) + 7 * white + step)
    v = 50 / 3.6
    on = false_left = back = total = arrived = 0
    errs = []
    for rt in routes:
        secs = rt.length_m / v                           # the drive takes this long
        n = int(secs)
        noise = drift_noise(rng, n + 2, sigma, rt.um, white)
        lines, truth = [rt.req], []
        for k in list(range(0, n + 1, step)) + [secs]:   # the last fix is at the goal
            if gap and gap[0] <= k < gap[1]:
                continue                                 # no fixes: a tunnel
            x, y, brg = rt.at(k / secs)
            e = noise[min(int(k), n + 1)]
            fx = fix_line(x + e[0], y + e[1], v, (brg + rng.gauss(0, 5.0 if sigma else 0.0)) % 360, k)
            lines.append("%.9f %.9f %.3f %.3f %d\n" % fx)
            truth.append(rt.length_m * k / secs)
        res = [frow(l) for l in tool(lines) if l.startswith("F")]
        last = 0.0
        for true_done, r in zip(truth, res):
            total += 1
            on += bool(r[0] & ON)
            false_left += bool(r[0] & LEFT)
            if r[0] & ON:
                errs.append(abs(r[6] - true_done))
                if os.environ.get("NAV_CHECK_DEBUG") and sigma == 0 and errs[-1] > 5:
                    print("   debug: route", rt.req.split()[1:], "true %.1f m, driver %.1f m, index %d of %d, dist %.2f"
                          % (true_done, r[6], r[5], len(rt.pts), r[3]))
                back += r[6] < last - 5.0
                last = r[6]
        arrived += any(r[0] & ARRIVED for r in res)
    errs.sort()
    return (100.0 * on / total, false_left, errs[len(errs) // 2], errs[int(len(errs) * 0.95)], errs[-1], back, arrived, total)


print("driving the route      on the route   'left the route' (false)   progress error median / 95 % / max   steps back   arrived")
bad_drive = 0
for name, sigma, white, step, gap in (("no noise", 0.0, 1, 1, None), ("5 m", 5.0, 1, 1, None), ("10 m", 10.0, 1, 1, None),
                                      ("10 m drifting", 10.0, 0, 1, None), ("5 m, a fix per 5 s", 5.0, 1, 5, None),
                                      ("5 m, 60 s without fixes", 5.0, 1, 1, (120, 180))):
    r = follow_drive(sigma, white, step, gap)
    print("  %-24s %5.1f %%   %3d of %d fixes        %5.1f m / %5.1f m / %5.1f m          %3d       %d of %d"
          % (name, r[0], r[1], r[7], r[2], r[3], r[4], r[5], r[6], len(routes)))
    if sigma <= 5.0 and (r[1] or r[6] != len(routes)):
        bad_drive += 1
    if sigma == 0.0 and (r[0] < 100.0 or r[4] > 2.0):
        bad_drive += 1
if bad_drive:
    print("FAILED: with at most 5 m of noise the route must never count as left and every drive must arrive;"
          " without noise every fix must be on the route and the progress right within 2 m")

# 3c. leaving the route: the fastest path to one goal is driven while the route leads to another
rng = random.Random(33)
delays, missed, early, cases = [], 0, 0, 0
for line, true, um in drives:
    A, Bn = (int(true[0][0]), int(true[0][1])), (int(true[-1][0]), int(true[-1][1]))
    goal = None
    for _ in range(200):
        g = rng.choice(junctions)
        if 500 < math.hypot(g[0] - Bn[0], g[1] - Bn[1]) * um < 2000:
            goal = g
            break
    rt = Route(A, goal) if goal else None
    if not rt or not rt.ok:
        continue
    dist = [rt.near(x, y)[0].min() * um for x, y, _, _ in true]                      # true distance to the route
    leave = next((i for i in range(len(dist) - 6) if all(d > OFF_M for d in dist[i:i + 6])), None)
    if leave is None or leave < 10:
        continue                                         # the drive never really leaves this route
    noise = drift_noise(rng, len(true), 5.0, um, 1)
    lines = [rt.req] + ["%.9f %.9f %.3f %.3f %d\n" % fix_line(x + noise[i][0], y + noise[i][1], v, (c + rng.gauss(0, 5.0)) % 360, i)
                         for i, (x, y, c, v) in enumerate(true)]
    res = [frow(l) for l in tool(lines) if l.startswith("F")]
    flagged = next((i for i, r in enumerate(res) if r[0] & LEFT), None)
    if os.environ.get("NAV_DRIVE_FILE") and not cases:
        # this drive as a file of fixes for the emulator (sdl_demo --fixes file --to lon,lat)
        open(os.environ["NAV_DRIVE_FILE"], "w").writelines(lines[1:])
        print("drive written to %s: %d fixes, it leaves the route at fix %d; the route's goal: --to %.6f,%.6f"
              % ((os.environ["NAV_DRIVE_FILE"], len(lines) - 1, leave + 1) + merc_to_lonlat(goal[0] + .5, goal[1] + .5, B)))
    cases += 1
    if flagged is None:
        missed += 1
    elif flagged < leave:
        early += 1
    else:
        delays.append(flagged - leave)
delays.sort()
if delays:
    print("leaving the route: %d drives; reported %d (after median %d s, at most %d s), too early %d, not reported %d"
          % (cases, len(delays), delays[len(delays) // 2], delays[-1], early, missed))
else:
    print("leaving the route: no drive of this run leaves its route")
sys.exit(1 if bad or low or bad3 or bad_drive or missed else 0)

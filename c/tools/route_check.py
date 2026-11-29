"""Check the C route search against a Python reference on the same file.
usage: route_check.py map.mmap n_routes [cache_kb]
Picks random junction pairs, runs mm_route_test, and compares the travel time with
  - the optimum on the full graph (Dijkstra, Python)
  - the same road hierarchy in Python: the one of the C search's last attempt, which the
    tool reports as steps of widening and narrowing. The times must match, and where C says
    "no route" that hierarchy must have none either.
Then the same number of routes whose start lies inside a road with a direction of travel
(mm_route_opts.start), for three turn-around costs: time and turn-around must match the
same rule in Python.
Environment: MM_ROUTE_TEST (the C tool, default ./mm_route_test), MINIMAP_PY (folder of
the Python reader, default ../../python from this file), MM_WEIGHT (search weight, default
1: only then the times must match), KM_MIN and KM_MAX (route lengths, default 1 to 35)."""
import sys, math, random, heapq, collections, subprocess, os
sys.path.insert(0, os.environ.get("MINIMAP_PY", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "python")))
from minimap_read import MiniMap
from minimap_common import merc_to_lonlat

SPEED = [110, 80, 60, 50, 50, 60, 50, 40, 40, 40, 40, 30, 10, 15, 30]
path, n_routes = sys.argv[1], int(sys.argv[2])
cache_kb = sys.argv[3] if len(sys.argv) > 3 else "200"
m = MiniMap(path)
B = m.bits


def elem_len(P, Q, s):
    c = math.hypot(Q[0] - P[0], Q[1] - P[1])
    if s == 0 or c == 0:
        return c
    u = 2 * abs(s) / c
    if u < 0.25:
        return c * (1 + 0.6667 * u * u)
    a = 2 * math.atan(u)
    return c * a / math.sin(a)


def bearing(P, Q):
    return math.degrees(math.atan2(Q[0] - P[0], -(Q[1] - P[1]))) % 360


G = collections.defaultdict(list)          # node -> [(node, length units, class)]
INNER = []                                 # points inside a road, for starts with a direction of travel:
#                                            (point, node before, node after, length to each, class, oneway, bearing)
for t in m.tiles():
    for p in m.read_tile(*t):
        P = p.start
        a, L, pend = P, 0.0, []
        for k, ((typ, x, y, s), nd) in enumerate(zip(p.elements, p.nodes)):
            L += elem_len(P, (x, y), s)
            if nd:
                G[a].append(((x, y), L, p.cls))
                if not p.oneway:
                    G[(x, y)].append((a, L, p.cls))
                INNER.extend((v, a, (x, y), la, L - la, p.cls, p.oneway, b) for v, la, b in pend)
                a, L, pend = (x, y), 0.0, []
            elif s == 0 and p.elements[k + 1][3] == 0:
                # a vertex between two straight elements that run nearly the same way
                b0, b1 = bearing(P, (x, y)), bearing((x, y), p.elements[k + 1][1:3])
                if abs((b1 - b0 + 180) % 360 - 180) < 20:
                    pend.append(((x, y), L, b0))
            P = (x, y)
nodes = list(G)


def dijkstra(s, g, ok=None, skip=None):
    """skip = (node, length): the road of that length from s to that node is not taken"""
    d = {s: 0.0}
    h = [(0.0, s)]
    done = set()
    while h:
        du, u = heapq.heappop(h)
        if u in done:
            continue
        done.add(u)
        if u == g:
            return du
        for v, L, c in G[u]:
            if ok and not ok(c, v):
                continue
            if skip and u == s and v == skip[0] and abs(L - skip[1]) <= 0.01 * skip[1] + 2:
                continue
            w = du + L * 3.6 / SPEED[c]
            if w < d.get(v, 1e30):
                d[v] = w
                heapq.heappush(h, (w, v))
    return None


def hierarchy(a, b, unit, widened, narrowed):
    """the driver's road hierarchy around a and b after that many steps of its retry loop"""
    near, mid, far = (d * 3 ** widened / unit for d in (1500, 6000, 20000))
    for _ in range(narrowed):
        far = max(far * 0.5, 3000 / unit)
        mid = min(mid, far)
        near = min(near, mid)

    def ok(c, v):
        if c <= 2 or 5 <= c <= 7:
            return True
        d = min(math.hypot(v[0] - a[0], v[1] - a[1]), math.hypot(v[0] - b[0], v[1] - b[1]))
        return d <= (near if c >= 10 else mid if c in (4, 9) else far)
    return ok


KM_MIN, KM_MAX = float(os.environ.get('KM_MIN', 1)), float(os.environ.get('KM_MAX', 35))
random.seed(11)
pairs = []
while len(pairs) < n_routes:
    a, b = random.choice(nodes), random.choice(nodes)
    km = math.hypot(a[0] - b[0], a[1] - b[1]) * 0.71 / 1000
    if KM_MIN < km < KM_MAX:
        pairs.append((a, b))
inp = "".join("%.9f %.9f %.9f %.9f\n" % (merc_to_lonlat(a[0] + .5, a[1] + .5, B) + merc_to_lonlat(b[0] + .5, b[1] + .5, B))
              for a, b in pairs)
env = dict(os.environ)
env.setdefault("MM_WEIGHT", "1")             # 1: the C search must equal the Python reference
print("weight", env["MM_WEIGHT"])
out = subprocess.run([os.environ.get("MM_ROUTE_TEST", "./mm_route_test"), cache_kb, path], input=inp, capture_output=True, text=True, env=env)
rows = [l.split() for l in out.stdout.splitlines()]
stats = collections.Counter()
worse, exact_bad, mem, ms_l, miss_l = [], 0, [], [], []
for (a, b), f in zip(pairs, rows):
    err = int(f[0])
    widened, narrowed = int(f[-2]), int(f[-1])
    unit = 40075016.686 * math.cos(math.radians((merc_to_lonlat(*a, B)[1] + merc_to_lonlat(*b, B)[1]) / 2)) / 2 ** B
    if err:
        stats["error %d" % err] += 1
        if err == -9 and dijkstra(a, b, hierarchy(a, b, unit, widened, narrowed)) is not None:
            exact_bad += 1               # "no route" although the hierarchy it searched has one
            print("no route in C, but in the reference", a, b, "widened", widened)
        continue
    t_c = float(f[1])
    att = int(f[8])
    s0 = (int(f[14]), int(f[15]))
    g0 = (int(f[16]), int(f[17]))
    if s0 != a or g0 != b:
        stats["snapped elsewhere"] += 1
    opt = dijkstra(a, b)
    if opt is None:
        stats["python: no route"] += 1
        continue
    opt *= unit
    worse.append(t_c / opt - 1)
    hier = dijkstra(a, b, hierarchy(a, b, unit, widened, narrowed))
    if hier is None or abs(hier * unit - t_c) > 1e-3 * hier * unit + 0.05:
        exact_bad += 1
        if env["MM_WEIGHT"] == "1":
            print("hierarchy mismatch", a, b, t_c, hier and hier * unit, "widened", widened, "narrowed", narrowed)
    if widened:
        stats["widened"] += 1
    if narrowed:
        stats["narrowed"] += 1
    stats["attempts %d" % att] += 1
    mem.append(int(f[4]))
    ms_l.append(float(f[9]))
    miss_l.append(int(f[12]))
worse.sort()
print(out.stderr.strip())
print(f"routes {len(rows)}: {dict(stats)}")
print(f"C time vs optimum: median +{worse[len(worse) // 2] * 100:.2f}%, p90 +{worse[int(len(worse) * .9)] * 100:.2f}%, "
      f"worst +{worse[-1] * 100:.2f}%, optimal {sum(1 for w in worse if w < 1e-4)}, below optimum {sum(1 for w in worse if w < -1e-3)}")
print(f"C vs same hierarchy in Python: mismatches {exact_bad}" + (" (expected with weight > 1)" if env["MM_WEIGHT"] != "1" else ""))
print(f"nodes max {max(mem)}, median {sorted(mem)[len(mem) // 2]}; ms median {sorted(ms_l)[len(ms_l) // 2]:.1f}, "
      f"max {max(ms_l):.1f}; tile decodes median {sorted(miss_l)[len(miss_l) // 2]}, max {max(miss_l)}")

# ---------------------------------------------------------------- starts with a direction of travel
# The start is a point inside a road and the vehicle travels one way along it
# (mm_route_opts.start). The route must leave that way, or turn around on the spot if every
# other way is slower by more than the turn-around time. Reference: the same hierarchy in
# Python from the junction ahead and from the junction behind.
random.seed(12)
cases = []
while len(cases) < n_routes:
    v, na, nb, la, lb, cls, oneway, brg = random.choice(INNER)
    g = random.choice(nodes)
    if not KM_MIN < math.hypot(v[0] - g[0], v[1] - g[1]) * 0.71 / 1000 < KM_MAX:
        continue
    fwd = oneway or random.random() < 0.5              # travelling in drawing direction, or against it
    cases.append((v, g, (nb, lb) if fwd else (na, la), None if oneway else ((na, la) if fwd else (nb, lb)),
                  cls, brg if fwd else (brg + 180) % 360))
inp = "".join("%.9f %.9f %.9f %.9f %.3f\n" % (merc_to_lonlat(v[0] + .5, v[1] + .5, B) + merc_to_lonlat(g[0] + .5, g[1] + .5, B) + (c,))
              for v, g, _, _, _, c in cases)
for turn_s in (60.0, 5.0, -1.0):
    env["MM_UTURN_S"] = "%g" % turn_s
    out = subprocess.run([os.environ.get("MM_ROUTE_TEST", "./mm_route_test"), cache_kb, path], input=inp, capture_output=True, text=True, env=env)
    stats = collections.Counter()
    bad = turned = 0
    noise = [l for l in out.stderr.splitlines() if not l.startswith("cache ")]
    if noise or len(out.stdout.splitlines()) != len(cases):      # the tool failed or complained
        print("\n".join(noise[:20]))
        bad += 1
    for (v, g, ahead, behind, cls, _), row in zip(cases, out.stdout.splitlines()):
        f = row.split()
        unit = 40075016.686 * math.cos(math.radians((merc_to_lonlat(*v, B)[1] + merc_to_lonlat(*g, B)[1]) / 2)) / 2 ** B
        ok = hierarchy(v, g, unit, int(f[-2]), int(f[-1]))   # the one of the C search's last attempt

        def way(end, other):                             # seconds through the end 'end' of the start's road
            if end is None:
                return None
            # on a two-way road the route does not come back from there over the start's own segment
            rest = dijkstra(end[0], g, ok, (other[0], end[1] + other[1]) if other else None)
            return None if rest is None else (end[1] * 3.6 / SPEED[cls] + rest) * unit

        t_ahead, t_back = way(ahead, behind), way(behind, ahead)
        cost = turn_s if turn_s >= 0 else 1e5            # negative: only if there is no other way
        if t_back is not None and (t_ahead is None or t_back + cost < t_ahead):
            ref, ref_turn = t_back, 1
        else:
            ref, ref_turn = t_ahead, 0
        if int(f[0]):
            stats["error %d" % int(f[0])] += 1
            bad += ref is not None and int(f[0]) == -9   # "no route" although the reference has one
            continue
        if (int(f[14]), int(f[15])) != v:
            stats["start on another road"] += 1
            continue
        stats["compared"] += 1
        if int(f[-2]) or int(f[-1]):
            stats["of them widened or narrowed"] += 1
        turned += int(f[19])
        if ref is None or int(f[19]) != ref_turn or abs(float(f[1]) - ref) > 1e-3 * ref + 0.05:
            # a tie within the tolerance may be decided either way
            alt = t_ahead if ref_turn else t_back
            if not (alt is not None and ref is not None and abs(alt + (0 if ref_turn else cost) - ref - (cost if ref_turn else 0)) < 0.2
                    and abs(float(f[1]) - alt) <= 1e-3 * alt + 0.05):
                bad += 1
                if env["MM_WEIGHT"] == "1":
                    print("directed start mismatch", v, g, "C", f[1], f[19], "reference", ref, ref_turn)
    print(f"starts with a direction, turn-around {'only without another way' if turn_s < 0 else '%g s' % turn_s}: {dict(stats)}, "
          f"begin with a turn-around {turned}, mismatches {bad}" + (" (expected with weight > 1)" if env["MM_WEIGHT"] != "1" else ""))

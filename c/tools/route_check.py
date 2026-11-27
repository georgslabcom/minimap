"""Check the C route search against a Python reference on the same file.
usage: route_check.py map.mmap n_routes [cache_kb]
Picks random junction pairs, runs /tmp/mm_route_test, and compares the travel time with
  - the optimum on the full graph (Dijkstra, Python)
  - the same road hierarchy in Python (must match exactly when the C search needed 1 attempt)"""
import sys, math, random, heapq, collections, subprocess, os
import os
sys.path.insert(0, os.environ.get("MINIMAP_PY", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "minimap")))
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


G = collections.defaultdict(list)          # node -> [(node, length units, class)]
for t in m.tiles():
    for p in m.read_tile(*t):
        P = p.start
        a, L = P, 0.0
        for (typ, x, y, s), nd in zip(p.elements, p.nodes):
            L += elem_len(P, (x, y), s)
            P = (x, y)
            if nd:
                G[a].append((P, L, p.cls))
                if not p.oneway:
                    G[P].append((a, L, p.cls))
                a, L = P, 0.0
nodes = list(G)


def dijkstra(s, g, ok=None):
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
            w = du + L * 3.6 / SPEED[c]
            if w < d.get(v, 1e30):
                d[v] = w
                heapq.heappush(h, (w, v))
    return None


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
    if err:
        stats["error %d" % err] += 1
        continue
    t_c = float(f[1])
    att = int(f[8])
    s0 = (int(f[14]), int(f[15]))
    g0 = (int(f[16]), int(f[17]))
    if s0 != a or g0 != b:
        stats["snapped elsewhere"] += 1
    unit = 40075016.686 * math.cos(math.radians((merc_to_lonlat(*a, B)[1] + merc_to_lonlat(*b, B)[1]) / 2)) / 2 ** B
    opt = dijkstra(a, b)
    if opt is None:
        stats["python: no route"] += 1
        continue
    opt *= unit
    worse.append(t_c / opt - 1)
    if att == 1:
        near, mid, far = 1500 / unit, 6000 / unit, 20000 / unit

        def ok(c, v):                    # the driver's road hierarchy
            if c <= 2 or 5 <= c <= 7:
                return True
            d = min(math.hypot(v[0] - a[0], v[1] - a[1]), math.hypot(v[0] - b[0], v[1] - b[1]))
            return d <= (near if c >= 10 else mid if c in (4, 9) else far)
        hier = dijkstra(a, b, ok) * unit
        if abs(hier - t_c) > 1e-3 * hier + 0.05:
            exact_bad += 1
            if env["MM_WEIGHT"] == "1":
                print("hierarchy mismatch", a, b, t_c, hier)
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

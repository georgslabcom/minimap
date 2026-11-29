"""Run the driver on a fixed set of inputs and compare two such runs: before and after a change.
usage: regress.py run OUT MAPS [--jobs N] [--borders POLY [--border-views N]]
       regress.py compare A B

run      writes the inputs to OUT/inputs and one result file per job to OUT, using mm_probe.
         MAPS is the folder with the state maps of Germany (hamburg.mmap, bayern.mmap, ...,
         encoded with --coord-bits 25 --tile-level 13); jobs whose maps are missing are left
         out. Run it once with the driver before the change and once after, into two folders.
         At the end it checks the run against itself: a frame drawn through a cache must
         equal the frame drawn without one, the render statistics must equal the callbacks,
         and the house numbers must not depend on the cache or the storage port.
compare  tells for every result file of A what is different in B. A route that was found
         must be the same route (time, length, points, hash); a route that is found now and
         was not before is listed, not counted as a difference. Everything else is compared
         line by line. Exit code 1 if something differs.

The set (63 jobs with all 16 maps; a minute and a half with 2 jobs on a 4-core PC):
  routes   700 requests in Bavaria and 500 in Hamburg between random points, with caches of
           16, 48, 64, 200 and 4096 KiB; Bavaria also with weight 1, Hamburg also with the
           cache kept between requests; 250 Hamburg requests with a course at the start
           (also at 64 KiB with "turn around only if there is no other way"); 60 requests
           across Schleswig-Holstein, Hamburg and Niedersachsen
  numbers  every house number of every map, without a cache and with 200 KiB; Bavaria,
           Baden-Wuerttemberg and Hamburg also through the read port and with 8 KiB
  frames   120 views of Hamburg, 280 of Bavaria with Baden-Wuerttemberg (200 of them at
           house-number zoom in the five tiles whose road pieces are longer than
           MM_ADDR_POLY), 450 of Hamburg with all maps open; without a cache and with 16,
           200 and 2048 KiB, two frames each
  --borders POLY (the folder with the states' .poly outlines): also the street labels of
           views along the borders of seven states with their neighbours' maps open, and
           how often the same text is labelled twice within 260 pixels of itself

Every job is one mm_probe process that needs little more memory than its maps; --jobs sets
how many run at once (default 2).
Environment: MM_PROBE (the C tool, default ./mm_probe)."""
import sys, os, math, random, re, subprocess, collections
from concurrent.futures import ThreadPoolExecutor

PROBE = os.environ.get("MM_PROBE", "./mm_probe")
BITS, LEVEL = 25, 13                       # grid of the state maps
LONG_PIECE_TILES = ((4392, 2860), (4332, 2864), (4275, 2850), (4277, 2850), (4275, 2857))
BORDERS = {                                # views along this state's outline, with these maps open
    "hamburg": ("schleswig-holstein", "hamburg", "niedersachsen"),
    "bremen": ("niedersachsen", "bremen"),
    "berlin": ("brandenburg", "berlin"),
    "saarland": ("rheinland-pfalz", "saarland"),
    "hessen": ("hessen", "rheinland-pfalz", "nordrhein-westfalen", "niedersachsen", "thueringen", "bayern",
               "baden-wuerttemberg"),
    "thueringen": ("thueringen", "hessen", "niedersachsen", "sachsen-anhalt", "sachsen", "bayern"),
    "baden-wuerttemberg": ("baden-wuerttemberg", "bayern", "hessen", "rheinland-pfalz"),
}


# ---------------------------------------------------------------- inputs
def requests(box, n, seed, km_min, km_max):
    """n route requests inside a box: a random point and a second one km_min..km_max away"""
    random.seed(seed)
    x0, y0, x1, y1 = box
    out = []
    while len(out) < n:
        a, b = random.uniform(x0, x1), random.uniform(y0, y1)
        d = random.uniform(km_min, km_max)
        t = random.uniform(0, 2 * math.pi)
        c = a + d * math.sin(t) / (111.32 * math.cos(math.radians(b)))
        e = b + d * math.cos(t) / 111.32
        if x0 <= c <= x1 and y0 <= e <= y1:
            out.append("%.6f %.6f %.6f %.6f" % (a, b, c, e))
    return out


def lonlat(x, y):
    n = 1 << BITS
    return x / n * 360 - 180, math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n))))


def write_inputs(folder, poly, border_views):
    os.makedirs(folder, exist_ok=True)
    files = {}
    files["bayern"] = requests((10.2, 47.7, 13.0, 50.0), 700, 11, 1, 40)
    files["hamburg"] = requests((9.80, 53.45, 10.20, 53.65), 500, 12, 0.5, 20)
    random.seed(21)
    files["hamburg_course"] = [l + " %d" % random.randrange(360) for l in files["hamburg"][:250]]
    random.seed(22)
    files["three_maps"] = ["%.6f %.6f %.6f %.6f" % (random.uniform(9.6, 10.4), random.uniform(53.2, 54.0),
                                                   random.uniform(9.6, 10.4), random.uniform(53.2, 54.0))
                           for _ in range(60)]
    random.seed(23)
    v = []
    for _ in range(120):
        z = random.choice([9, 11, 12.5, 14, 15, 16, 17, 18, 19])
        v.append("%.6f %.6f %g %d %d" % (random.uniform(9.85, 10.15), random.uniform(53.48, 53.63), z,
                                         random.choice([240, 320, 900]), random.choice([240, 280, 700])))
    files["views_hamburg"] = v
    v = []
    sh = BITS - LEVEL
    for tx, ty in LONG_PIECE_TILES:
        for _ in range(40):
            x = (tx + random.random()) * (1 << sh)
            y = (ty + random.random()) * (1 << sh)
            v.append("%.6f %.6f %g %d %d" % (lonlat(x, y) + (random.choice([17, 18, 19]), 900, 700)))
    for _ in range(80):
        v.append("%.6f %.6f %g %d %d" % (random.uniform(10.5, 12.5), random.uniform(48.0, 49.8),
                                         random.choice([8, 11, 14, 16, 18]), 320, 280))
    files["views_bayern"] = v
    random.seed(41)
    v = []
    for _ in range(300):
        v.append("%.6f %.6f %g %d %d" % (random.uniform(9.85, 10.15), random.uniform(53.48, 53.63),
                                         random.choice([12, 13, 14, 15, 16, 17, 18]), 240, 280))
    for _ in range(150):
        v.append("%.6f %.6f %g %d %d" % (random.uniform(9.85, 10.15), random.uniform(53.48, 53.63),
                                         random.choice([12, 13, 14, 15, 16, 17]), 1000, 618))
    files["views_all_maps"] = v
    if poly:
        random.seed(33)
        for state in BORDERS:
            path = os.path.join(poly, state + ".poly")
            if not os.path.exists(path):
                continue
            pts = []
            for l in open(path):
                f = l.split()
                if len(f) == 2:
                    try:
                        pts.append((float(f[0]), float(f[1])))
                    except ValueError:
                        pass
            v = []
            for _ in range(border_views):
                k = random.randrange(len(pts))
                (xa, ya), (xb, yb) = pts[k], pts[(k + 1) % len(pts)]
                t = random.random()
                if abs(xb - xa) > 0.3 or abs(yb - ya) > 0.3:      # the jump between two rings
                    t = 0
                v.append("%.6f %.6f %g %d %d" % (xa + t * (xb - xa) + random.uniform(-0.004, 0.004),
                                                 ya + t * (yb - ya) + random.uniform(-0.003, 0.003),
                                                 random.choice([15, 15.5, 16, 16.5, 17]), 900, 700))
            files["border_" + state] = v
    for name, lines in files.items():
        with open(os.path.join(folder, name + ".txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
    return files


# ---------------------------------------------------------------- run
def run(out, maps, jobs, poly, border_views):
    inp = os.path.join(out, "inputs")
    files = write_inputs(inp, poly, border_views)

    def mp(*names):
        paths = [os.path.join(maps, n + ".mmap") for n in names]
        return paths if all(os.path.exists(p) for p in paths) else None

    todo = []                                  # (result file, arguments, input, environment)

    def job(name, args, maps_, stdin=None, env=None):
        if maps_:
            todo.append((name, args + maps_, stdin, env or {}))

    for kb in (16, 48, 64, 200, 4096):
        job("routes_bayern_%d" % kb, ["routes", str(kb)], mp("bayern"), "bayern")
        job("routes_hamburg_%d" % kb, ["routes", str(kb)], mp("hamburg"), "hamburg")
    job("routes_bayern_200_weight1", ["routes", "200"], mp("bayern"), "bayern", {"MM_WEIGHT": "1"})
    job("routes_hamburg_200_warm", ["routes", "200"], mp("hamburg"), "hamburg", {"MM_WARM": "1"})
    job("routes_hamburg_course_200", ["routes", "200"], mp("hamburg"), "hamburg_course")
    job("routes_hamburg_course_64_noturn", ["routes", "64"], mp("hamburg"), "hamburg_course", {"MM_UTURN_S": "-1"})
    job("routes_three_maps_1000", ["routes", "1000"], mp("schleswig-holstein", "hamburg", "niedersachsen"),
        "three_maps")
    states = sorted(f[:-5] for f in os.listdir(maps) if f.endswith(".mmap"))
    for s in states:
        for kb in (0, 200) + ((-1, 8) if s in ("bayern", "baden-wuerttemberg", "hamburg") else ()):
            job("numbers_%s_%d" % (s, kb), ["numbers", str(kb)], mp(s))
    for kb in (0, 16, 200, 2048):
        job("frames_hamburg_%d" % kb, ["frames", str(kb), "2"], mp("hamburg"), "views_hamburg")
        job("frames_bayern_%d" % kb, ["frames", str(kb), "2"], mp("bayern", "baden-wuerttemberg"), "views_bayern")
    if len(states) > 1 and "hamburg" in states:
        for kb in (0, 200):
            job("frames_all_maps_%d" % kb, ["frames", str(kb), "2"], mp("hamburg", *[s for s in states if s != "hamburg"]),
                "views_all_maps")
    for state, open_maps in BORDERS.items():
        if "border_" + state in files:
            job("labels_border_" + state, ["labels", "0"], mp(*open_maps), "border_" + state)

    def one(j):
        name, args, stdin, env = j
        with open(os.path.join(out, name + ".txt"), "w") as o:
            i = open(os.path.join(inp, stdin + ".txt")) if stdin else subprocess.DEVNULL
            r = subprocess.run([PROBE] + args, stdin=i, stdout=o, stderr=subprocess.DEVNULL, env={**os.environ, **env})
        return name, r.returncode

    failed = []
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        for name, code in pool.map(one, todo):
            if code:
                failed.append(name)
    print("%d jobs written to %s" % (len(todo), out) + (", FAILED: " + " ".join(failed) if failed else ""))
    problems = len(failed) + self_check(out)
    return 1 if problems else 0


def read(folder, name):
    with open(os.path.join(folder, name)) as f:
        return f.read().splitlines()


def self_check(out):
    """what must hold within one run"""
    problems = 0
    names = sorted(f for f in os.listdir(out) if f.endswith(".txt"))
    frames = collections.defaultdict(dict)
    numbers = collections.defaultdict(set)
    for n in names:
        m = re.match(r"frames_(.*)_(\d+)\.txt", n)
        if m:
            lines = read(out, n)
            frames[m.group(1)][int(m.group(2))] = [l for l in lines if not l.startswith("#")]
            summary = [l for l in lines if l.startswith("#")]
            if not summary or " in 0;" not in summary[0]:
                problems += 1
                print("statistics differ from the callbacks:", n, summary)
        m = re.match(r"numbers_(.*)_(-?\d+)\.txt", n)
        if m:
            numbers[m.group(1)].add(tuple(re.findall(r"(\d+) numbers, hash (\w+), not valid UTF-8 (\d+)", read(out, n)[0])))
    for name, by_kb in sorted(frames.items()):
        ref = by_kb.get(0)
        if ref is None:
            continue
        for kb, lines in sorted(by_kb.items()):
            d = sum(a != b for a, b in zip(ref, lines)) + abs(len(ref) - len(lines))
            # the two frames of a view must be equal too
            d2 = sum(len(set(c.split()[1] for c in l.split(" | ")[1:])) != 1 for l in lines)
            if d or d2:
                problems += 1
                print("frames %s, cache %d KiB: %d views differ from the frames without a cache, %d views whose two "
                      "frames differ" % (name, kb, d, d2))
    for name, hashes in sorted(numbers.items()):
        if len(hashes) != 1:
            problems += 1
            print("house numbers of %s depend on the cache or the storage port: %s" % (name, sorted(hashes)))
    borders = [n for n in names if n.startswith("labels_border_")]
    if borders:
        views = labels = pairs = with_pair = 0
        for n in borders:
            for l in read(out, n):
                L = [(m.group(1), int(m.group(2)), int(m.group(3))) for m in re.finditer(r"\[([^\]@]*)@(-?\d+),(-?\d+)\]", l)]
                p = sum(L[i][0] == L[j][0] and (L[i][1] - L[j][1]) ** 2 + (L[i][2] - L[j][2]) ** 2 < 260 * 260
                        for i in range(len(L)) for j in range(i))
                views += 1
                labels += len(L)
                pairs += p
                with_pair += p > 0
        print("border views %d, street labels %d: the same text twice within 260 pixels %d times, in %d views"
              % (views, labels, pairs, with_pair))
    print("checks within the run:", "%d PROBLEMS" % problems if problems else
          "frames through a cache equal frames without, statistics equal the callbacks, "
          "house numbers the same for every cache and port")
    return problems


# ---------------------------------------------------------------- compare
def compare(a, b):
    differ = 0
    total = collections.Counter()
    for n in sorted(f for f in os.listdir(a) if f.endswith(".txt")):
        if not os.path.exists(os.path.join(b, n)):
            print("%-40s missing in %s" % (n, b))
            differ += 1
            continue
        A, B = read(a, n), read(b, n)
        if n.startswith("routes_"):
            c = collections.Counter()
            for x, y in zip(A, B):
                x, y = x.split(), y.split()
                ex, ey = int(x[0]), int(y[0])
                if ex == -8 and ey == -8:
                    continue                           # no road at start or goal
                if ex == 0:
                    k = "same route" if x[:6] == y[:6] else ("ANOTHER ROUTE" if ey == 0 else "LOST (%d)" % ey)
                elif ey == 0:
                    k = "found now (was %d)" % ex
                else:
                    k = "fails as before" if ex == ey else "fails with %d (was %d)" % (ey, ex)
                c[k] += 1
            bad = sum(v for k, v in c.items() if k.startswith(("ANOTHER", "LOST"))) + abs(len(A) - len(B))
            differ += bad
            total.update(c)
            if bad or any(not k.startswith(("same", "fails as")) for k in c):
                print("%-40s %s" % (n, dict(sorted(c.items()))))
        else:
            la, lb = [l for l in A if not l.startswith("#")], [l for l in B if not l.startswith("#")]
            d = sum(x != y for x, y in zip(la, lb)) + abs(len(la) - len(lb))
            differ += d
            if d:
                print("%-40s %d of %d lines differ" % (n, d, len(la)))
            sa, sb = [l for l in A if l.startswith("#")], [l for l in B if l.startswith("#")]
            if sa != sb:                               # decodes and cache use may change: shown, not counted
                print("%-40s before %s\n%-40s after  %s" % (n, " ".join(sa), "", " ".join(sb)))
    print("routes:", dict(sorted(total.items())))
    print("DIFFERENCES: %d" % differ if differ else "no differences")
    return 1 if differ else 0


if __name__ == "__main__":
    a = sys.argv[1:]

    def opt(name, default):
        if name in a:
            i = a.index(name)
            v = a[i + 1]
            del a[i:i + 2]
            return v
        return default

    jobs = int(opt("--jobs", "2"))
    poly = opt("--borders", None)
    border_views = int(opt("--border-views", "2000"))
    if len(a) == 3 and a[0] == "run":
        os.makedirs(a[1], exist_ok=True)
        sys.exit(run(a[1], a[2], jobs, poly, border_views))
    if len(a) == 3 and a[0] == "compare":
        sys.exit(compare(a[1], a[2]))
    sys.exit(__doc__)

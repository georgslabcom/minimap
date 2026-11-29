"""Check the C driver's house numbers against the Python reader on the same file.
usage: addr_check.py map.mmap [cache_kb] [tx,ty ...]
Every house number of every tile (or of the tiles given) from mm_addresses_in_tile must
agree with MiniMap.addresses_in_tile(): the same numbers in the same order, text, street
name, postcode and side equal, the position within 1.5 units (the driver rounds to whole
units and computes in float), the road direction within 0.02. A number that lies on a
vertex of its road may have the direction of either element there: float and double can
round its distance to different sides.
cache_kb: tile cache of the driver in KiB, 0 = none (default), -1 = none and the file read
through the read port.
The driver's numbers are read tile by tile as they are printed, so the memory needed is that
of one tile whatever the size of the map. A large state map takes minutes; run one at a time.
Environment: MM_PROBE (the C tool, default ./mm_probe), MINIMAP_PY (folder of the Python
reader, default ../../python from this file)."""
import sys, subprocess, os, math, collections
sys.path.insert(0, os.environ.get("MINIMAP_PY", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "python")))
from minimap_read import MiniMap, _chord_polyline, _point_at

ADDR_TEXT = 24                  # MM_ADDR_TEXT of the driver: longer texts are cut
POS_TOL, DIR_TOL = 1.5, 0.02

path = sys.argv[1]
args = sys.argv[2:]
cache_kb = args.pop(0) if args and "," not in args[0] else "0"
only = {tuple(int(v) for v in a.split(",")) for a in args}
m = MiniMap(path)
if not m.has_addresses:
    sys.exit("%s has no house numbers" % path)
postcodes = m._addr_header()["postcodes"]


def cut(text):
    """the first ADDR_TEXT - 1 bytes of a text, ending on a whole UTF-8 character"""
    b = text.encode("utf-8")
    if len(b) < ADDR_TEXT:
        return b
    b = b[:ADDR_TEXT - 1]
    while b:
        try:
            b.decode("utf-8")
            return b
        except UnicodeDecodeError:
            b = b[:-1]
    return b


def vertex_directions(t):
    """per house number of a tile, in the order of addresses_in_tile(): the road directions
    just before and just after its place (None for individual points)"""
    ranges, points = m.address_records(*t)
    pieces = m.read_tile(*t) if ranges else []
    res = []
    for idx, side, step, first, last, s0, s1, pc, sfx in ranges:
        poly = _chord_polyline(pieces[idx])
        for n, _ in [(n, "") for n in ([first] if step == 0 else range(first, last + 1, step))] + sfx:
            s = s0 if last == first else s0 + (n - first) * (s1 - s0) / (last - first)
            res.append([_point_at(poly, s + e)[2:] for e in (-0.05, 0.05)])
    return res + [None] * len(points)


def driver_tiles():
    """(tile, its house numbers as lists of fields) for every tile of the map, in the order
    the driver prints them; nothing of an earlier tile is kept"""
    proc = subprocess.Popen([os.environ.get("MM_PROBE", "./mm_probe"), "numbers", cache_kb, path, "list"],
                            stdout=subprocess.PIPE)
    tile, rows = None, []
    for line in proc.stdout:
        line = line.rstrip(b"\n")
        if line.startswith(b"T ") and b"\t" not in line:
            if tile is not None:
                yield tile, rows
            tile, rows = tuple(int(v) for v in line.split()[1:3]), []
        elif line:
            rows.append(line.split(b"\t"))
    if tile is not None:
        yield tile, rows
    if proc.wait():
        sys.exit("mm_probe failed")


bad = collections.Counter()
n_tiles = n_numbers = at_vertex = 0
worst_pos = worst_dir = 0.0
shown = 0
todo = set(m.address_tiles())
if only:
    todo &= only
for t, c in driver_tiles():
    if t not in todo:
        if c and not only:
            bad["count"] += 1
            print("tile", t, "has", len(c), "numbers in C and none in Python")
        continue
    todo.discard(t)
    py = m.addresses_in_tile(*t)
    n_tiles += 1
    n_numbers += len(py)
    if len(py) != len(c):
        bad["count"] += 1
        print("tile", t, "has", len(c), "numbers in C,", len(py), "in Python")
        continue
    beside = None
    for k_num, ((x, y, text, name, pc, side, dx, dy), f) in enumerate(zip(py, c)):
        why = []
        # a number of a range is digits and one letter byte; a point's text is UTF-8 and may be cut
        want = cut(text) if side is None else text.encode("latin-1", "replace")
        if f[0] != want:
            why.append("text")
        d = math.hypot(int(f[1]) - x, int(f[2]) - y)
        worst_pos = max(worst_pos, d)
        if d > POS_TOL:
            why.append("position")
        dd = math.hypot(float(f[3]) - dx, float(f[4]) - dy)
        if dd > DIR_TOL and side is not None:
            beside = beside or vertex_directions(t)
            if any(math.hypot(float(f[3]) - a, float(f[4]) - b) <= DIR_TOL for a, b in beside[k_num]):
                at_vertex += 1                # the direction of the other element at a vertex
                dd = 0.0
        worst_dir = max(worst_dir, dd)
        if dd > DIR_TOL:
            why.append("direction")
        if int(f[5]) != (-1 if side is None else side):
            why.append("side")
        if int(f[6]) != (0xFFFFFFFF if name is None else name):
            why.append("name")
        k = int(f[7])
        if (postcodes[k] if k < len(postcodes) else None) != (pc or ""):
            why.append("postcode")
        for w in why:
            bad[w] += 1
        if why and shown < 20:
            shown += 1
            print("tile", t, "number", text, ":", ", ".join(why), "| C", [v.decode("utf-8", "replace") for v in f[:8]],
                  "| Python", (round(x, 2), round(y, 2), round(dx, 4), round(dy, 4), side, name, pc))

for t in sorted(todo):
    bad["count"] += 1
    print("tile", t, "has house numbers in Python and was not listed by the driver")
total = sum(bad.values())
print(f"{os.path.basename(path)}, cache {cache_kb}: {n_tiles} tiles, {n_numbers} house numbers, MISMATCHES {total}"
      + (f" {dict(bad)}" if total else "")
      + f"; largest difference: position {worst_pos:.2f} units, direction {worst_dir:.4f}"
      + (f"; {at_vertex} on a vertex with the direction of the other element" if at_vertex else ""))
sys.exit(1 if total else 0)

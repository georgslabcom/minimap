"""Compare the C driver's dump with the Python reader: tiles, pieces, elements, names.
usage: compare_c.py map.mmap
Environment: MM_DUMP (the C tool, default ./mm_dump), MINIMAP_PY (folder of the Python
reader, default ../../python from this file)."""
import sys, subprocess, time
import os
sys.path.insert(0, os.environ.get("MINIMAP_PY", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "python")))
from minimap_read import MiniMap
from minimap_common import NAME_REF_SEP

path = sys.argv[1]
for mode in ([], ["mapped"]):
    t0 = time.time()
    out = subprocess.run([os.environ.get("MM_DUMP", "./mm_dump"), path] + mode, capture_output=True, text=True, check=True).stdout
    tc = time.time() - t0
    m = MiniMap(path)
    tiles = {(int(a), int(b)) for a, b in (l.split()[1:3] for l in out.splitlines() if l.startswith("T "))}
    py_tiles = set(m.tiles())
    py = []
    for t in sorted(py_tiles, key=lambda t: (t[1], t[0])):
        py.append(("T", t + (m.tile_extent(*t) or ())))
        for p in m.read_tile(*t):
            py.append(("P", (p.cls, -1 if p.name_index is None else p.name_index, p.oneway, p.start[0], p.start[1], len(p.elements))))
            nodes = p.nodes or [False] * (len(p.elements) - 1) + [True]
            for (typ, x, y, s), nd in zip(p.elements, nodes):
                py.append(("E", (typ, x, y, s, int(nd))))
    c = []
    names_c = {}
    for l in out.splitlines():
        f = l.split(" ", 2) if l.startswith("N ") else l.split()
        if f[0] == "T":
            c.append(("T", tuple(int(v) for v in f[1:]) if m.off_extents else (int(f[1]), int(f[2]))))
        elif f[0] == "P":
            c.append(("P", tuple(int(v) for v in f[1:])))
        elif f[0] == "E":
            c.append(("E", (int(f[1]), int(f[2]), int(f[3]), float(f[4]), int(f[5]))))
        elif f[0] == "N":
            names_c[int(f[1])] = (f[2] if len(f) > 2 else "")
    bad = 0
    max_ds = 0.0
    if len(c) != len(py):
        print("length differs", len(c), len(py)); bad += 1
    for a, b in zip(c, py):
        if a[0] != b[0]:
            bad += 1; continue
        if a[0] == "E":
            if a[1][:3] != b[1][:3] or a[1][4] != b[1][4]:
                bad += 1
            ds = abs(a[1][3] - b[1][3])
            max_ds = max(max_ds, ds)
            if ds > 0.05 + 1e-4 * abs(b[1][3]):
                bad += 1
        elif a[1] != b[1]:
            bad += 1
    nb = sum(1 for i in range(m.h["n_names"]) if names_c.get(i) != m.name(i).replace(NAME_REF_SEP, "|"))
    # place names (L x y type name_index), all tiles in grid order
    TYPES = ["city", "town", "village"]
    pl_c = [tuple(int(v) for v in l.split()[1:]) for l in out.splitlines() if l.startswith("L ")]
    pl_py = [(x, y, TYPES.index(t), nm) for ty in range(m.h["tile_y0"], m.h["tile_y0"] + m.h["tiles_h"])
             for tx in range(m.h["tile_x0"], m.h["tile_x0"] + m.h["tiles_w"])
             for x, y, t, nm in (m.places_in_tile(tx, ty) if m.has_places else [])]
    pbad = len(pl_c) != len(pl_py) or any(a[:3] != b[:3] or names_c.get(a[3]) != b[3] for a, b in zip(pl_c, pl_py))
    n_el = sum(1 for x in py if x[0] == "E")
    print(f"[{'mapped' if mode else 'read() callback'}] C dump {tc:.2f} s: tiles {len(tiles)}/{len(py_tiles)}, "
          f"records compared {len(py)} ({n_el} elements), mismatches {bad}, max sagitta diff {max_ds:.4f} units, "
          f"names {m.h['n_names']} mismatches {nb}, places {len(pl_py)} {'MISMATCH' if pbad else 'ok'}")

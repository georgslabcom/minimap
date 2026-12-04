#!/usr/bin/env python3
"""minimap viewer — opens .mmap files directly. Standard library only (tkinter).

    python3 minimap_view.py hamburg.mmap [more.mmap ...] [--center LON,LAT] [--zoom Z]

Mouse:  drag = pan, wheel = zoom, click = road or house-number info
Keys:   + / -  zoom      arrows  pan        Home  fit all
        l  labels        a  all classes     e  element view (lines / arcs)
        h  house numbers p  place names     g  tile grid       r  region boxes
        o  open file     i  file info       Ctrl+F  address search     q  quit

Like a microcontroller, the viewer reads only the tiles that are on screen, and for
zoomed-out views only the leading (major) road classes of each tile.
"""
import argparse
import math
import os
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from minimap_common import (  # noqa: E402
    ATTR_NAMES, CLASSES, EARTH_CIRCUMFERENCE_M, FLAG_ONEWAY, NAME_REF_SEP, arc_flatten, lonlat_to_merc,
    merc_to_lonlat, unit_metres,
)
from minimap_read import MiniMap, norm_number  # noqa: E402

BG = "#f2efe9"
# class id -> (fill, casing, base width px)
STYLE = {
    0: ("#e892a2", "#c24e6b", 10), 1: ("#f9b29c", "#c84e2f", 9), 2: ("#fcd6a4", "#a06b00", 8),
    3: ("#f7fabf", "#707d05", 8), 4: ("#ffffff", "#8f8f8f", 7),
    5: ("#e892a2", "#c24e6b", 5), 6: ("#f9b29c", "#c84e2f", 5), 7: ("#fcd6a4", "#a06b00", 5),
    8: ("#f7fabf", "#707d05", 5), 9: ("#ffffff", "#8f8f8f", 5),
    10: ("#ffffff", "#b5b5b5", 6), 11: ("#ffffff", "#b5b5b5", 6), 12: ("#ededed", "#c4c4c4", 5),
    13: ("#ffffff", "#c4c4c4", 3.5), 14: ("#dddddd", "#aaaaaa", 5),
}
ELEMENT_COLORS = {0: "#2b6cb0", 1: "#d53f8c", 2: "#2f855a"}
ELEMENT_NAMES = {0: "line", 1: "free arc", 2: "tangent arc"}
REGION_COLORS = ["#2b6cb0", "#c05621", "#2f855a", "#805ad5", "#b83280", "#2c7a7b"]
MAX_TILES = 1500            # above this many visible tiles only region boxes are drawn


def classes_for(mpp):
    """highest class id to draw at a given metres-per-pixel"""
    if mpp > 60:
        return 2
    if mpp > 25:
        return 4
    if mpp > 10:
        return 10
    if mpp > 4:
        return 12
    return 14


class Layer:
    """one opened .mmap file plus its decoded-tile caches"""

    def __init__(self, path, color):
        self.mm = MiniMap(path, verify_crc=True)
        self.path = path
        self.color = color
        self.scale = 1.0 / (1 << self.mm.bits)          # file units -> world [0,1)
        self.shift = self.mm.tile_shift
        lon0, lat0, lon1, lat1 = self.mm.bbox_lonlat
        self.lat_c = (lat0 + lat1) / 2
        self.tiles = {}          # (tx, ty) -> (max_class decoded, pieces)
        self.polys = {}          # (tx, ty, lod, max_class) -> [(piece, flat world coords)]
        self.addr = {}           # (tx, ty) -> house numbers of that tile
        self.plc = {}            # (tx, ty) -> places of that tile

    def places(self, tx, ty):
        p = self.plc.get((tx, ty))
        if p is None:
            p = self.plc[(tx, ty)] = self.mm.places_in_tile(tx, ty)
        return p

    def addresses(self, tx, ty):
        a = self.addr.get((tx, ty))
        if a is None:
            a = self.mm.addresses_in_tile(tx, ty) if self.mm.has_address_tile(tx, ty) else []
            if len(self.addr) > 400:
                self.addr.clear()
            self.addr[(tx, ty)] = a
        return a

    def pieces(self, tx, ty, max_class):
        c = self.tiles.get((tx, ty))
        if c is None or c[0] < max_class:
            c = (max_class, self.mm.read_tile(tx, ty, max_class))
            self.tiles[(tx, ty)] = c
        return [p for p in c[1] if p.cls <= max_class]

    def polylines(self, tx, ty, lod, max_class):
        key = (tx, ty, lod, max_class)
        r = self.polys.get(key)
        if r is None:
            err_m = max(0.2, 0.35 * 2.0 ** lod)
            err = err_m / unit_metres(self.lat_c, self.mm.bits)
            k = self.scale
            r = []
            for p in self.pieces(tx, ty, max_class):
                pts = p.points(err)
                flat = []
                for x, y in pts:
                    flat.append(x * k)
                    flat.append(y * k)
                r.append((p, flat))
            if len(self.polys) > 4000:
                self.polys.clear()
            self.polys[key] = r
        return r


class Viewer:
    def __init__(self, root, files, center=None, zoom=None):
        self.root = root
        self.layers = []
        self.labels_on = True
        self.all_classes = False
        self.elements_on = False
        self.grid_on = False
        self.regions_on = False
        self.numbers_on = True
        self.places_on = True
        self.marker = None              # (world x, world y, text) of a search result
        self.drawn_numbers = []         # (screen x, y, layer, address tuple)
        self.cx, self.cy, self.z = 0.5, 0.5, 2.0
        self.drawn = []
        self.highlight = None
        self._redraw_job = None
        self._drag = None

        root.title("minimap viewer")
        root.geometry("1200x800")
        self._build_menu()
        self._build_search()
        body = tk.Frame(root)
        body.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(body, background=BG, highlightthickness=0, cursor="fleur")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.panel = tk.Frame(body, width=300)
        self.panel_title = tk.StringVar()
        tk.Label(self.panel, textvariable=self.panel_title, anchor="w").pack(fill="x")
        lf = tk.Frame(self.panel)
        lf.pack(fill="both", expand=True)
        self.results = tk.Listbox(lf, width=42, activestyle="none")
        sb = tk.Scrollbar(lf, command=self.results.yview)
        self.results.config(yscrollcommand=sb.set)
        self.results.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.results.bind("<<ListboxSelect>>", self._result_selected)
        self.results.bind("<Double-Button-1>", self._result_selected)
        self._result_items = []
        self._result_mode = None
        self.status = tk.StringVar()
        self.info = tk.StringVar(value="click a road for details")
        bar = tk.Frame(root, relief="sunken", bd=1)
        bar.pack(fill="x", side="bottom")
        tk.Label(bar, textvariable=self.info, anchor="w").pack(fill="x", side="top")
        tk.Label(bar, textvariable=self.status, anchor="w", fg="#555").pack(fill="x", side="top")

        c = self.canvas
        c.bind("<ButtonPress-1>", self._press)
        c.bind("<B1-Motion>", self._motion_drag)
        c.bind("<ButtonRelease-1>", self._release)
        c.bind("<Motion>", self._hover)
        c.bind("<MouseWheel>", self._wheel)
        c.bind("<Button-4>", lambda e: self._zoom_at(e.x, e.y, 1.25))
        c.bind("<Button-5>", lambda e: self._zoom_at(e.x, e.y, 0.8))
        c.bind("<Configure>", lambda e: self.schedule_redraw(10))
        for keys, fn in (
            (("plus", "equal", "KP_Add"), lambda e: self._zoom_at(None, None, 1.5)),
            (("minus", "KP_Subtract"), lambda e: self._zoom_at(None, None, 1 / 1.5)),
            (("Left",), lambda e: self._pan_px(-150, 0)), (("Right",), lambda e: self._pan_px(150, 0)),
            (("Up",), lambda e: self._pan_px(0, -150)), (("Down",), lambda e: self._pan_px(0, 150)),
            (("Home",), lambda e: self.fit()),
            (("l",), lambda e: self._toggle("labels_on")), (("a",), lambda e: self._toggle("all_classes")),
            (("e",), lambda e: self._toggle("elements_on")), (("g",), lambda e: self._toggle("grid_on")),
            (("r",), lambda e: self._toggle("regions_on")),
            (("o",), lambda e: self.open_dialog()), (("i",), lambda e: self.show_info()),
            (("q",), lambda e: root.destroy()),
        ):
            for k in keys:
                root.bind("<%s>" % k, self._guard(fn))
        root.bind("<h>", self._guard(lambda e: self._toggle("numbers_on")))
        root.bind("<p>", self._guard(lambda e: self._toggle("places_on")))
        root.bind("<Control-f>", lambda e: (self.e_street.focus_set(), "break"))
        root.bind("<Escape>", lambda e: self.canvas.focus_set())

        for f in files:
            self.add_file(f, refit=False)
        if center:
            self.set_view(center[0], center[1], zoom if zoom is not None else 14)
        else:
            self.fit()

    # ------------------------------------------------------------ files
    def _build_menu(self):
        m = tk.Menu(self.root)
        fm = tk.Menu(m, tearoff=0)
        fm.add_command(label="Open .mmap…   (o)", command=self.open_dialog)
        fm.add_command(label="Close all", command=self.close_all)
        fm.add_command(label="File info   (i)", command=self.show_info)
        fm.add_separator()
        fm.add_command(label="Quit   (q)", command=self.root.destroy)
        m.add_cascade(label="File", menu=fm)
        vm = tk.Menu(m, tearoff=0)
        self.menu_vars = {}
        for attr, label in (("labels_on", "Street names   (l)"), ("numbers_on", "House numbers   (h)"),
                            ("places_on", "Place names   (p)"),
                            ("all_classes", "All road classes at every zoom   (a)"),
                            ("elements_on", "Show lines / arcs   (e)"), ("grid_on", "Tile grid   (g)"),
                            ("regions_on", "Region boxes   (r)")):
            v = tk.BooleanVar(value=getattr(self, attr))
            self.menu_vars[attr] = v
            vm.add_checkbutton(label=label, variable=v, command=lambda a=attr: self._toggle(a, from_menu=True))
        vm.add_separator()
        vm.add_command(label="Fit all   (Home)", command=self.fit)
        m.add_cascade(label="View", menu=vm)
        self.root.config(menu=m)

    def add_file(self, path, refit=True):
        try:
            layer = Layer(path, REGION_COLORS[len(self.layers) % len(REGION_COLORS)])
        except Exception as ex:                       # noqa: BLE001
            messagebox.showerror("minimap", "%s:\n%s" % (path, ex))
            return
        self.layers.append(layer)
        self.root.title("minimap viewer — " + ", ".join(l.mm.region_id for l in self.layers))
        if refit:
            self.fit()

    def open_dialog(self):
        paths = filedialog.askopenfilenames(title="Open minimap files",
                                            filetypes=[("minimap", "*.mmap"), ("all files", "*")])
        for p in paths:
            self.add_file(p, refit=False)
        if paths:
            self.fit()

    def close_all(self):
        for l in self.layers:
            l.mm.close()
        self.layers = []
        self.highlight = None
        self.info.set("click a road for details")
        self.root.title("minimap viewer")
        self.schedule_redraw(1)

    def show_info(self):
        if not self.layers:
            messagebox.showinfo("minimap", "No files open.")
            return
        lines = []
        for l in self.layers:
            h = l.mm.h
            grid = unit_metres(l.lat_c, l.mm.bits)
            ts = time.strftime("%Y-%m-%d %H:%M UTC", time.gmtime(h["data_timestamp"])) if h["data_timestamp"] else "?"
            lines.append(
                f"{os.path.basename(l.path)} — region '{l.mm.region_id}'\n"
                f"  {h['file_size'] / 1024:.1f} KiB, CRC ok, OSM data {ts}\n"
                f"  grid {grid:.2f} m, tile level {l.mm.tile_level} ({grid * (1 << l.shift) / 1000:.2f} km), "
                f"{l.mm.n_tiles} tiles\n"
                f"  {h['n_pieces']} road pieces, {h['n_names']} names, one-way bits: "
                f"{'yes' if h['flags'] & FLAG_ONEWAY else 'no'}")
        messagebox.showinfo("minimap — files", "\n\n".join(lines))

    # ------------------------------------------------------------ view maths
    @property
    def size(self):
        return max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())

    @property
    def px_per_world(self):
        return 256.0 * 2.0 ** self.z

    def mpp(self):
        lat = merc_to_lonlat(self.cx, self.cy, 0)[1]
        return EARTH_CIRCUMFERENCE_M * math.cos(math.radians(lat)) / self.px_per_world

    def world_to_screen(self, wx, wy):
        w, h = self.size
        s = self.px_per_world
        return (wx - self.cx) * s + w / 2, (wy - self.cy) * s + h / 2

    def screen_to_world(self, sx, sy):
        w, h = self.size
        s = self.px_per_world
        return self.cx + (sx - w / 2) / s, self.cy + (sy - h / 2) / s

    def set_view(self, lon, lat, z):
        self.cx, self.cy = lonlat_to_merc(lon, lat, 0)
        self.z = z
        self.schedule_redraw(1)

    def fit(self):
        if not self.layers:
            self.schedule_redraw(1)
            return
        # fit the bulk of the data: tile centres weighted by tile size, 1st-99th
        # percentile (a far-away island or exclave does not shrink the whole map)
        pts = []
        for l in self.layers:
            sz = (1 << l.shift) * l.scale
            for tx, ty in l.mm.tiles():
                pts.append(((tx + 0.5) * sz, (ty + 0.5) * sz, l.mm.tile_location(tx, ty)[1], sz))
        tot = sum(p[2] for p in pts)

        def q(idx, frac):
            acc = 0
            for p in sorted(pts, key=lambda p: p[idx]):
                acc += p[2]
                if acc >= frac * tot:
                    return p[idx]
            return pts[-1][idx]
        half = max(p[3] for p in pts) / 2
        xs = [q(0, 0.01) - half, q(0, 0.99) + half]
        ys = [q(1, 0.01) - half, q(1, 0.99) + half]
        self.cx, self.cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        self.root.update_idletasks()
        w, h = self.size
        if w < 50:
            w, h = 1200, 760
        span = max((max(xs) - min(xs)) / w, (max(ys) - min(ys)) / h, 1e-9)
        self.z = math.log2(1.0 / (span * 256.0 * 1.05))
        self.schedule_redraw(1)

    # ------------------------------------------------------------ interaction
    def _toggle(self, attr, from_menu=False):
        if from_menu:
            setattr(self, attr, self.menu_vars[attr].get())
        else:
            setattr(self, attr, not getattr(self, attr))
            self.menu_vars[attr].set(getattr(self, attr))
        self.schedule_redraw(1)

    def _press(self, e):
        self._drag = (e.x, e.y, e.x, e.y)

    def _motion_drag(self, e):
        if not self._drag:
            return
        x0, y0, lx, ly = self._drag
        self.canvas.move("all", e.x - lx, e.y - ly)
        s = self.px_per_world
        self.cx -= (e.x - lx) / s
        self.cy -= (e.y - ly) / s
        self._drag = (x0, y0, e.x, e.y)

    def _release(self, e):
        if not self._drag:
            return
        x0, y0, _, _ = self._drag
        self._drag = None
        if abs(e.x - x0) + abs(e.y - y0) <= 3:
            self.pick(e.x, e.y)
        else:
            self.schedule_redraw(1)

    def _pan_px(self, dx, dy):
        s = self.px_per_world
        self.cx += dx / s
        self.cy += dy / s
        self.schedule_redraw(1)

    def _wheel(self, e):
        steps = e.delta / 120.0 if abs(e.delta) >= 120 else (1 if e.delta > 0 else -1)
        self._zoom_at(e.x, e.y, 1.25 ** steps)

    def _zoom_at(self, sx, sy, f):
        w, h = self.size
        if sx is None:
            sx, sy = w / 2, h / 2
        newz = min(22.0, max(1.0, self.z + math.log2(f)))
        f = 2.0 ** (newz - self.z)
        wx, wy = self.screen_to_world(sx, sy)
        self.z = newz
        s = self.px_per_world
        self.cx = wx - (sx - w / 2) / s
        self.cy = wy - (sy - h / 2) / s
        self.canvas.scale("all", sx, sy, f, f)        # instant preview, exact redraw follows
        self.schedule_redraw(180)

    def _hover(self, e):
        wx, wy = self.screen_to_world(e.x, e.y)
        lon, lat = merc_to_lonlat(wx, wy, 0)
        here = []
        for l in self.layers:
            X, Y = wx / l.scale, wy / l.scale
            if l.mm.tile_location(int(X) >> l.shift, int(Y) >> l.shift):
                here.append(l.mm.region_id)
        self.status.set(f"{lat:.5f}° N  {lon:.5f}° E    {self.mpp():.2f} m/px    "
                        f"region: {', '.join(here) or '—'}    {self._stats}")

    _stats = ""

    def pick(self, sx, sy):
        near = [(math.hypot(x - sx, y - sy), layer, a) for x, y, layer, a in self.drawn_numbers]
        near = [n for n in near if n[0] <= 7]
        if near:
            _, layer, a = min(near, key=lambda n: n[0])
            x, y, text, name, pc, side = a[:6]
            street = layer.mm.name_and_ref(name)[0] if name is not None else "(no street)"
            how = "interpolated from a range" if side is not None else "individual point (own position)"
            lon, lat = merc_to_lonlat(x * layer.scale, y * layer.scale, 0)
            self.info.set(f"{street} {text}, {pc or 'no postcode'}   —   {how}   —   region {layer.mm.region_id}"
                          f"   —   {lat:.6f} N {lon:.6f} E")
            return
        best = None
        for layer, piece, pts in self.drawn:
            for i in range(0, len(pts) - 2, 2):
                ax, ay, bx, by = pts[i], pts[i + 1], pts[i + 2], pts[i + 3]
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy
                t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((sx - ax) * dx + (sy - ay) * dy) / L2))
                d = math.hypot(ax + t * dx - sx, ay + t * dy - sy)
                if d <= 8 and (best is None or d < best[0]):
                    best = (d, layer, piece)
        self.canvas.delete("hl")
        if best is None:
            self.highlight = None
            self.info.set("no road here")
            return
        _, layer, p = best
        self.highlight = (layer, p)
        self._draw_highlight()
        name, ref = layer.mm.name_and_ref(p.name_index)
        unit = unit_metres(layer.lat_c, layer.mm.bits)
        length = 0.0
        pts = p.points(0.5)
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            length += math.hypot(x1 - x0, y1 - y0)
        kinds = {}
        for typ, *_ in p.elements:
            kinds[ELEMENT_NAMES[typ]] = kinds.get(ELEMENT_NAMES[typ], 0) + 1
        tx, ty = p.start[0] >> layer.shift, p.start[1] >> layer.shift
        ow = ""
        if layer.mm.h["flags"] & FLAG_ONEWAY:
            ow = "   one-way" if p.oneway else "   two-way"
        ow += "".join("   " + n for b, n in ATTR_NAMES if p.attr & b)
        self.info.set(
            f"{name or '(no name)'}{'   [' + ref + ']' if ref else ''}   —   {p.class_name}{ow}   —   "
            f"{length * unit:.0f} m, {len(p.elements)} elements "
            f"({', '.join(f'{v} {k}' for k, v in kinds.items())})   —   region {layer.mm.region_id}, "
            f"tile {tx}/{ty}")

    def _draw_highlight(self):
        layer, p = self.highlight
        flat = []
        for x, y in p.points(0.3):
            flat.extend(self.world_to_screen(x * layer.scale, y * layer.scale))
        if len(flat) >= 4:
            self.canvas.create_line(flat, fill="#ffcc00", width=7, capstyle="round", tags="hl")
            self.canvas.create_line(flat, fill="#d69e2e", width=2, capstyle="round", tags="hl")

    # ------------------------------------------------------------ drawing
    def schedule_redraw(self, delay):
        if self._redraw_job:
            self.root.after_cancel(self._redraw_job)
        self._redraw_job = self.root.after(delay, self.redraw)

    def redraw(self):
        self._redraw_job = None
        t0 = time.perf_counter()
        c = self.canvas
        c.delete("all")
        self.drawn = []
        w, h = self.size
        if not self.layers:
            c.create_text(w / 2, h / 2, text="File → Open .mmap…  (or press o)", fill="#777",
                          font=("Helvetica", 14))
            return
        mpp = self.mpp()
        max_class = 14 if self.all_classes else classes_for(mpp)
        lod = max(-2, min(14, int(math.floor(math.log2(max(mpp, 1e-3))))))
        wx0, wy0 = self.screen_to_world(0, 0)
        wx1, wy1 = self.screen_to_world(w, h)
        s = self.px_per_world
        hw, hh = w / 2, h / 2
        cx, cy = self.cx, self.cy

        # collect visible tiles of all layers
        jobs = []
        for layer in self.layers:
            inv = 1.0 / layer.scale
            ov = layer.mm.h["max_overhang"]
            tx0 = (int(wx0 * inv) >> layer.shift) - ov
            tx1 = (int(wx1 * inv) >> layer.shift) + ov
            ty0 = (int(wy0 * inv) >> layer.shift) - ov
            ty1 = (int(wy1 * inv) >> layer.shift) + ov
            bx0, by0, bx1, by1 = layer.mm.tile_bounds
            tx0, ty0, tx1, ty1 = max(tx0, bx0), max(ty0, by0), min(tx1, bx1), min(ty1, by1)
            for ty in range(ty0, ty1 + 1):
                for tx in range(tx0, tx1 + 1):
                    if layer.mm.tile_location(tx, ty) is not None:
                        jobs.append((layer, tx, ty))
        too_many = len(jobs) > MAX_TILES

        by_class = {}
        n_pieces = 0
        if not too_many:
            for layer, tx, ty in jobs:
                for p, flat in layer.polylines(tx, ty, lod, max_class):
                    # screen transform + drop points closer than 1 px
                    sc = []
                    lx = ly = None
                    last = len(flat) - 2
                    for i in range(0, len(flat), 2):
                        x = (flat[i] - cx) * s + hw
                        y = (flat[i + 1] - cy) * s + hh
                        if lx is None or i == last or abs(x - lx) + abs(y - ly) >= 1.0:
                            sc.append(x)
                            sc.append(y)
                            lx, ly = x, y
                    if len(sc) < 4:
                        continue
                    if max(sc[0::2]) < -20 or min(sc[0::2]) > w + 20 or max(sc[1::2]) < -20 or min(sc[1::2]) > h + 20:
                        continue
                    by_class.setdefault(p.cls, []).append((layer, p, sc))
                    n_pieces += 1

        f = max(0.18, min(1.4, 1.6 / max(mpp, 0.01) ** 0.6))
        order = sorted(by_class, reverse=True)          # minor roads first, motorways on top
        if self.elements_on and mpp < 8:
            self._draw_elements(by_class)
        else:
            for cls in order:
                fill, casing, base = STYLE.get(cls, ("#cccccc", "#999999", 4))
                wd = max(1.0, base * f)
                if wd >= 2.5:
                    for _, _, sc in by_class[cls]:
                        c.create_line(sc, fill=casing, width=wd + 2, capstyle="round", joinstyle="round")
            for cls in order:
                fill, casing, base = STYLE.get(cls, ("#cccccc", "#999999", 4))
                wd = max(1.0, base * f)
                col = fill if wd >= 2.5 else casing
                for _, _, sc in by_class[cls]:
                    c.create_line(sc, fill=col, width=wd, capstyle="round", joinstyle="round")
        for cls in order:
            self.drawn.extend(by_class[cls])

        if self.grid_on or too_many:
            self._draw_grid(jobs, too_many)
        if self.regions_on or too_many:
            self._draw_regions()
        if self.labels_on and mpp < 4 and not too_many:
            self._draw_labels(by_class, mpp)
        if self.places_on:
            self._draw_places(wx0, wy0, wx1, wy1, w, h, mpp)
        self.drawn_numbers = []
        if self.numbers_on and mpp < 1.3 and not too_many:
            self._draw_numbers(wx0, wy0, wx1, wy1, w, h)
        if self.highlight:
            self._draw_highlight()
        if self.marker:
            mx, my = self.world_to_screen(self.marker[0], self.marker[1])
            c.create_oval(mx - 7, my - 7, mx + 7, my + 7, outline="#c53030", width=3)
            c.create_oval(mx - 2, my - 2, mx + 2, my + 2, fill="#c53030", outline="")
            c.create_text(mx + 11, my - 11, text=self.marker[2], anchor="sw", fill="#c53030",
                          font=("Helvetica", 11, "bold"))
        self._draw_scale(mpp, w, h)
        if too_many:
            c.create_text(w / 2, 20, text="zoom in to load roads (%d tiles in view)" % len(jobs),
                          fill="#c53030", font=("Helvetica", 12, "bold"))
        dt = (time.perf_counter() - t0) * 1000
        self._stats = f"{len(jobs)} tiles, {n_pieces} pieces, classes ≤ {CLASSES[max_class]}, {dt:.0f} ms"
        self.status.set(f"{self.mpp():.2f} m/px    {self._stats}")

    PLACE_STYLE = {"city": (400, ("Helvetica", 15, "bold"), "#222222"),
                   "town": (150, ("Helvetica", 12, "bold"), "#333333"),
                   "village": (40, ("Helvetica", 10), "#444444")}

    def _draw_places(self, wx0, wy0, wx1, wy1, w, h, mpp):
        c = self.canvas
        boxes = []
        items = []
        for layer in self.layers:
            if not layer.mm.has_places:
                continue
            inv = 1.0 / layer.scale
            s = layer.shift
            for ty in range((int(wy0 * inv) >> s), (int(wy1 * inv) >> s) + 1):
                for tx in range((int(wx0 * inv) >> s), (int(wx1 * inv) >> s) + 1):
                    for x, y, t, name in layer.places(tx, ty):
                        items.append((list(self.PLACE_STYLE).index(t) if t in self.PLACE_STYLE else 9,
                                      x * layer.scale, y * layer.scale, t, name))
        for rank, x, y, t, name in sorted(items):
            if t not in self.PLACE_STYLE or mpp > self.PLACE_STYLE[t][0]:
                continue
            _, font, col = self.PLACE_STYLE[t]
            sx, sy = self.world_to_screen(x, y)
            tw = len(name) * font[1] * 0.62
            box = (sx - tw / 2, sy - font[1], sx + tw / 2, sy + font[1])
            if any(not (box[2] < b[0] or box[0] > b[2] or box[3] < b[1] or box[1] > b[3]) for b in boxes):
                continue
            boxes.append(box)
            for ox, oy in ((-1, -1), (1, -1), (-1, 1), (1, 1), (0, 2), (0, -2), (2, 0), (-2, 0)):
                c.create_text(sx + ox, sy + oy, text=name, font=font, fill="#ffffff")
            c.create_text(sx, sy, text=name, font=font, fill=col)

    def _draw_numbers(self, wx0, wy0, wx1, wy1, w, h):
        c = self.canvas
        font = ("Helvetica", 8)
        occupied = set()                 # 16 px grid cells already holding a number
        for layer in self.layers:
            if not layer.mm.has_addresses:
                continue
            inv = 1.0 / layer.scale
            ov = layer.mm.h["max_overhang"]
            tx0 = (int(wx0 * inv) >> layer.shift) - ov
            tx1 = (int(wx1 * inv) >> layer.shift) + ov
            ty0 = (int(wy0 * inv) >> layer.shift) - ov
            ty1 = (int(wy1 * inv) >> layer.shift) + ov
            for ty in range(ty0, ty1 + 1):
                for tx in range(tx0, tx1 + 1):
                    for a in layer.addresses(tx, ty):
                        x, y, text, name, pc, side, dx, dy = a
                        sx, sy = self.world_to_screen(x * layer.scale, y * layer.scale)
                        if side is not None:          # offset to its side of the road
                            sgn = 1 if side else -1
                            sx += -dy * 10 * sgn
                            sy += dx * 10 * sgn
                        if not (0 <= sx <= w and 0 <= sy <= h):
                            continue
                        tw = 5.5 * len(text) + 2
                        cells = {(int((sx + ox) // 16), int((sy + oy) // 12))
                                 for ox in (-tw / 2, 0, tw / 2) for oy in (-4, 4)}
                        if cells & occupied:
                            continue
                        occupied |= cells
                        col = "#7a6a58" if side is not None else "#a0522d"
                        if side is None:
                            c.create_oval(sx - 1.5, sy - 1.5, sx + 1.5, sy + 1.5, fill=col, outline="")
                            sy -= 7
                        c.create_text(sx, sy, text=text, fill=col, font=font)
                        self.drawn_numbers.append((sx, sy, layer, a))

    # ------------------------------------------------------------ address search
    def _build_search(self):
        bar = tk.Frame(self.root, bd=1, relief="raised")
        bar.pack(fill="x", side="top")
        tk.Label(bar, text="Street").pack(side="left", padx=(6, 2))
        self.e_street = tk.Entry(bar, width=28)
        self.e_street.pack(side="left")
        tk.Label(bar, text="No.").pack(side="left", padx=(8, 2))
        self.e_number = tk.Entry(bar, width=6)
        self.e_number.pack(side="left")
        tk.Label(bar, text="Postcode").pack(side="left", padx=(8, 2))
        self.e_postcode = tk.Entry(bar, width=7)
        self.e_postcode.pack(side="left")
        tk.Button(bar, text="Search", command=self.do_search).pack(side="left", padx=6)
        tk.Button(bar, text="Clear", command=self.clear_search).pack(side="left")
        for e in (self.e_street, self.e_number, self.e_postcode):
            e.bind("<Return>", lambda ev: self.do_search())
        self.e_street.bind("<KeyRelease>", self._street_typed)
        self.e_street.bind("<Down>", lambda ev: (self.results.focus_set(), self.results.selection_set(0)))
        self._suggest_job = None

    def _street_typed(self, e):
        if e.keysym in ("Return", "Down", "Up", "Escape", "Tab"):
            return
        if self._suggest_job:
            self.root.after_cancel(self._suggest_job)
        self._suggest_job = self.root.after(250, self._suggest)

    def _suggest(self):
        self._suggest_job = None
        txt = self.e_street.get().strip()
        if len(txt) < 3 or not self.layers:
            return
        names = set()
        for l in self.layers:
            names.update(l.mm.street_names(txt, 40))
        self._show_results("Streets starting with '%s'" % txt, sorted(names)[:40],
                           [("street", n) for n in sorted(names)[:40]])

    def _show_results(self, title, lines, items):
        self.panel_title.set(title)
        self.results.delete(0, "end")
        for l in lines:
            self.results.insert("end", l)
        self._result_items = items
        if not self.panel.winfo_ismapped():
            self.panel.pack(side="right", fill="y", before=self.canvas)

    def do_search(self):
        street = self.e_street.get().strip()
        if not street or not self.layers:
            return
        number = self.e_number.get().strip() or None
        pc = self.e_postcode.get().strip() or None
        t0 = time.perf_counter()
        hits = []
        places = []
        if not number:
            for l in self.layers:
                for lon, lat, t, name in l.mm.find_places(street):
                    places.append((name, t, lon, lat, l))
        for l in self.layers:
            for lon, lat, st, num, code in l.mm.search(street, number, pc):
                hits.append((st, num, code, lon, lat, l))
        dt = (time.perf_counter() - t0) * 1000

        def nat(hh):
            d = "".join(ch for ch in hh[1] if ch.isdigit())
            return (hh[0], int(d) if d else 0, hh[1], hh[2] == "", hh[2])   # with postcode first
        hits.sort(key=nat)
        if places and not hits:
            lines = [f"{n} ({t})   ({l.mm.region_id})" for n, t, lon, lat, l in places]
            self._show_results(f"{len(places)} place(s)", lines, [("place", p) for p in places])
            self._goto_place(places[0])
            return
        if not hits:
            names = set()
            for l in self.layers:
                names.update(l.mm.street_names(street, 40))
            self._show_results(f"No match ({dt:.0f} ms). Streets starting with '{street}':",
                               sorted(names), [("street", n) for n in sorted(names)])
            return
        lines = [f"{n} ({t})   ({l.mm.region_id})" for n, t, lon, lat, l in places]
        lines += [f"{st} {num}, {code or '–'}   ({l.mm.region_id})" for st, num, code, lon, lat, l in hits]
        self._show_results(f"{len(places) + len(hits)} result(s) in {dt:.0f} ms", lines,
                           [("place", p) for p in places] + [("hit", h) for h in hits])
        if len(hits) == 1 or number:
            self._goto(hits[0])

    def _result_selected(self, e):
        sel = self.results.curselection()
        if not sel or sel[0] >= len(self._result_items):
            return
        kind, item = self._result_items[sel[0]]
        if kind == "street":                 # pick a suggested street -> list its numbers
            self.e_street.delete(0, "end")
            self.e_street.insert(0, item)
            self.do_search()
        elif kind == "place":
            self._goto_place(item)
        else:
            self._goto(item)

    def _goto(self, hit):
        st, num, code, lon, lat, l = hit
        self.marker = (*lonlat_to_merc(lon, lat, 0), f"{st} {num}")
        self.cx, self.cy = self.marker[0], self.marker[1]
        self.z = max(self.z, 17.5)
        self.info.set(f"{st} {num}, {code or 'no postcode'}   —   region {l.mm.region_id}   —   "
                      f"{lat:.6f} N {lon:.6f} E")
        self.schedule_redraw(1)

    def _goto_place(self, p):
        name, t, lon, lat, l = p
        self.marker = (*lonlat_to_merc(lon, lat, 0), name)
        self.cx, self.cy = self.marker[0], self.marker[1]
        self.z = {"city": 12.0, "town": 13.5}.get(t, 14.5)
        self.info.set(f"{name} — {t} — region {l.mm.region_id} — {lat:.5f} N {lon:.5f} E")
        self.schedule_redraw(1)

    def clear_search(self):
        self.marker = None
        self.results.delete(0, "end")
        self.panel.pack_forget()
        self.schedule_redraw(1)

    def _guard(self, fn):
        """keyboard shortcuts must not fire while typing in a search field"""
        def wrapped(e):
            if isinstance(self.root.focus_get(), tk.Entry):
                return None
            return fn(e)
        return wrapped

    def _draw_elements(self, by_class):
        c = self.canvas
        dots = []
        for cls in sorted(by_class, reverse=True):
            for layer, p, _ in by_class[cls]:
                k = layer.scale
                err = 0.3 * self.mpp() / unit_metres(layer.lat_c, layer.mm.bits)
                P = p.start
                x, y = self.world_to_screen(P[0] * k, P[1] * k)
                dots.append((x, y))
                for typ, ex, ey, sg in p.elements:
                    pts = [P] + (arc_flatten(P, (ex, ey), sg, err) if sg else [(ex, ey)])
                    flat = []
                    for px, py in pts:
                        flat.extend(self.world_to_screen(px * k, py * k))
                    c.create_line(flat, fill=ELEMENT_COLORS[typ], width=2.2, capstyle="round")
                    dots.append((flat[-2], flat[-1]))
                    P = (ex, ey)
        for x, y in dots:
            c.create_oval(x - 2, y - 2, x + 2, y + 2, fill="#111", outline="")
        y = 14
        for typ in (0, 1, 2):
            c.create_line(12, y, 40, y, fill=ELEMENT_COLORS[typ], width=3)
            c.create_text(46, y, text=ELEMENT_NAMES[typ], anchor="w", font=("Helvetica", 10))
            y += 18

    def _draw_grid(self, jobs, compact):
        c = self.canvas
        for layer, tx, ty in jobs:
            k = layer.scale
            sz = 1 << layer.shift
            x0, y0 = self.world_to_screen(tx * sz * k, ty * sz * k)
            x1, y1 = self.world_to_screen((tx + 1) * sz * k, (ty + 1) * sz * k)
            c.create_rectangle(x0, y0, x1, y1, outline=layer.color, dash=(3, 3))
            if not compact and x1 - x0 > 90:
                loc = layer.mm.tile_location(tx, ty)
                dy = 4 + 12 * self.layers.index(layer)
                c.create_text(x0 + 4, y0 + dy, anchor="nw", fill=layer.color, font=("Helvetica", 8),
                              text=f"{tx}/{ty}  {loc[1] / 1024:.1f} KiB")

    def _draw_regions(self):
        c = self.canvas
        for layer in self.layers:
            lon0, lat0, lon1, lat1 = layer.mm.bbox_lonlat
            x0, y0 = self.world_to_screen(*lonlat_to_merc(lon0, lat1, 0))
            x1, y1 = self.world_to_screen(*lonlat_to_merc(lon1, lat0, 0))
            c.create_rectangle(x0, y0, x1, y1, outline=layer.color, width=2)
            c.create_text(x0 + 6, y0 + 6, anchor="nw", text=layer.mm.region_id, fill=layer.color,
                          font=("Helvetica", 11, "bold"))

    def _draw_labels(self, by_class, mpp):
        c = self.canvas
        placed = []            # screen boxes
        seen = {}              # label -> list of positions already labelled
        font = ("Helvetica", 9)
        cw = 6.2               # approx. character width at this font size
        cands = []
        for cls in sorted(by_class):
            for layer, p, sc in by_class[cls]:
                if p.name_index is None:
                    continue
                # longest segment of the drawn polyline
                best = None
                for i in range(0, len(sc) - 2, 2):
                    d = math.hypot(sc[i + 2] - sc[i], sc[i + 3] - sc[i + 1])
                    if best is None or d > best[0]:
                        best = (d, i)
                if best and best[0] > 30:
                    cands.append((cls, -best[0], layer, p, sc, best[1]))
        cands.sort(key=lambda t: (t[0], t[1]))
        for cls, negd, layer, p, sc, i in cands:
            name, ref = layer.mm.name_and_ref(p.name_index)
            text = name or ref
            if not text:
                continue
            tw = len(text) * cw + 8
            if -negd < tw:
                continue
            x0, y0, x1, y1 = sc[i], sc[i + 1], sc[i + 2], sc[i + 3]
            mx, my = (x0 + x1) / 2, (y0 + y1) / 2
            if any(math.hypot(mx - a, my - b) < 260 for a, b in seen.get(text, ())):
                continue
            ang = math.degrees(math.atan2(-(y1 - y0), x1 - x0))
            if ang > 90:
                ang -= 180
            elif ang < -90:
                ang += 180
            ca, sa = abs(math.cos(math.radians(ang))), abs(math.sin(math.radians(ang)))
            hw_, hh_ = (tw * ca + 12 * sa) / 2, (tw * sa + 12 * ca) / 2
            box = (mx - hw_, my - hh_, mx + hw_, my + hh_)
            if any(not (box[2] < b[0] or box[0] > b[2] or box[3] < b[1] or box[1] > b[3]) for b in placed):
                continue
            placed.append(box)
            seen.setdefault(text, []).append((mx, my))
            c.create_text(mx, my, text=text, angle=ang, fill="#333333", font=font)

    def _draw_scale(self, mpp, w, h):
        c = self.canvas
        target = 120 * mpp
        mag = 10 ** math.floor(math.log10(target))
        for m in (5, 2, 1):
            if m * mag <= target:
                L = m * mag
                break
        px = L / mpp
        x0, y0 = 16, h - 18
        c.create_rectangle(x0 - 4, y0 - 18, x0 + px + 40, y0 + 6, fill="#ffffff", outline="", stipple="gray50")
        c.create_line(x0, y0, x0 + px, y0, width=3, fill="#333")
        c.create_line(x0, y0 - 5, x0, y0 + 1, width=2, fill="#333")
        c.create_line(x0 + px, y0 - 5, x0 + px, y0 + 1, width=2, fill="#333")
        c.create_text(x0 + px / 2, y0 - 10, text=(f"{L / 1000:g} km" if L >= 1000 else f"{L:g} m"),
                      font=("Helvetica", 9), fill="#333")


def main():
    ap = argparse.ArgumentParser(description="minimap viewer")
    ap.add_argument("files", nargs="*", help=".mmap files (several regions allowed)")
    ap.add_argument("--center", help="LON,LAT to start at")
    ap.add_argument("--zoom", type=float, help="start zoom (web-map zoom level, e.g. 15)")
    a = ap.parse_args()
    root = tk.Tk()
    center = tuple(map(float, a.center.split(","))) if a.center else None
    Viewer(root, a.files, center, a.zoom)
    root.mainloop()


if __name__ == "__main__":
    main()

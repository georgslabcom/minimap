# minimap C driver

Portable C99 driver for `.mmap` maps: roads, street names and rendering.
Two files, `minimap.h` and `minimap.c`, no other dependencies than the C library
(`string.h`, `math.h`). No dynamic memory. Single-precision `float` maths, made for MCUs
with an FPU (ESP32, Cortex-M4F/M7); it also runs on the PC. Without an FPU (ESP32-C3/C6,
Cortex-M0/M3) it works too: the renderer projects and draws straight road segments, about
two thirds of all elements, with integers only; arcs, labels and the route search use `float`.

## Integration in three steps

**1. Storage port** — how the driver reads the file:

```c
static int my_read(void *user, uint32_t offset, void *buf, uint32_t len)
{
    return spi_flash_read(MAP_FLASH_BASE + offset, buf, len);   /* 0 = ok */
}
mm_io io = { my_read, NULL, NULL };            /* or: { NULL, NULL, mapped_pointer } */
static mm_map map;                             /* ~1.8 KiB, provided by you */
int err = mm_open(&map, &io);                  /* optional: mm_check_crc(&map) */
```

With memory-mapped flash (ESP32 `esp_partition_mmap`, STM32 QSPI memory-mapped mode) or a
map compiled into the firmware, pass the pointer instead of a read function.

**2. Display port** — how the driver draws:

```c
static void my_line(void *user, int16_t x0, int16_t y0, int16_t x1, int16_t y1, const mm_style *st)
{
    /* st->cls = road class, st->pass = MM_PASS_CASING / FILL / THIN, st->width = pixels */
    lcd_draw_line(x0, y0, x1, y1, colour_for(st), st->width);
}
static void my_text(void *user, const char *utf8, int16_t x, int16_t y, float angle, const mm_style *st)
{
    lcd_draw_text_rotated(utf8, x, y, angle);     /* centred, angle in degrees CCW */
}
mm_draw draw = { my_line, my_text /* or NULL */, NULL, 1 /* casing */, 6, 10 /* font w,h */ };
```

Lines arrive already projected, clipped to the screen and ordered for drawing (minor roads
first). Arcs arrive as short lines (≤ 0.5 px error).

**3. Render**

```c
mm_map *maps[] = { &map };                     /* several region files: list them all */
mm_view view = { 9.99, 53.55, 16.0f, 320, 480, -1 };  /* lon, lat, zoom, width, height, auto classes */
static mm_render_mem mem;                      /* ~0.8 KiB, for label placement (or NULL) */
mm_render(maps, 1, &view, &draw, &mem, NULL);
```

**Optional: tile cache.** Give the driver a RAM buffer, and each tile is decoded once; the
drawing passes, later frames while panning and your own lookups then work from RAM, and road
pieces outside the view are skipped without arithmetic:

```c
static uint8_t cache_buf[200 * 1024];          /* any size; ~5-25 KiB per tile in a town */
static mm_cache cache;
mm_cache_init(&cache, cache_buf, sizeof cache_buf);
mm_render_cached(maps, 1, &view, &draw, &mem, NULL, &cache);
mm_tile_visit(&map, &cache, tx, ty, MM_ROAD, &area, &callbacks);   /* own lookups */
```

Too small a buffer is still correct, only slower: tiles that do not fit are decoded directly,
and a view with more tiles than the cache holds (zoomed far out) bypasses it.
Call `mm_cache_clear()` after closing or replacing a map.
For drawing the cache is optional; the route search needs it.

**Optional: route search** (`minimap_route.c`; maps encoded with `--routing`). Fastest route
by car, searched at run time; travel times come from a speed per road class. All of its
memory comes from the tile cache, so the cache buffer is the one RAM budget for drawing and
routing: the search borrows its work memory there, and the route it finds stays in the cache
buffer until you release it or search again.

```c
mm_route route;                                 /* its points live in the cache buffer */
int e = mm_route_find(maps, n_maps, lon0, lat0, lon1, lat1, NULL, &cache, &route);
mm_render_cached(maps, n_maps, &view, &draw, &mem, NULL, &cache);
mm_route_draw(&route, &view, &draw);            /* line style cls = MM_ROUTE_CLASS */
...
mm_route_release(&route, &cache);               /* route no longer shown: memory back to the cache */
```

The route takes 12 bytes per point at the top end of the cache buffer, about 2–5 points per
km (a 610 km route across Germany: 1,186 points, 14 KiB); the cache works with the rest.
A cache holds one route. A new search gives up the old route first, also when it then fails.
`route.pt` is valid until the next `mm_route_find()` with that cache, `mm_route_release()`
or `mm_cache_init()`; `mm_cache_clear()` keeps it. If a search ends with `MM_E_LIMIT`, the
cache was too small: `route.missing_bytes` tells how much room the route's points lacked, and
is 0 if the search itself ran out of memory for junctions.

Memory: about 22 bytes per junction the search holds. Points where a road just continues
(tile borders, side roads not allowed at that distance) are followed without being stored,
as long as their tiles are in the cache. It borrows a quarter of the cache first and up to
three quarters if needed. Road hierarchy (`mm_route_opts`): all roads within 1.5 km of start
or goal, up to tertiary within 6 km, up to secondary within 20 km, beyond that motorway, trunk
and primary roads with their links. If the memory still runs out, the major-roads-only area
starts closer (10, 5, 3 km); the all-roads area stays. If the hierarchy finds no route, the
search is repeated with three times the distances. Schleswig-Holstein, 60 routes of
20–200 km, 200 KiB cache: median 885, largest 1,933 junctions (~42 KiB), one attempt each.
`mm_route_opts.work_max` limits what the search may borrow.
`mm_route_opts.weight` (default 1.5, 1 = best route) makes the search narrower: on
60 long routes in Schleswig-Holstein (20–200 km) 40 % fewer junctions and half the tile reads
compared with 1, route time median +0 %, 90 % within +0.85 %, worst +6 %.
Routes across region files work (junctions are matched by coordinates). Without turn
restrictions, speed limits or access rules.

**Place names** (maps encoded with `--places`): `mm_render` draws cities, towns and villages
through the same `text` callback as street names, before them, with `mm_style.cls =
MM_PLACE_CLASS + MM_PLACE_CITY/TOWN/VILLAGE` so the port can pick a font. Cities are shown up
to 600 m/px, towns to 250, villages to 50; only names that fit on the screen completely,
never overlapping. Give `mm_draw.text_width` for exact collision boxes (else they are
estimated from `char_w`), and `mm_draw.no_labels = MM_NO_STREET_LABELS` for places only (small
screens). Labels need `mm_render_mem` (64 slots by default, `MM_MAX_LABELS`).
`mm_find_places(map, "Bad Segeberg", out, max)` finds places by exact name,
`mm_places_in_tile()` lists a tile's places, `mm_name_find()` gives a label's index.

**House numbers and address search** (maps encoded with `--addresses`): `mm_render` writes
house numbers below 1.3 m/px beside their road, on the side of the house, after place and
street names and never overlapping them (`mm_style.cls = MM_NUMBER_CLASS`,
`MM_NO_HOUSE_NUMBERS` switches them off). Search:

```c
mm_address hit[4];
int n = mm_find_address(map, &cache, "Ratzeburger Allee", "88", NULL, hit, 4);   /* or a postcode */
```

The street name must match the map exactly (case-sensitive); numbers compare without spaces
and case ("12 A" = "12a"). `mm_search_address()` calls back for every match (e.g. to pick the
one nearest to a place), `mm_addresses_in_tile()` lists a tile's numbers, `mm_postcode()`
gives the postcode text.

Lower-level access, e.g. for your own renderer or for navigation logic:
`mm_tile_find()`, `mm_tile_decode()` / `mm_tile_visit()` (callbacks per piece and line/arc element),
`mm_tile_graph()` (the road graph of a tile: connection points and lengths, cached compactly),
`mm_tile_extent()`, `mm_name()`, `mm_arc_flatten()`, `mm_element_length()`, `mm_lonlat_to_world()`.

## Resources (measured on the PC, x86-64, -O2)

| Item | Size |
|---|---|
| `mm_map` per open file | 1,792 bytes |
| `mm_render_mem` (labels, house-number grid) | 1,540 bytes |
| Stack, deepest path | about 2 KiB (render → decode → label → name, plus arc recursion) |
| Code | 21 KiB on x86-64 (usually smaller on ARM Thumb-2) |
| `mm_cache` (without its buffer) | about 3.3 KiB (2.9 KiB on 32-bit CPUs); 1 KiB less with `MM_CACHE_TILES` 64 |
| Route search context (static, `mm_route_static_size()`) | 2.9 KiB |
| A stored route (inside the cache buffer) | 12 bytes per point |
| Configuration | `MM_READ_BUF` (read window, 64), `MM_MAX_LABELS` (48), `MM_NAME_MAX` (128), `MM_CACHE_TILES` (96) |

Render time for a 900 × 700 view of central Hamburg on the PC: 11–21 ms including pixel
drawing. Expect it to be roughly 10–30 times slower on an ESP32 (estimate, not measured yet).

Measured on the ESP32-C6 (160 MHz, no FPU), Schleswig-Holstein map, 184 x 74 view, before the
cache: decoding 165,000 elements/s, 92-176 ms per frame.

## Build and test on the PC

```sh
mkdir build && cd build && cmake .. && make
./mm_dump hamburg.mmap > dump.txt          # every tile and name as text
./mm_render_ppm out.ppm labels.txt 9.99 53.55 16 hamburg.mmap
./sdl_demo --at 9.9935,53.5525,16.3 hamburg.mmap     # needs SDL2 + SDL2_ttf
./sdl_demo --route 9.935,53.55,10.03,53.585 hamburg.mmap
echo "9.935 53.55 10.03 53.585" | ./mm_route_test 200 hamburg.mmap   # cache KiB, maps
```

Place names in the emulator use larger, bold fonts with a white halo; key `l` switches
between all labels, places only, streets only and none.

`sdl_demo` is the emulator: it uses the driver exactly like the device (memory-mapped map,
one static 200 KiB cache that also holds the route, a static label buffer) and shows the driver's RAM use and
the timings of render and route search in a bar at the top. Left click = route start,
right click = goal. Route results are also printed to the terminal. Options to emulate
other devices: `--cache-kb n` (tile cache, default 200; it also holds the route),
`--route-kb n` (most work memory the route search may borrow from it, default three
quarters), `--route-levels near,mid,far` (hierarchy in km, default 1.5,6,20),
`--route-weight w` (default 1.5, 1 = best route).
The font is searched in the usual places and with `fc-match`; `--font file.ttf` overrides.

The test `compare_c.py` (Python project) checks `mm_dump` against the Python reader:
on Hamburg every tile, piece, element and name matches, with both storage modes and through
the tile cache (`MM_DUMP_CACHE_KB=n`). `mm_render_ppm` takes `MM_CACHE_KB=n`, `MM_FRAMES=k`
and `MM_NODRAW=1` (time the driver alone).

## Not yet included (next milestones)

GPS snapping, turn-by-turn instructions; see `../OPEN_POINTS.md`;
packaging for Arduino / PlatformIO / ESP-IDF.

# minimap C driver

Portable C99 driver for `.mmap` maps: roads, street names and rendering, with optional
route search and GPS navigation. What is built and what is not: see the end of this file.
Two files, `minimap.h` and `minimap.c`, no other dependencies than the C library
(`string.h`, `math.h`). No dynamic memory. Single-precision `float` maths, made for MCUs
with an FPU (ESP32, Cortex-M4F/M7); it also runs on the PC. Without an FPU (ESP32-C3/C6,
Cortex-M0/M3) it works too: the renderer projects and draws straight road segments, about
two thirds of all elements, with integers only; arcs, labels and the route search use `float`.

Two optional modules come on top, each a source file with its own header. The driver builds
and works without either:

| Module | Files | Needs |
|---|---|---|
| Route search | `minimap_route.c`, `minimap_route.h` | the driver |
| Navigation with GPS fixes | `minimap_nav.c`, `minimap_nav.h` | the driver, and `minimap_route.h` for the type of a route (not `minimap_route.c`) |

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
static mm_render_mem mem;                      /* ~1.5 KiB, for label placement (or NULL) */
mm_render(maps, 1, &view, &draw, &mem, NULL);
```

Every call that can fail returns an `mm_err`: `MM_OK` is 0, errors are negative.
`MM_E_LIMIT` always means "a buffer or a compile-time limit is too small", `MM_E_FORMAT`
"not a map file, damaged, or no such entry". A failed read of the storage port comes back
as `MM_E_IO`, or as `MM_E_FORMAT` if it happened inside a tile's bit stream. `mm_snap` and
the route search then end with the error and never with another road or route. The renderer
returns the error of a tile it cannot read, but it leaves out a street label whose name, and
a neighbouring tile whose extent, it cannot read, and draws the rest.

## Tile cache (optional)

Give the driver a RAM buffer, and each tile is decoded once; the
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
and a frame that reads more than 48 tiles (zoomed far out) is drawn without the cache. Only
tiles that exist and reach the view count for that, however many map files are open. If the
tiles of a frame do not fit the buffer together, the renderer notices at the first tile it
has to decode a second time and draws the rest of the frame without the cache. Such a frame
costs a little more than one without a cache (a few per cent in tile decodes), so the buffer
should hold the tiles of a view: `mm_render_stats.cache` shows `MM_FRAME_CACHE_TOO_SMALL`
when it does not.
`mm_render_stats` tells what a frame did: `cache` says whether it was drawn through the cache
(`MM_FRAME_CACHED`), had too many tiles or found the cache too small, and `decodes` is the
number of tiles decoded from storage for it. Each `mm_map` counts its decodes in
`tile_decodes`, also those of searches.
Call `mm_cache_clear()` after closing or replacing a map.
For drawing the cache is optional; the route search needs it.

## Place names

Maps encoded with `--places`: `mm_render` draws cities, towns and villages
through the same `text` callback as street names, before them, with `mm_style.cls =
MM_PLACE_CLASS + MM_PLACE_CITY/TOWN/VILLAGE` so the port can pick a font. Cities are shown up
to 600 m/px, towns to 250, villages to 50; only names that fit on the screen completely,
never overlapping. Give `mm_draw.text_width` for exact collision boxes (else they are
estimated from `char_w`), and `mm_draw.no_labels = MM_NO_STREET_LABELS` for places only (small
screens). Labels need `mm_render_mem` (64 slots by default, `MM_MAX_LABELS`).
`mm_find_places(map, "Bad Segeberg", out, max)` finds places by exact name,
`mm_places_in_tile()` lists a tile's places, `mm_name_find()` gives a label's index.

## House numbers and address search

Maps encoded with `--addresses`: `mm_render` writes
house numbers below 1.3 m/px beside their road, on the side of the house, after place and
street names and never overlapping them (`mm_style.cls = MM_NUMBER_CLASS`,
`MM_NO_HOUSE_NUMBERS` switches them off). While the numbers of a road piece are placed, 64
of its element ends are held on the stack (`MM_ADDR_POLY`, 16 bytes each). A number further
along a longer piece is placed just as exactly, but its tile is read once more for it; in
Germany 17 pieces are that long. A number text longer than `MM_ADDR_TEXT - 1` bytes (23) is
cut after the last whole UTF-8 character that fits. Search:

```c
mm_address hit[4];
int n = mm_find_address(map, &cache, "Ratzeburger Allee", "88", NULL, hit, 4);   /* or a postcode */
```

The street name must match the map exactly (case-sensitive); numbers compare without spaces
and case ("12 A" = "12a"). `mm_search_address()` calls back for every match (e.g. to pick the
one nearest to a place), `mm_addresses_in_tile()` lists a tile's numbers, `mm_postcode()`
gives the postcode text.

## Nearest road

`mm_snap` finds the point on a road that is nearest to a position, for a GPS
fix or a tap on the map. The route search uses it for start and goal.

```c
uint32_t wx, wy;
mm_lonlat_to_world(lon, lat, &wx, &wy);
int sh = 32 - map.h.coord_bits;                    /* world -> file units */
mm_snap_opts so = { 0, dir_x, dir_y, 0 };          /* all classes; direction of travel or 0, 0 */
mm_road_pt p;
int e = mm_snap(maps, n_maps, (int32_t)(wx >> sh), (int32_t)(wy >> sh), radius, &so, &cache, &p);
```

Position and radius are in file units; one unit is `40075016.686 * cos(lat) / 2^coord_bits`
metres (0.71 m at 53.5° N with 25 bits). The result `mm_road_pt` gives the point, its squared
distance, the road's class, name index and one-way flag, the road's direction at the point,
where the point lies (map, tile, piece, element, fraction) and the connection points before
and after it with the road lengths to them. `MM_E_NOROAD` if nothing lies within the radius.
If a tile in reach cannot be read, the call ends with that error: the nearest road might be
in it.

With a direction of travel (`dir_x` east, `dir_y` south, any length) only roads that run that
way are taken: the angle between road and travel must stay within 45° (`dir_cos` sets another
limit), in either direction on a two-way road, only in its own on a one-way road.
`mm_road_pt.along` then tells whether travel follows the piece's drawing direction (1) or
runs against it (-1). This keeps a fix on the right carriageway and off crossing roads.
`classes` limits the search to some road classes (bit n = class n).

The cache is optional. With it, a tile already drawn is searched from RAM; without it every
tile in reach is decoded from storage on each call. Elements are first rejected with integer
comparisons; `float` is used only for the few elements near the position. On the PC, Hamburg
city centre, 50 m radius: 7 µs per call from the cache, 130 µs without one.

## Route search (optional)

`minimap_route.c` and `minimap_route.h`; maps encoded with `--routing`. Fastest route by car, searched at run time; travel times come from a speed per
road class. All of its memory comes from the tile cache, so the cache buffer is the one RAM
budget for drawing and routing: the search borrows its work memory there, and the route it
finds stays in the cache buffer until you release it or search again.

```c
#include "minimap_route.h"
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
is 0 if the search itself ran out of memory for junctions. `MM_E_NOROAD`: no usable road
within 300 m (`snap_m`) of start or goal. `MM_E_NOROUTE`: start and goal are not connected
by the roads the search may use.

`mm_route_opts.speed_kmh` gives the speed of each road class (15 values, in the order of the
classes; `NULL` = 110 / 80 / 60 / 50 / 50 for motorway to tertiary, 60 / 50 / 40 / 40 / 40
for their links, 40 unclassified, 30 residential, 10 living street, 15 service, 30 road). A
0 takes the class out: no route uses its roads, and start and goal are not put on them.

### A route requested while driving

Such a route must begin where the vehicle is and in the direction it travels. Give the search the position on the road, found with the direction of travel:

```c
mm_nav_pos pos;                                 /* or mm_snap() with a direction of travel */
mm_nav_snap(maps, n_maps, &fix, NULL, &cache, &pos);
mm_route_opts opt = {0};
opt.start = &pos.road;                          /* lon0/lat0 are then not used */
int e = mm_route_find(maps, n_maps, 0, 0, lon1, lat1, &opt, &cache, &route);
if (e == MM_OK && route.uturn) { /* the route begins with a turn-around: tell the driver */ }
```

The route begins exactly at that point. On a two-way road it leaves in the direction of
travel (`start->along`) and does not come straight back over the same stretch of road.
Turning around on the spot stays possible at a cost: `opt.uturn_s` seconds, 60 by default
(`MM_ROUTE_UTURN_S`); it is taken only if every other way is slower by more than that, and
`route.uturn` then says so. A negative `uturn_s` means "only if there is no other way" (a
start that faces a dead end). `route.time_s` is driving time and does not include that cost.
Without `opt.start` nothing changes: start and goal are put on the nearest road and the
route may leave either way, which is right for a parked vehicle.

Measured on simulated drives in Hamburg (349 routes requested in the middle of a drive, 10 m
of position noise): with the goal ahead, 97 % of the routes begin on the road being driven
and in the direction of travel (78 % from the plain lon/lat start). With the goal behind, a
plain start made 71 % of the routes begin against the direction of travel without saying so;
with `opt.start` 54 % find a way in the direction of travel and 39 % are marked as beginning
with a turn-around.

### Memory and road hierarchy

About 22 bytes per junction the search holds. Points where a road just continues
(tile borders, side roads not allowed at that distance) are followed without being stored,
as long as their tiles are in the cache. It borrows a quarter of the cache first and up to
three quarters if needed. Road hierarchy (`mm_route_opts`): all roads within 1.5 km of start
or goal, up to tertiary within 6 km, up to secondary within 20 km, beyond that motorway, trunk
and primary roads with their links. The hierarchy can cut a start or goal off, for example
a village whose only road out is a minor one longer than 1.5 km. So if the search finds no
route, it is repeated with three times the distances: every time while the 20 km are less
than the straight line from start to goal, otherwise once. If the memory runs out although
all of it is borrowed, three times the distances are tried once as well (a goal that is cut
off fills the memory with everything else that can be reached). If that does not help, the
major-roads-only area starts closer (10, 5, 3 km); the all-roads area stays.
`route.widened` and `route.narrowed` tell how often each happened for the route that was
found; a narrowed route can be slower than the best one. Bavaria, 262 routes of 1–40 km
between random points beside roads: 240 found at the distances asked for, 20 after
widening, 2 not at all (200 KiB cache). A goal that cannot be reached at all costs the
extra attempts: up to eight searches that each fill the work memory. Schleswig-Holstein, 60 routes of
20–200 km, 200 KiB cache: median 885, largest 1,933 junctions (~42 KiB), one attempt each.
`mm_route_opts.work_max` limits what the search may borrow.
`mm_route_opts.weight` (default 1.5, 1 = best route) makes the search narrower: on
60 long routes in Schleswig-Holstein (20–200 km) 40 % fewer junctions and half the tile reads
compared with 1, route time median +0 %, 90 % within +0.85 %, worst +6 %.
Routes across region files work (junctions are matched by coordinates). Without turn
restrictions, speed limits or access rules.

## Navigation (optional)

`minimap_nav.c` and `minimap_nav.h`: GPS fixes on the roads of the map, and on a route. The module uses only the interface described here. Without it the driver and the route
search build and work unchanged: leave the file out, or build with `-DMINIMAP_NAV=OFF`.

```c
#include "minimap_nav.h"
mm_nav_fix fix = { lon, lat, speed, course, unix_ms };   /* speed or course < 0: not known */
mm_nav_pos pos;
int e = mm_nav_snap(maps, n_maps, &fix, NULL, &cache, &pos);
if (e == MM_OK) {
    /* pos.lon, pos.lat: the position on the road; pos.dist_m: how far the fix was off;
     * pos.bearing: the way the road runs; pos.road: class, name index, one-way, ... */
}
```

A fix is a plain structure in fixed units, so the module does not depend on the receiver:
position in degrees, speed in m/s, course over ground in degrees clockwise from north, time
in UNIX milliseconds. `mm_nav_snap` puts one fix on the road. Each call stands alone; nothing
is remembered between fixes and nothing depends on how often they arrive.

- The course is used unless the speed is known to be below 2 m/s, where receivers report a
  random course. The nearest road that runs within 45° of the course is taken, a one-way
  road only in its own direction (`MM_NAV_COURSE` in `pos.flags`).
- If no road within the radius fits the course, the nearest road of any direction is taken
  and `MM_NAV_MISFIT` is set. Without a usable course the nearest road is taken.
- Roads further than 50 m from the fix are not considered: `MM_E_NOROAD`.
- `mm_nav_opts` changes radius, speed limit, angle and the road classes considered.

Call it from the task that owns the maps and the cache; other tasks (receiver, sensors) hand
their fixes over. The driver has no locks.

Simulated drives (fastest paths between random junctions, one fix per second, Gaussian noise
on position and 5° on the course), share of fixes put on the driven road:

| Position noise | Hamburg, with course | without | Schleswig-Holstein, with course | without |
|---|---|---|---|---|
| 5 m | 98.7 % | 91.6 % | 99.2 % | 96.1 % |
| 10 m | 97.0 % | 83.2 % | 98.2 % | 92.1 % |
| 15 m | 95.3 % | 77.6 % | 96.9 % | 89.2 % |

Cost on the PC: 10 µs per fix from the cache, 190 µs without one (central Hamburg).

### Following a route

Where on a stored route is the vehicle, how much is left, and has the vehicle left the route? It works on the route's points alone, without map
tiles and without the cache.

```c
static mm_nav_route nav;                           /* 56 bytes of state, yours */
mm_nav_route_start(&nav, &route);                  /* after every mm_route_find */
...
mm_nav_progress p;                                 /* for every fix */
mm_nav_route_follow(&nav, &route, &fix, NULL, &p);
if (p.flags & MM_NAV_ON_ROUTE)  { /* p.lon, p.lat on the route; p.done_m, p.left_m, p.left_s */ }
if (p.flags & MM_NAV_ARRIVED)   { /* at most 30 m of the route are left */ }
if (p.flags & MM_NAV_OFF_ROUTE) {
    /* the route was left. Where the vehicle is now, and a new route from there: */
    mm_nav_snap(maps, n_maps, &fix, NULL, &cache, &pos);
    opt.start = &pos.road;
    mm_route_find(maps, n_maps, 0, 0, goal_lon, goal_lat, &opt, &cache, &route);
}
```

- A fix is on the route if it lies within 25 m of a part of the route that runs the way of
  its course (`MM_NAV_OFF_ROUTE_M`, `mm_nav_opts.off_route_m`). Driving a road of the route
  the wrong way is not on the route.
- The route counts as left when the fixes have been off it for 5 s
  (`MM_NAV_OFF_ROUTE_S`, `off_route_s`), and only after a fix was on it: a vehicle still
  parked beside the road has not left anything. The call only reports it; the road position
  and the new route are the application's next calls, as above.
- `MM_NAV_ARRIVED`: on the route with at most 30 m left (`MM_NAV_ARRIVE_M`, `arrive_m`).
- The part of the route the vehicle can have reached since the last fix is searched first,
  so the position moves along the route and does not jump to another part that passes
  nearby; only if the fix is not on the route there, the whole route is searched. All timing
  comes from `time_ms` of the fixes, so the fix rate does not matter.
- `left_s` is the route's time in proportion to the length left. The route does not know
  how fast each of its parts is, so on a route that mixes town and motorway it is rough.

Measured on routes the driver searched in Hamburg (10 routes, 73 km, a fix per second at
50 km/h; Schleswig-Holstein gives the same picture):

| Drive | on the route | wrongly "left the route" | progress error, median / 95 % |
|---|---|---|---|
| no noise | 100 % | never | 0.2 m / 0.4 m |
| 5 m position noise | 100 % | never | 3.4 m / 9.5 m |
| 10 m | 99.0 % | never | 6.5 m / 19.9 m |
| 10 m, drifting over 30 s | 98.7 % | 26 of 5,224 fixes | 7.1 m / 20.4 m |
| 5 m, one fix per 5 s | 100 % | never | 3.3 m / 9.8 m |
| 5 m, 60 s without fixes | 100 % | never | 3.3 m / 9.6 m |

35 drives that leave their route: every one is reported, 4 s (median) to 6 s after the
vehicle is more than 25 m from the route for good. With 10 m of noise the progress steps
back by more than 5 m at about one fix in eleven: the position is the nearest point of the
route to each fix, not smoothed. Cost: under 1 µs per fix on the PC.

## Lower-level access

For your own renderer or your own navigation logic:
`mm_tile_find()`, `mm_tile_decode()` / `mm_tile_visit()` (callbacks per piece and line/arc element),
`mm_tile_graph()` (the road graph of a tile: connection points and lengths, cached compactly),
`mm_tile_extent()`, `mm_name()`, `mm_arc_flatten()`, `mm_element_length()`, `mm_lonlat_to_world()`.
`mm_name()` returns the length of the name, `MM_E_LIMIT` if the buffer is too small for it and
`MM_E_FORMAT` if there is no name of that index. `mm_render_stats` (last argument but one of
the render calls) counts tiles, pieces, lines, labels and tile decodes of a frame.

## Resources

| Item | Size |
|---|---|
| `mm_map` per open file | 1,864 bytes (1,848 on 32-bit CPUs) |
| `mm_render_mem` (labels, house-number grid) | 1,540 bytes |
| Stack, deepest paths, 32-bit CPU (ESP32-C6 build, sum of the frames; the port's callbacks come on top) | roads and street names 1.3 KiB plus the arc recursion (0.1 KiB per level, 13 levels at most); house numbers 2.6 KiB, and 3.1 KiB for a number far along one of the rare long road pieces when there is no cache |
| Code, ESP32-C6 build (`-Os`, riscv32-esp-elf-gcc 15.2, object files) | driver 29,590 bytes, route search 13,479, navigation 4,732; the linker drops functions that are not called |
| Code on other CPUs (gcc 15.2, object files; driver / route search / navigation) | Cortex-M4, Thumb-2, soft float, `-Os`: 23,804 / 10,817 / 3,622 bytes. x86-64, `-O2`: 43,343 / 19,555 / 6,295 bytes |
| `mm_cache` (without its buffer) | 3.3 KiB (2.9 KiB on 32-bit CPUs); 1 KiB less with `MM_CACHE_TILES` 64 |
| Route search context (static, `mm_route_static_size()`) | 3.7 KiB (3.1 KiB on 32-bit CPUs) |
| `mm_snap` | no static memory. Stack on a 32-bit CPU (ESP32-C6 build): 0.7 KiB plus the arc recursion (0.1 KiB per level, 13 levels at most), plus 0.5 KiB without a cache |
| Navigation module (`minimap_nav.c`) | no static memory; code 4.7 KiB on the ESP32-C6 (3.0 KiB of it for following a route; the linker drops what is not called); `mm_nav_pos` 120 bytes, `mm_nav_fix` 32, `mm_nav_route` 56, `mm_nav_progress` 56 bytes on a 32-bit CPU; stack 0.1 KiB on top of `mm_snap`, 0.5 KiB plus the arc recursion for following a route |
| A stored route (inside the cache buffer) | 12 bytes per point |
| Configuration | `MM_READ_BUF` (read window, 64), `MM_MAX_LABELS` (64, at most 255), `MM_NAME_MAX` (128), `MM_CACHE_TILES` (96), `MM_ADDR_POLY` (64), `MM_ADDR_TEXT` (24), `MM_NUMBER_GRID` (512) |

Sizes are from the PC (x86-64) unless a line says otherwise.

Render time for a 900 × 700 view of central Hamburg on the PC: 11–21 ms including pixel
drawing.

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
echo "9.999313 53.557388 9.995257 53.558458 114" | ./mm_route_test 200 hamburg.mmap   # 5th value: course at the start
echo "9.9935 53.5525 10 0" | ./mm_nav_test 200 hamburg.mmap          # fix: lon lat speed course
./sdl_demo --at 9.9935,53.5525,17.5 --fix 9.9935,53.5525,0,10 hamburg.mmap
./sdl_demo --fixes ../examples/drive_hamburg.txt --to 9.963328,53.546144 --play-speed 10 hamburg.mmap
cmake -DMINIMAP_NAV=OFF .. && make         # the driver without the navigation module
```

### The emulator

`sdl_demo` uses the driver exactly like the device (memory-mapped map, one static 200 KiB
cache that also holds the route, a static label buffer). Route results are also printed to
the terminal. The font is searched in the usual places and with `fc-match`; `--font
file.ttf` overrides. Without `--at lon,lat,zoom` the view starts where the first map has
most of its data.

The bar at the top:

- **Line 1, RAM:** the driver's static state with the sizes of this PC build (a 32-bit device
  needs less, see Resources).
- **Line 2, cache:** the cache buffer: bytes held by tiles and their number, bytes lent to
  the route, bytes free. Then how the last frame got its tiles, from `mm_render_stats`:
  through the cache (tiles decoded for it, tile visits served from RAM), or without it and
  why (no cache, too many tiles in the frame, cache too small), with the number of tile
  decodes.
- **Line 3, the last frame:** the time of `mm_render_cached`, split into the driver's part
  and the time spent in the emulator's own drawing callbacks (SDL and the font renderer,
  usually most of it), and what was drawn. All times are of the PC: they compare frames
  with each other, not with a device.
- **Line 4:** the route and its search. **Lines 5 and 6** (navigation module): the GPS fix
  and the drive.

Each line fits a window 1000 pixels wide.

- **Map:** drag = pan, wheel = zoom. Key `l` switches between all labels, places only,
  streets only and none; `n` house numbers; `c` casing. Place names use larger, bold fonts
  with a white halo.
- **Route:** left click = start, right click = goal (keys `s`, `g`, `r` = clear), or
  `--route lon,lat,lon,lat`.
- **Other devices:** `--cache-kb n` (tile cache, default 200; it also holds the route),
  `--route-kb n` (most work memory the route search may borrow from it, default three
  quarters), `--route-levels near,mid,far` (hierarchy in km, default 1.5,6,20),
  `--route-weight w` (default 1.5, 1 = best route).
- **GPS fix** (with the navigation module): `--fix lon,lat,course,speed` or key `f` (fix at
  the view centre; `,` and `.` turn its course, `x` removes it). The fix is orange with its
  course, the position `mm_nav_snap` gives it on the road is blue; the fifth line of the bar
  names the road and tells how it was chosen.
- **Route from the fix:** `--to lon,lat` (with `--fix`) or key `d` searches the route as a
  device does while driving: from the fix's position on its road, leaving in the direction
  of travel. The bar says when the route begins with a turn-around.
- **A drive:** `--fixes drive.txt` plays a file with one fix per line (`lon lat speed course
  [time_ms]`, the input format of `mm_nav_test`), each fix at its time; `--play-speed x`
  for faster, space = pause, Return = next fix, `v` = the view follows. With `--to lon,lat`
  the drive is followed on its route: the sixth line of the bar shows distance done and left
  and whether the drive is on the route, and when the route was left a new one is searched
  from the fix. `--play n` takes the first n fixes at once, for `--snapshot`.
- **Ready drive:** `examples/drive_hamburg.txt` on the Hamburg map: the vehicle follows its
  route, misses a turn, gets a new route and arrives (the command is in the file's first
  lines). Other drives that leave their route can be written with
  `NAV_DRIVE_FILE=drive.txt python3 ../tools/nav_check.py map.mmap`; it prints the goal for
  `--to`.
- **Without a display:** `SDL_VIDEODRIVER=dummy ./sdl_demo --snapshot out.bmp ...` draws one
  frame, saves it and prints the lines of the bar. `--keys string` presses keys before
  that, one per frame, and prints the bar for every frame: the letters and signs above,
  `<` `>` `^` `_` for the arrow keys, `!` for Return. For example `--keys "cc"` draws the
  same view three times and shows what the second and third frame take from the cache.

### The checks

All four compare the driver with a reference in Python (the reader in `../python`) and
must report 0 mismatches:

```sh
MM_DUMP=./mm_dump python3 ../tools/compare_c.py hamburg.mmap
MM_ROUTE_TEST=./mm_route_test python3 ../tools/route_check.py hamburg.mmap 40 [cache_kb]
MM_NAV_TEST=./mm_nav_test python3 ../tools/nav_check.py hamburg.mmap [fixes] [drives] [cache_kb]
MM_PROBE=./mm_probe python3 ../tools/addr_check.py hamburg.mmap [cache_kb] [tx,ty ...]
```

`compare_c.py` checks `mm_dump` against the Python reader: every tile, piece, element and
name, with both storage modes and through the tile cache (`MM_DUMP_CACHE_KB=n`).
`mm_render_ppm` takes `MM_CACHE_KB=n`, `MM_FRAMES=k` and `MM_NODRAW=1` (time the driver
alone), and prints the tile decodes of the last frame and whether it went through the cache.
`mm_route_test` reads its options from the environment: `MM_WEIGHT` (search weight),
`MM_NEAR_M` / `MM_MID_M` / `MM_FAR_M` (hierarchy), `MM_SPEED` (km/h per road class, comma
separated; 0 = class not used), `MM_UTURN_S`, `MM_START_M` (radius for a start with a
course), `MM_WORK_KB` (work memory) and `MM_COLD=1` (empty cache before each route). Its
output line ends with the steps of widening and narrowing of the last attempt.

`route_check.py` runs routes between random junctions and compares their travel time with
the best possible time and with the same road hierarchy in Python: the hierarchy of the
search's last attempt, which `mm_route_test` reports as steps of widening and narrowing.
The times must match, and where the driver finds no route the reference must find none
either. It then does the same for starts inside a road with a direction of travel, for
three turn-around costs. One known false alarm in the first part: the driver does not apply
the hierarchy to the start's own stretch of road, the reference does, so a start junction
whose minor road runs more than 1.5 km to its next junction is reported as a mismatch with a
driver time below the reference (1 of 100 routes in Bavaria, none in Hamburg or
Schleswig-Holstein).

`addr_check.py` compares every house number the driver gives (`mm_probe numbers ... list`)
with the Python reader's: the same numbers in the same order, with text, street, postcode
and side equal, the position within 1.5 units and the road direction within 0.02 (a number
on a vertex of its road may have the direction of either element). It reads the driver's
output tile by tile, so it needs about 40 MB whatever the map; a large state map takes a
few minutes, and several at once are too much for a small PC. 0 mismatches on the 9 state
maps it was run on (Baden-Württemberg, Bavaria, Berlin, Brandenburg, Bremen, Hamburg,
Hessen, Mecklenburg-Vorpommern, Niedersachsen).

`mm_probe` prints what the driver does with a list of inputs in a form that can be
compared, long results as hashes: routes (`routes`), all house numbers of a map
(`numbers`), the line and text calls of views (`frames`, with a check of
`mm_render_stats` against the callbacks), the street labels of views (`labels`), searches
and `mm_snap` calls with a storage port that fails at chosen reads (`faults`: the result
must be the right one or an error), and every name into buffers that are too small
(`names`). The head of `tools/mm_probe.c` describes inputs, output and options.

```sh
echo "9.935 53.55 10.03 53.585" | ./mm_probe routes 200 hamburg.mmap
./mm_probe numbers 0 hamburg.mmap                 # all house numbers: count, hash, result codes
echo "9.99 53.55 16 240 280" | ./mm_probe frames 200 2 hamburg.mmap
echo "9.935 53.55 10.03 53.585" | ./mm_probe faults route 200 hamburg.mmap
./mm_probe faults snap 0 hamburg.mmap && ./mm_probe names hamburg.mmap
```

`regress.py` is for comparing the driver before and after a change. `run` puts a fixed set
of inputs through `mm_probe` and writes one result file per job: 3,939 route requests with
a road at both ends (Bavaria and Hamburg, caches from 16 to 4096 KiB, with a course at the
start, across three map files), every house number of every state map, and 850 views with
caches from none to 2 MiB. It also checks the run against itself: frames through a cache
equal frames without, the statistics equal the callbacks, house numbers do not depend on
cache or storage port. `compare` tells what differs between two runs; a route that was
found must be the same route. It expects the 16 state maps of Germany in one folder and
needs about a minute and a half:

```sh
MM_PROBE=./mm_probe python3 ../tools/regress.py run before maps/         # with the old driver
MM_PROBE=./mm_probe python3 ../tools/regress.py run after maps/          # with the new one
python3 ../tools/regress.py compare before after
```

`build_check.sh [map.mmap]` is the first step after a change: the three driver files without
a warning under `-Wall -Wextra -Wpedantic` on gcc and clang, the CMake build with and
without the navigation module, the code size of the ESP32-C6 build if that compiler is
installed, and with a map `mm_probe` under the address and undefined-behaviour sanitizers
on a few routes, frames, house numbers, names and failing reads, with caches down to 3 KiB.

`nav_check.py` checks `mm_nav_test` against a Python reference that tests every road
element around a fix without shortcuts: every field of the result must agree (0 mismatches
on Hamburg and Schleswig-Holstein, 3,000 random fixes each). It then runs the simulated
drives of the table above. Its third part does the same for following a route: a reference
for single fixes on routes the driver searched (0 mismatches in 1,500 fixes per map), the
drives of the second table, and drives that leave their route. It fails on a mismatch, when
a drive without noise is not followed exactly, when a drive with up to 5 m of noise counts
as having left its route, and when a drive that leaves its route is not reported.

## What is built, and what is not

Built:

| Part | What it does |
|---|---|
| Driver | reads `.mmap` files from flash or memory; draws roads with street labels, place names and house numbers; searches addresses and places; finds the nearest road to a position, also by direction of travel (`mm_snap`) |
| Route search | fastest route at run time, kept in the tile cache, drawn over the map; can start on the road and in the direction the vehicle travels, with a cost for turning around |
| Navigation | puts each GPS fix on its road; follows a route: position on it, distance and time left, "left the route", arrival |
| Tools | dumps and renders maps, runs routes and fixes from the command line; four checks against Python references; a probe for comparing the driver before and after a change |
| Emulator | everything above on the PC, including a drive played from a file of fixes with a new route when the route was left |

Not built:

| Item | State |
|---|---|
| Turn-by-turn instructions | not designed; the route must first carry road names and junctions |
| A road class per route point | not started; would make the time left right on routes that mix town and motorway |
| Road closures and traffic jams | evaluated: possible without a change of the map format |
| Following the road from fix to fix without a route | measured with a prototype and not built, see below |
| The goal of a route on its road | not started; the goal is put on the nearest road by distance |
| Turn restrictions, speed limits, access rules | not in the map files |
| Packaging for Arduino / PlatformIO / ESP-IDF | not started |

Known weak spots:

- Corrupt map files are not fully validated on open; a file from the encoder is fine.
- For a start or goal on a loop road (a turning circle) the drawn route can go the long way
  round while its time is that of the short way.
- With slowly drifting position errors of about 10 m, a drive on its route is now and then
  reported as having left it (26 of 5,224 fixes in the test): the price of the 25 m limit.
- The time left on a route is in proportion to the distance left.
- A street that crosses the border between two map files is labelled once per file: the
  test that keeps a street from being labelled twice within 260 pixels compares name
  indexes, which count within one file. Along state borders about a third of the views
  that show labels of two files have such a pair.
- A goal that cannot be reached is expensive when much can be reached around it and the cache
  is small: the search tries up to eight times and fills its work memory each time (Hamburg,
  200 KiB cache: up to 0.7 s on the PC). Most such requests end after a few junctions.
- About 4 % of test routes between random points beside roads in Hamburg find no route (1 %
  in Bavaria): dead ends behind one-way roads and pieces of road that the map does not
  connect have not been told apart from a hierarchy that is still too narrow.
- A cache too small for a frame costs slightly more than no cache (see Tile cache).

Not verified: timing and stack on the real ESP32-C6 for anything of the navigation, and for
the changes to rendering with several map files; recorded GPS tracks from real drives (all
navigation tests use simulated fixes); fix rates above 1 Hz; in the emulator the mouse, a
real window and real-time playback (its keys were pressed without a display, with `--keys`).
The checks ran on the maps of Hamburg, Schleswig-Holstein and Bavaria; house numbers and
rendering with all 16 state maps of Germany open.

Every fix is placed on its own. Following the road from fix to fix (stay on the current road
or one connected to it until the fix has left it by a set distance for a set time) was
measured with a prototype on simulated drives and is not built: it raised the share of fixes
on the driven road by 0.1 to 0.6 points only (for example 96.5 to 97.0 % at 10 m of noise)
and made the position jump 10 to 30 % less often. Most of the remaining misses are position
errors along the road at a turn, where the other road is connected and the rule cannot
exclude it. Following a known route settles those cases.

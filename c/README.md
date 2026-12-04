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
mm_io io = { my_read, NULL, NULL, 0 };         /* or: { NULL, NULL, mapped_pointer, mapped_length } */
static mm_map map;                             /* ~1.8 KiB, provided by you */
int err = mm_open(&map, &io);                  /* optional: mm_check_crc(&map) */
```

With memory-mapped flash (ESP32 `esp_partition_mmap`, STM32 QSPI memory-mapped mode) or a
map compiled into the firmware, pass the pointer instead of a read function.

The last field is the number of bytes that can be read: the length of the mapping, of the
file or of the partition. With it `mm_open` refuses a file that is shorter than its header
says (`MM_E_FORMAT`), for example a download that broke off; without it (0) the header is
trusted, and a mapped file that was cut short is read beyond its end.

`mm_open` refuses a file whose header or section parameters are out of range
(`MM_E_FORMAT`: for example a tile grid outside its level or a field width that does not
fit), so that a damaged header cannot lead the driver's arithmetic astray: the checksum of
`mm_check_crc` does not cover the header. A tile whose data puts a point further from the
tile than the header's `max_overhang` allows ends with `MM_E_FORMAT` as well. `MM_E_LIMIT`
is a map whose road pieces reach more than `MM_MAX_OVERHANG` (16) tiles beyond their own;
the encoder warns about such a map.
After `mm_open`, `map.region_id` is the name the map was encoded with (free text:
"hamburg") and `map.country` the country it lies in, two capital letters after ISO 3166-1
("DE"), if the encoder was told so (`--country`). It is `""` for a map that does not say,
as every map encoded before 2026-12-03. An application takes from it what follows from
the country, for example the language in which a speech engine reads the road names of
that map. A driver from before reads a map with a country and does not see it.

Whatever else is wrong in a file, a call ends with a result or an error code:
[`damage_check.py`](../tools/validation) tests that with thousands of damaged copies of a
map under the sanitizers. What it cannot promise is a right result from a damaged file:
that is what `mm_check_crc` is for.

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
mm_render(maps, 1, &view, &draw, &mem, NULL, NULL);   /* no statistics, no tile cache */
```

The zoom of a view is `MM_ZOOM_MIN` (0) to `MM_ZOOM_MAX` (32); outside that range, or with a
zoom that is no number (NaN), `mm_render` returns `MM_E_LIMIT`. A position out of range or
that is no number is taken as a valid one at the edge of the world, also by the route
search: nothing is drawn or found there, and nothing undefined happens.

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
mm_render(maps, 1, &view, &draw, &mem, NULL, &cache);   /* the last argument: the cache */
mm_tile_visit(&map, &cache, tx, ty, MM_ROAD, &area, &callbacks);   /* own lookups */
```

The buffer also holds the cache's own tables, so nothing but the buffer's size sets how many
tiles a cache can keep: a lookup table at its start (2 bytes per 64 to 128 bytes of buffer,
1.6 to 3.1 % of it) and a record of 28 bytes per tile held (32 on a 64-bit CPU). A cache
holds at most one tile per 128 to 256 bytes of buffer (half the slots of the lookup table),
and 16,384 in all. `mm_cache_free()` returns the bytes free for more tiles.

Too small a buffer is still correct, only slower. While a frame is drawn, the cache keeps
the tiles the frame has used. If the frame's tiles do not fit the buffer together, those
that fit are drawn from the cache in every pass and the others are decoded directly, as
without a cache. Such a frame costs about as much as one without a cache when next to
nothing fits, and less the more fits; `mm_render_stats.cache` shows
`MM_FRAME_CACHE_TOO_SMALL`.

A frame may read any number of tiles. Zoomed far out it reads hundreds, but only the main
roads of each are drawn and stored, so they are small. What the tiles of one view take in
the cache with their records, measured at six places in Germany from open country to the
Ruhr and Berlin:

| View | Zoom 11 | Zoom 10 | Zoom 9 | Zoom 8 | Zoom 7 |
|---|---|---|---|---|---|
| 240 x 280 | 30 to 39 tiles, 9 to 191 KiB | 90 to 136 tiles, 9 to 71 KiB | 359 to 440 tiles, 35 to 186 KiB | 1,200 to 1,326 tiles, 114 to 434 KiB | 3,528 to 4,702 tiles, 357 to 902 KiB |
| 184 x 74 | 10 to 15 tiles, 4 to 98 KiB | 28 to 41 tiles, 3 to 49 KiB | 105 to 130 tiles, 8 to 79 KiB | 306 to 398 tiles, 29 to 154 KiB | 987 to 1,126 tiles, 94 to 350 KiB |

A cache also needs a slot for every tile: 200 KiB hold 1,024 tiles at most, 1,000 KiB 4,096.
Zoom 11 is the heaviest per tile: roads down to tertiary are still drawn there; from zoom
10 outward only motorways to primary roads.
`mm_render_stats` tells what a frame did: `cache` says whether it was drawn through the cache
(`MM_FRAME_CACHED`) or got only a part of its tiles from it, and `decodes` is the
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
static void on_address(void *user, const mm_address *a)    /* called for every match */
{
    *(mm_address *)user = *a;                              /* here: keep the last one */
}

mm_address hit;
int n = mm_search_address(map, &cache, "Ratzeburger Allee", "88", NULL, on_address, &hit);   /* or a postcode */
/* n > 0: hit holds a match */
```

`mm_search_address()` returns how many matches it found (0 = none) or an error code. The
callback decides what to keep: one match as here, a list, or the one nearest to a
place. The street name must match the map exactly (case-sensitive); numbers compare without
spaces and case ("12 A" = "12a"). `mm_addresses_in_tile()` lists a tile's numbers,
`mm_postcode()` gives the postcode text.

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
distance, the road's class, name index, one-way flag and attributes (`attr`: roundabout, no
through traffic, tunnel, see Lower-level access), the road's direction at the point,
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
mm_render(maps, n_maps, &view, &draw, &mem, NULL, &cache);
mm_route_draw(&route, &view, &draw);            /* line style cls = MM_ROUTE_CLASS */
...
mm_route_release(&route, &cache);               /* route no longer shown: memory back to the cache */
```

The route takes 12 bytes per point at the top end of the cache buffer, about 2–5 points per
km (a 610 km route across Germany: 1,186 points, 14 KiB); the cache works with the rest.

Behind its points the route carries what it runs on, for turn directions and for showing
the road's name:

- `route.road[0 .. n_road-1]`: one entry for every stretch on which name, class and
  attributes of the road stay the same, with the route point where it begins, the name index
  and the map file it counts in (`mm_name(maps[road.map], road.name, ...)`), the class and
  the attributes (roundabout, tunnel, no through traffic). `MM_ROUTE_SAME_NAME` in its
  `flags` says that the name is that of the road before (only class or attributes changed,
  or the road goes on in another map file, where its name has another index). 12 bytes each.
- `MM_ROUTE_JUNCTION(&route, i)`: not 0 if another road leaves at route point `i` besides
  the one the route goes on with, a road that the search could have taken and that does not
  lead straight back to the junction before. `MM_ROUTE_JUNCTION_LEFT` and `_RIGHT` mark a
  fork: such a road leaves within 45 degrees (`mm_route_opts.fork_deg`) of the direction the
  route takes, on that side of the route; `MM_ROUTE_JUNCTION_PLAIN` is every other junction.
  Far from start and goal the search looks at main roads only, so a minor road that leaves
  there does not count. On a roundabout every road counts, whatever its class: the
  junctions along it are its exits. Two bits per point.

In a city that is about a fifth more memory than the points alone (352 Hamburg routes: 6,495
roads for 35,576 points), on long routes less.
A cache holds one route. A new search gives up the old route first, also when it then fails.
`route.pt` is valid until the next `mm_route_find()` with that cache, `mm_route_release()`
or `mm_cache_init()`; `mm_cache_clear()` keeps it. If a search ends with `MM_E_LIMIT`, the
cache was too small: `route.missing_bytes` tells how much room the route (points, roads, junctions) lacked, and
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
extra attempts: up to eight searches that each fill the work memory.
`mm_route_opts.max_attempts` sets that number (0 = 8). Each search counts: the first, up to
two with more work memory, then those with fewer or more roads. With a cache of 200 KiB or
more, 4 found every test route that 8 found (Hamburg, Bavaria, three states, routes across
Germany), and the slowest failing request in Hamburg took 346 ms instead of 759 ms on the
PC. A small cache needs the later searches: Hamburg at 64 KiB finds 327 of 500 requests
with 4 attempts and 350 with 8. Schleswig-Holstein, 60 routes of
20–200 km, 200 KiB cache: median 885, largest 1,933 junctions (~42 KiB), one attempt each.
`mm_route_opts.work_max` limits what the search may borrow.
`mm_route_opts.weight` (default 1.5, 1 = best route) makes the search narrower: on
60 long routes in Schleswig-Holstein (20–200 km) 40 % fewer junctions and half the tile reads
compared with 1, route time median +0 %, 90 % within +0.85 %, worst +6 %.
Routes across region files work (junctions are matched by coordinates). Without turn
restrictions or speed limits.

### Roads without through traffic

A map with attributes marks roads that are not open to through traffic of cars: closed to
them, private, or only for those with a goal there (`MM_ATTR_NO_THROUGH`). The route uses
such a road only to leave the place of the start and to reach the goal:

- If the start (or the goal) lies on such a road, the roads of that kind that are connected
  to it, over such roads alone, are its zone, and the route may use them. All others are
  left aside as if they were not there, also close to start and goal.
- A place that can only be reached through such a road would have no route. Then the search
  is repeated with such roads let in everywhere, at a price: outside the zones of start and
  goal each counts `mm_route_opts.through_cost` times its time (default 10). The route
  passes through the one it needs and takes no other as a short cut, unless that saves more
  than this multiple of the time on it. `route.restricted` has `MM_ROUTE_THROUGH`, and
  `route.time_s` is driving time, without the price. A factor of 1 makes them roads like any
  other in that search; a high factor makes that search larger, because it looks at
  everything that is cheaper to reach first. If the work memory does not suffice for it,
  the search is repeated without the price before it gives roads up
  (`MM_ROUTE_THROUGH_FREE`): the route counts more than the price.
- `route.restricted` also tells whether start or goal lie on such a road
  (`MM_ROUTE_START_RESTRICTED`, `MM_ROUTE_GOAL_RESTRICTED`). A zone of more than
  `MM_ROUTE_ZONE` (32) connection points is not listed: there every such road within
  `near_m` of the start (the goal) may be used (`MM_ROUTE_START_WIDE`, `MM_ROUTE_GOAL_WIDE`;
  6 of 2,346 groups of such roads in four German states are that large).
- `mm_route_opts.use_restricted = 1` turns the rule off.

Hamburg, 500 requests between random points, 200 KiB cache, the map with attributes: of 352
routes 21 take another way than without the rule, on average 92 s longer (416 s at most);
46 start or end on such a road; 2 are found only by passing through such roads. A map
without attributes has no such roads, and its routes are as before.

What the price does, on 2,000 requests each between points on roads of Hamburg, Bremen,
Saarland and Schleswig-Holstein (200 KiB cache): 127 of the 6,753 routes found have to pass
through such roads. Against the same search with all of them free, 47 of the 127 take
another way: together they run 102 km on such roads instead of 141 km, for 4 % more
driving time, and their searches hold 27 % more junctions. One route in Bremen drives
587 s longer to stay off 1 km of such road: that is what a factor of 10 accepts. No request
is lost by it, and every other route is the same. Higher factors change little: Hamburg has
the same routes at 10 and at 1,000, Bremen 80 km instead of 82 km on such roads from 30 on.
With a 64 KiB cache in Hamburg the same 1,517 requests are found as before; there the
price is dropped where the search with it does not fit.

### Closed and slow roads

A search can be told which roads are closed and which are slow, for example from traffic
messages. The route search knows nothing about traffic: it takes a list of road segments
with a speed, and the application (or the navigation module) makes that list.

```c
mm_road_pt p;                                    /* the road at a position */
mm_snap(maps, n, x, y, radius, NULL, &cache, &p);

static mm_route_edge edge[1];
static mm_route_event event[1];
edge[0] = (mm_route_edge){p.ax, p.ay, p.bx, p.by, p.la + p.lb, 1};      /* both ways */
event[0].box.x0 = p.ax < p.bx ? p.ax : p.bx;     /* a box around its connection points */
event[0].box.x1 = p.ax < p.bx ? p.bx : p.ax;
event[0].box.y0 = p.ay < p.by ? p.ay : p.by;
event[0].box.y1 = p.ay < p.by ? p.by : p.ay;
event[0].first = 0;
event[0].n = 1;
event[0].speed_pct = 0;                          /* 0 = closed, 1..99 = that slow */

mm_route_opts opt = {0};
opt.event = event; opt.n_event = 1;
opt.edge = edge;   opt.n_edge = 1;
mm_route_find(maps, n, lon0, lat0, lon1, lat1, &opt, &cache, &route);
```

- A segment (`mm_route_edge`) is the road between two neighbouring connection points, in
  the direction from A to B, or in both. `mm_snap` gives the two points and the length for
  any position on a road. The length belongs to the segment: it tells two roads between
  the same two points apart.
- An event (`mm_route_event`) is a run of segments in the list that share a speed: 0 =
  closed, 1 to 99 = percent of the road's own speed. Its box must hold the connection
  points of its segments; the search looks for a road only in the events whose box holds
  both of its ends, so a box around one stretch of road is what keeps the lookup cheap.
- A closed road is not driven. It is still a road at its junctions: the route's junctions
  (`MM_ROUTE_JUNCTION`) do not change with it, so the navigation reports the turn away
  from a closed road as a turn.
- A slow road is driven if that is still the fastest way. `route.time_s` contains the time
  it costs, and `route.delay_s` says how much of `time_s` that is.
- Two cases drive a closed road all the same, at `mm_route_opts.closed_cost` times its time
  (default 100), so that the route takes as little closed road as it can. `route.closed`
  says which, and `route.time_s` stays driving time:
  - The start lies on a closed road with no open way off it, or the goal on one with no
    open way onto it (`MM_ROUTE_START_CLOSED`, `MM_ROUTE_GOAL_CLOSED`): the roads of that
    event are driven at the price; every other closed road stays closed. A start or goal
    at the very end of a closed road is at its junction and not on it.
  - There is no way at all without a closed road, for example a village behind a closure:
    the search is repeated once with every closed road at the price
    (`MM_ROUTE_CLOSED_THROUGH`). It is the same last search that lets roads without
    through traffic in at their price (see above): one search for both.
  - `MM_ROUTE_CLOSED_PASSED` is set if the route that was found runs over a closed road.
- Far from start and goal the search looks at major roads only, and a closed motorway
  there would have no way round, or a long one. So around a closed road, and around a road
  at 50 % of its speed or slower (`mm_route_opts.area_pct`), the search takes smaller roads
  as it does around start and goal: all roads within `near_m` of the event's box, up to
  tertiary within `mid_m`, up to secondary within `far_m`. `mm_route_opts.event_area`
  scales these distances there (negative = no smaller roads around events). They cost
  work memory, the more the more events there are and the longer their boxes; when it
  runs out, the search goes on without them (`MM_ROUTE_AREAS_OFF` in `route.closed`).
- The lists are the caller's and are only read while `mm_route_find` runs; the driver
  keeps nothing of them.

What the smaller roads around events do, with the 16 state maps of Germany open (routes
between city centres, one motorway segment of the route closed halfway, 1,000 KiB cache):

| Route | open | closed, no smaller roads | closed, with them |
|---|---|---|---|
| Hamburg to Bremen, 121 km | 72 min | 99 min, 4,143 junctions | 84 min, 2,597 junctions |
| Hamburg to Frankfurt, 493 km | 274 min | 289 min, 2,923 junctions | 288 min, 3,154 junctions |
| Cologne to Berlin, 629 km | 361 min | 353 min, 5,831 junctions | 353 min, 5,998 junctions |
| Flensburg to Munich, 926 km | 509 min | 524 min, 6,113 junctions | 524 min, 6,363 junctions |

All in one attempt; with 512 KiB the last route takes two, with or without a closure
nearby. (Cologne to Berlin is faster with the closure: the search with the default weight
of 1.5 does not always find the fastest route, and the closure pushed it onto a better
one.) Many slow roads cost more: 50 single segments at 30 % of their speed along Flensburg
to Munich make the search hold 28,227 junctions instead of 11,232 and take three attempts
instead of two, for the same route; with 512 KiB it gives the smaller roads up and takes
four attempts instead of three. One long slow stretch gets a faster route from them in 2
of 12 cases tried (Hamburg to Bremen, 6 % of the route at 20 %: 87 instead of 99 min), at
up to 2.7 times the junctions. Inside a city they are dearest: 50 slow segments in 8
events across Hamburg make 100 routes cost 2.7 times the instructions, for routes that are
0.2 % faster in all. `area_pct = 1` keeps the smaller roads to closed roads.

What the lookup costs, in instructions of 100 routes across Hamburg (PC): no list +0.1 %
against the driver before; 50 segments in 8 events along roads +1.2 %, 500 segments in 82
events +7.5 %. Segments scattered over the whole city, 10 per event, so that every box
covers the city: +4.8 % with 50 and +50 % with 500.

## Navigation (optional)

`minimap_nav.c` and `minimap_nav.h`: GPS fixes on the roads of the map, and on a route with
the next manoeuvre (turn, fork, exit, roundabout). The module uses only the interface described here. Without it the driver and the route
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

Where on a stored route is the vehicle, how much is left, what is the next manoeuvre, and
has the vehicle left the route? It works on what the route carries alone (points, roads,
junctions), without map tiles and without the cache.

```c
static mm_nav_route nav;                           /* 88 bytes of state, yours */
mm_nav_route_start(&nav, &route);                  /* after every mm_route_find */
...
mm_nav_progress p;                                 /* for every fix */
mm_nav_route_follow(&nav, &route, &fix, NULL, &p);
if (p.flags & MM_NAV_ON_ROUTE)  { /* p.lon, p.lat on the route; p.done_m, p.left_m, p.left_s */ }
/* p.next: the next manoeuvre; p.road: the road the vehicle is on (route.road[p.road]) */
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

**A route of your own.** These calls and `mm_route_draw` read the route's open fields and
nothing else, so an application may fill an `mm_route` itself, for example with a recorded
track: all fields zero, then `pt` and `n` (the points in file units, in memory of yours;
`s` = 0 for straight lines), `coord_bits`, `length_m`, and `time_s` if it is known. Such a
route is drawn and followed like a searched one, with progress, "left the route" and
arrival. It has no roads and no junctions, so there is no manoeuvre (`MM_NAV_NONE`) and
no road name. `mm_route_release` only clears it. `minimap_route.h` has the details.

```c
static mm_route_pt pts[N];                         /* yours, valid while the route is used */
uint32_t wx, wy;
for (i = 0; i < n; i++) {                          /* lon/lat -> file units */
    mm_lonlat_to_world(lon[i], lat[i], &wx, &wy);
    pts[i].x = (int32_t)(wx >> (32 - map.h.coord_bits));
    pts[i].y = (int32_t)(wy >> (32 - map.h.coord_bits));
    pts[i].s = 0;
}
mm_route own;
memset(&own, 0, sizeof own);
own.pt = pts; own.n = n; own.coord_bits = map.h.coord_bits;
own.length_m = track_length_m;                     /* metres; time_s stays 0 if not known */
mm_nav_route_start(&nav, &own);
```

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

### The next manoeuvre

Every call of `mm_nav_route_follow` also reports the next manoeuvre ahead of the vehicle,
`p.next`: what to do, how far ahead, and the road after it. The driver gives a type and
numbers, no words: the text, its language, and how far ahead a manoeuvre is announced are
the application's.

```c
const mm_nav_manoeuvre *m = &p.next;
char name[MM_NAME_MAX] = "";
if (m->name >= 0) mm_name(maps[m->map], (uint32_t)m->name, name, sizeof name);
switch (m->type) {
case MM_NAV_TURN:       /* "in <m->dist_m> m turn <left if m->side < 0, else right> onto <name>" */ break;
case MM_NAV_ROUNDABOUT: /* "at the roundabout take exit <m->exit>" */ break;
...
}
```

| `type` | Meaning | Also set |
|---|---|---|
| `MM_NAV_TURN_SLIGHT`, `MM_NAV_TURN`, `MM_NAV_TURN_SHARP` | the route turns at a junction: by 25 to 45, 45 to 120, 120 or more degrees | `side`, `angle` |
| `MM_NAV_KEEP` | a fork: the route goes nearly straight on, and so does another road beside it. Reported where the road changes its name or class there, and on ramps | `side`, `angle` |
| `MM_NAV_EXIT` | leave the motorway or trunk road by a ramp | `side`, `angle` |
| `MM_NAV_JOIN` | the ramp ends on a motorway or trunk road | |
| `MM_NAV_ROUNDABOUT` | enter the roundabout and leave it at exit number `exit` (0: the goal lies on it) | `exit` |
| `MM_NAV_ROUNDABOUT_EXIT` | on the roundabout: leave at exit `exit`, counted from the vehicle (1 = the next) | `exit` |
| `MM_NAV_NAME` | no turn: the road goes on under another name | |
| `MM_NAV_ARRIVE` | the goal; nothing else is ahead | |

`dist_m` is the way to the manoeuvre along the route, `index` its route point, `name` and
`map` the road after it (after a roundabout: the road of the exit; -1 = it has no name, as
most ramps), `side` -1 for left and 1 for right, `angle` the change of the route's
direction in degrees, to the right positive.

- A manoeuvre is where the route does something at a junction that the road does not make
  plain. There is none where the route follows a road that bends, nor at a junction that
  it crosses straight on (less than 25 degrees) on its own road.
- Only the next one is reported. There is no list of all manoeuvres of a route; it follows
  from `route.road` and `MM_ROUTE_JUNCTION` for whoever wants one.
- The route's direction before and after a junction is taken over 10 m of route
  (`MM_NAV_TURN_LOOK_M`). Turns to the same side at junctions up to 40 m apart
  (`MM_NAV_TURN_MERGE_M`) are one turn: a corner that the map draws in two steps, a
  left turn across a road with two carriageways.
- The angles are options: `mm_nav_opts.turn_deg` (25), `slight_deg` (45), `sharp_deg`
  (120). `mm_nav_opts.skip` leaves types out, bit n for type n: with
  `1 << MM_NAV_NAME` the next turn is reported, not a change of name before it. In a city
  names change more often than the route turns (Hamburg, 53 routes, 766 km, per 10 km:
  7.8 changes of name, 3.6 turns, 1.5 forks, 1.0 slight turns, 0.6 exits, 0.2
  roundabouts), and `p.road` gives the name of the road the vehicle is on at any time.
- The side of a fork or an exit is the side away from the other road, which the route
  search noted (`MM_ROUTE_JUNCTION_LEFT`, `_RIGHT`).
- Roundabouts need a map with road attributes; on a map without them a roundabout is a
  row of turns and forks. Exits are counted with every road that leaves the roundabout.
- A junction is what the route search saw as one: far from start and goal (1.5 km for
  residential roads) it looks at larger roads only. Where a main road bends there and a
  minor road goes straight on, nothing is reported; near start and goal the same place
  is a turn.
- The manoeuvre is looked for once and kept in the state until the vehicle has passed it:
  the search walks the route from the vehicle to the manoeuvre, once per manoeuvre, not
  per fix. Following a 90 km route costs 0.78 µs per fix on the PC with it, 0.75 without.

### Closed and slow roads from a traffic message

The route search takes closed and slow roads as road segments of this map (see "Closed and
slow roads" above). A traffic message has them as a line of positions, drawn on another
map. `mm_nav_match_line` turns one into the other:

```c
double line[] = { 9.9700, 53.5690,  9.9745, 53.5705,  9.9790, 53.5718 };   /* lon, lat, ... */
static mm_route_edge edge[500];
static mm_route_event event[50];
mm_nav_match_opts mo = {0};
mo.min_part = 0.0f;                              /* a closure; 0.5 for a slow stretch */
mm_nav_match res;
int e = mm_nav_match_line(maps, n, line, 3, &mo, &cache, edge + n_edge, 500 - n_edge, &event[n_event], &res);
if (e == MM_OK && res.n && res.matched_m > 0.8f * res.line_m) {
    event[n_event].first = n_edge;               /* the box and the count are filled in */
    event[n_event].speed_pct = 0;
    n_edge += event[n_event++].n;
}
```

- The line is in the direction of travel that the message is about. The segments come back
  in that direction only. For a message about both directions, match the line once more
  with its positions in reverse order: on a road with two carriageways that finds the
  other one, which a flag on the same segments would not.
- The line is followed from segment to segment. The next segment is looked for at a few
  places ahead; it must begin where the last one ended, its far end must lie on the line,
  and the line must go on along a road that begins there. Roads a little beside the line
  are tried as well. So a road that only leaves a junction the same way is not taken, nor
  the other carriageway, nor a road that crosses.
- `min_part`: how much of its first and last segment the line must cover for them to
  count. A closure closes its road from junction to junction whatever part of it the line
  covers; a slow stretch that covers a tenth of a long segment should not slow all of it.
- `classes` limits the search to road classes, if the message says what kind of road it
  is about: the cheapest way to keep a line on a motorway off its ramps.
- `res` tells how good the match is: the length of the line, how much of it runs along the
  segments found, and the gaps, where two segments in a row do not join. A line that
  mostly misses the roads of this map is better left out.

How well it works, with lines made from the map itself (60 fastest paths across Hamburg,
576 km, 3,734 segments): 99.7 % of the segments found and 0.13 % found that are not the
line's, the same with most points of the line taken out; these are places where two road
pieces join the same two points along the same way. With the line 3 m beside its roads
99.4 % and 0.35 %, with 6 m 95.9 % and 2.7 %: two roads that leave a junction a few metres
apart cannot be told apart by a line that far off. No segment against the line's direction
in any of these. About 30 µs per segment on the PC (five `mm_snap` calls on average).

### Closed and slow roads on the route ahead

A route is older than the next traffic message. `mm_nav_route_ahead` looks along the route
that is being followed, from the vehicle on, for the roads of the list:

```c
mm_nav_ahead ahead;
mm_nav_route_ahead(&state, &route, event, n_event, edge, n_edge, NULL, &ahead);
if (ahead.closed_m >= 0 || ahead.delay_s > 120) {
    /* a closed road ahead, or two minutes of delay: search again from the vehicle, with
     * the list (mm_route_opts.event, edge) and the position on its road (.start) */
}
```

- `closed_m` and `slow_m`: how far along the route the first closed and the first slow
  road lie ahead (0 = the vehicle is on it, negative = none), with their events;
  `slow_len_m` and `delay_s`: how much of the route ahead lies on slow roads and what time
  that adds, from the road classes the route carries and the speeds per class (the last
  parameter, `NULL` = the defaults of the route search).
- What to do is the application's. A new search with the list comes back with another way
  if there is a faster one; if it comes back with the same road through the slow stretch,
  there is none, and `route.delay_s` says what it costs.
- It works on the route alone (points and roads), without map or cache: a segment of the
  list is on the route where the route passes its two connection points one after the
  other over its length. Call it when the list has changed and every few seconds; it
  walks the route once.
- Not seen: an event on the road the route starts on or ends on, between the start (the
  goal) and the next junction. The route search knows these.
- `route.left_s` of `mm_nav_route_follow` does not contain a delay that became known after
  the route was searched: add `delay_s`.

## Lower-level access

For your own renderer or your own navigation logic:
`mm_tile_find()`, `mm_tile_decode()` / `mm_tile_visit()` (callbacks per piece and line/arc element),
`mm_tile_graph()` (the road graph of a tile: connection points and lengths, cached compactly),
`mm_tile_extent()`, `mm_name()`, `mm_arc_flatten()`, `mm_element_length()`, `mm_lonlat_to_world()`.
`mm_name()` returns the length of the name, `MM_E_LIMIT` if the buffer is too small for it and
`MM_E_FORMAT` if there is no name of that index. `mm_render_stats` (last argument but one of
the render calls) counts tiles, pieces, lines, labels and tile decodes of a frame.

Every road piece that a tile callback gets (`mm_piece`) has its class, name index, one-way
flag and `attr`, a set of `MM_ATTR_ROUNDABOUT` (part of a roundabout), `MM_ATTR_NO_THROUGH`
(not open to through traffic of cars: closed to them, private, or only for those with a goal
there) and `MM_ATTR_TUNNEL`. They come from OpenStreetMap through the encoder and are in
maps with the header flag `MM_FLAG_ATTRIBUTES`; in a map without it `attr` is 0. `mm_snap`
and `mm_nav_snap` report them for the road they found (`mm_road_pt.attr`), and
`mm_tile_graph()` passes them to its `piece` callback, and a route carries them for every
road it runs on (`mm_route_road.attr`). The route search keeps out of roads without through
traffic (see Route search). To the search a roundabout is a one-way road; on a route it is
the stretch whose junctions are counted as exits (see The next manoeuvre). The tunnel
attribute is passed on and not used by the driver. A driver before version
2026-11-30.8 refuses a map with attributes (`MM_E_FLAGS`).

## Resources

| Item | Size |
|---|---|
| `mm_map` per open file | 1,872 bytes (1,852 on 32-bit CPUs) |
| `mm_render_mem` (labels, house-number grid) | 1,540 bytes |
| Stack, deepest paths, 32-bit CPU (ESP32-C6 build, sum of the frames; the port's callbacks come on top) | roads and street names 1.3 KiB plus the arc recursion (0.1 KiB per level, 13 levels at most); house numbers 2.6 KiB, and 3.1 KiB for a number far along one of the rare long road pieces when there is no cache |
| Code, ESP32-C6 build (`-Os`, riscv32-esp-elf-gcc 15.2, object files) | driver 30,600 bytes, route search 20,778, navigation 13,349; the linker drops functions that are not called |
| Code on other CPUs (gcc 15.2, object files; driver / route search / navigation) | Cortex-M4, Thumb-2, soft float, `-Os`: 24,715 / 16,643 / 10,591 bytes. x86-64, `-O2`: 45,329 / 31,602 / 22,368 bytes |
| `mm_cache` (without its buffer) | 64 bytes (52 on 32-bit CPUs); its tables are in the buffer: the lookup table (1.6 to 3.1 % of the buffer) and 28 bytes per tile held (32 on 64-bit CPUs) |
| Route search context (static, `mm_route_static_size()`) | 4.1 KiB (3.6 KiB on 32-bit CPUs); 0.26 KiB of it for the two zones of roads without through traffic (`MM_ROUTE_ZONE`, 32 points each) |
| `mm_snap` | no static memory. Stack on a 32-bit CPU (ESP32-C6 build): 0.7 KiB plus the arc recursion (0.1 KiB per level, 13 levels at most), plus 0.5 KiB without a cache |
| Navigation module (`minimap_nav.c`) | no static memory; code 13.0 KiB on the ESP32-C6 (6.2 KiB of it for following a route with its next manoeuvre, 4.4 KiB for `mm_nav_match_line`, 1.1 KiB for `mm_nav_route_ahead`; the linker drops what is not called); `mm_nav_match_opts` 16 bytes, `mm_nav_match` 12, `mm_nav_ahead` 20; `mm_nav_pos` 120 bytes, `mm_nav_fix` 32, `mm_nav_route` 88, `mm_nav_progress` 80, `mm_nav_opts` 44 bytes on a 32-bit CPU; stack 0.1 KiB on top of `mm_snap`, 0.6 KiB plus the arc recursion for following a route |
| Closed and slow roads | the caller's lists: 24 bytes per segment (`mm_route_edge`) and 24 per event (`mm_route_event`); nothing in the driver |
| A stored route (inside the cache buffer) | 12 bytes per point, 12 per road it runs on (a new one where name, class or attributes change), two bits per point for its junctions |
| Configuration | `MM_READ_BUF` (read window, 64), `MM_MAX_LABELS` (64, at most 255), `MM_NAME_MAX` (128), `MM_ADDR_POLY` (64), `MM_ADDR_TEXT` (24), `MM_NUMBER_GRID` (512), `MM_MAX_OVERHANG` (16) |

Sizes are from the PC (x86-64) unless a line says otherwise.

### Speed on the PC

Render time for a 900 × 700 view of central Hamburg: 11–21 ms including pixel drawing.

Panning zoomed out (zoom 9, 240 x 280 view, about 400 tiles per frame, 16 region files
open), 100 frames, the driver alone: 96 ms without a cache, 44 ms with a 200 KiB cache.

A route across Germany, Flensburg to Munich, with the 16 state maps open and a 200 KiB
cache (the emulator's line):

```
./sdl_demo *.mmap --cache-kb 200
route 9.32394,54.81588 -> 11.59481,48.17790: 925.7 km, 509 min, 140.4 ms, 3300 junctions (capacity 4778, 100 KiB), 2 attempt(s), 1629 points (19548 bytes kept in the cache)
```

### Measured on a device

A custom board with an ESP32-C6FH4 (160 MHz, no FPU, 512 kB of RAM, 4 MB of flash) and an
e-ink display; the map of Schleswig-Holstein (2.4 MB), a 184 x 74 view. Without a cache:
decoding 165,000 elements/s, 92–176 ms per frame. With 200 kB for the cache, 1–30 ms per
frame, and a route of 160 km in 0.76 s:

```
I (2242) minimap: map 'sh': 2496346 bytes, 2124 tiles, 30930 names, opened in 535 us
I (3482) minimap: bench z12 (22.5 m/px): first frame 28 ms, then 18 ms, 5 tiles, 372 lines
I (3522) minimap: bench z14 (5.6 m/px): first frame 17 ms, then 9 ms, 1 tiles, 132 lines
I (3562) minimap: bench z15 (2.8 m/px): first frame 13 ms, then 6 ms, 1 tiles, 62 lines
I (3592) minimap: bench z16 (1.4 m/px): first frame 3 ms, then 3 ms, 1 tiles, 10 lines
I (3622) minimap: bench z17 (0.7 m/px): first frame 3 ms, then 3 ms, 1 tiles, 6 lines
I (3652) minimap: bench z18 (0.4 m/px): first frame 2 ms, then 1 ms, 1 tiles, 0 lines
I (5762) minimap: bench decode all tiles: 302775 elements in 1804 ms (167810 elements/s)
route Flensburg to Lübeck
I (41562) minimap: route 9.43333,54.78330 -> 10.68474,53.86645: 160.1 km, 103 min | search 758 ms: 2129 of 2389 junctions (50 KiB borrowed from the cache), 1 attempt(s), 2014 expanded, 2504 tile visits, 223 tile decodes | 411 points
```

These device figures are from an earlier version of the driver: the tile cache as it is
now and the navigation have not been timed on a device.

## Build and test on the PC

The driver has no build files of its own. The test programs with the checks against the
Python reader are in [`../tools/validation`](../tools/validation), the emulator is in
[`../tools/emulator`](../tools/emulator); each has its own build file and README:

```sh
cd ../tools/validation && mkdir build && cd build && cmake .. && make
../build_check.sh hamburg.mmap                               # warnings, builds, code size, sanitizers
cd ../../emulator && mkdir build && cd build && cmake .. && make      # needs SDL2 + SDL2_ttf
./sdl_demo --route 9.935,53.55,10.03,53.585 hamburg.mmap
```

## What is built, and what is not

Built:

| Part | What it does |
|---|---|
| Driver | reads `.mmap` files from flash or memory; draws roads with street labels, place names and house numbers; searches addresses and places; finds the nearest road to a position, also by direction of travel (`mm_snap`) |
| Route search | fastest route at run time, kept in the tile cache, drawn over the map; can start on the road and in the direction the vehicle travels, with a cost for turning around |
| Route search | a route carries the roads it runs on (name, class, attributes) and its junctions, with the side of a fork's other road; keeps out of roads without through traffic except at start and goal |
| Navigation | puts each GPS fix on its road; follows a route: position on it, distance and time left, the next manoeuvre (turn, fork, motorway exit and join, roundabout with its exit number, change of name) with its distance, "left the route", arrival |
| Tools | dumps and renders maps, runs routes and fixes from the command line; four checks against Python references; a probe for comparing the driver before and after a change |
| Emulator | everything above on the PC, including a drive played from a file of fixes with the next manoeuvre in words and a new route when the route was left |

Used in an application: an Android navigation app has been built around the driver
(2026-11-30.14), with these six files unchanged and its map logic in C against the public
headers. It draws the map, searches addresses and places, finds routes, puts GPS fixes on
the road, follows the route with a new route when it was left, and shows and speaks the
next manoeuvre, with up to 16 map files open and one cache for everything. No major road
block appeared. What it does itself because the driver does not: it turns the finished
picture for a map with the direction of travel up, lists names by their beginning for its
search field, and leaves changes of name out of the manoeuvres (`mm_nav_opts.skip`).

Not built:

| Item | State |
|---|---|
| A list of all manoeuvres of a route, spoken or written instructions | not built on purpose: the driver reports the next manoeuvre as a type and numbers; text and language are the application's |
| Time left by road class | not started; the route knows the class of each of its roads, the time left is still in proportion to the distance |
| Road closures and traffic jams | in the route search: a list of closed and slow road segments, with a route also from, to and over a closed road where there is no other way, and with smaller roads around them far from start and goal (see "Closed and slow roads"); a traffic message's line of positions onto the road segments (`mm_nav_match_line`); closed and slow roads on the route ahead while it is followed, with the delay (`mm_nav_route_ahead`). Fetching and decoding traffic messages is the application's |
| Following the road from fix to fix without a route | measured with a prototype and not built, see below |
| The goal of a route on its road | not started; the goal is put on the nearest road by distance |
| Turn restrictions, speed limits | not in the map files |
| Using the tunnel attribute | in the map files and on every road of a route; the navigation does not use it (fixes are lost in tunnels) |
| Exit numbers and destinations of motorway ramps | not in the map files: an exit is "take the exit", without number or destination |
| Search by the beginning of a name or with spelling errors; streets without house numbers as a goal | not started: names must match exactly, and the address search knows the streets that have house numbers |
| Drawing the map turned (direction of travel up) | not started: the driver draws north up |
| Packaging for Arduino / PlatformIO / ESP-IDF | not started |

Known weak spots:

- Damaged map files are not fully guarded against. A file from the encoder is fine, and
  single damaged header bytes end with an error in all but one case: `max_overhang` is not
  bounded, and a large value keeps the route search busy for very long. In memory-mapped
  mode the driver trusts the file size in the header. `mm_check_crc()` finds damage after
  the header; call it after writing a map.
- For a start or goal on a loop road (a turning circle) the drawn route can go the long way
  round while its time is that of the short way.
- With slowly drifting position errors of about 10 m, a drive on its route is now and then
  reported as having left it (26 of 5,224 fixes in the test): the price of the 25 m limit.
- The time left on a route is in proportion to the distance left.
- A route that has to pass through roads without through traffic counts ten times their
  time for them. That is a weight, not a ban: the route accepts a detour of up to nine
  times the time of the stretch it stays off, and it still takes another such road as a
  short cut where that saves more. Which of these roads the place needs is not known to
  the search. With a small cache the price is dropped when the search with it does not fit
  the work memory (`MM_ROUTE_THROUGH_FREE`).
- The next manoeuvre:
  - Only the next one is reported, and a change of the road's name counts as one. In a city
    names change more often than the route turns, so the next turn is often behind one:
    `mm_nav_opts.skip` leaves name changes out.
  - A junction is what the route search saw. Further than 1.5 km from start and goal it
    does not look at minor roads: where a main road bends there and a minor road goes
    straight on, nothing is reported, while the same place near start or goal is a turn.
  - Slip roads of ordinary roads (not of motorways and trunk roads) are turns and forks by
    their angle: a right turn over a slip road is "keep right" or "turn slightly right".
  - A fork is reported only where the road's name or class changes or on a ramp. A motorway
    that splits and keeps its name on the route's branch is not announced.
  - A route that begins with a turn-around says so in `mm_route.uturn`, not as a manoeuvre.
  - On a map without road attributes a roundabout is a row of turns and forks.
  - The rules were checked against a reference and read for a few routes in Hamburg and
    Schleswig-Holstein; they have not been driven.
- A street that crosses the border between two map files is labelled once per file: the
  test that keeps a street from being labelled twice within 260 pixels compares name
  indexes, which count within one file. Along state borders about a third of the views
  that show labels of two files have such a pair.
- A goal that cannot be reached is expensive when much can be reached around it and the cache
  is small: the search tries up to eight times and fills its work memory each time (Hamburg,
  200 KiB cache: up to 0.8 s on the PC). Most such requests end after a few junctions.
  `mm_route_opts.max_attempts` bounds it.
- About 4 % of test routes between random points beside roads in Hamburg find no route (1 %
  in Bavaria): dead ends behind one-way roads and pieces of road that the map does not
  connect have not been told apart from a hierarchy that is still too narrow.
- A frame whose tiles do not all fit the cache decodes one tile more than it draws: the
  first tile without room is decoded once to learn its size. With a cache smaller than a
  single tile of the view that makes the frame dearer than one without a cache.

Not verified: timing and stack on the real ESP32-C6 for anything of the navigation, and for
the changes to rendering with several map files; recorded GPS tracks from real drives (all
navigation tests use simulated fixes; the Android app can record real ones, none are in the
checks yet); fix rates above 1 Hz; in the emulator the mouse, a
real window and real-time playback (its keys were pressed without a display, with `--keys`).
The checks ran on the maps of Hamburg, Schleswig-Holstein and Bavaria; house numbers and
rendering with all 16 state maps of Germany open. Roads without through traffic, what a
route carries and the next manoeuvre were checked on maps with road attributes of Hamburg,
Bremen, Saarland and Schleswig-Holstein.

Every fix is placed on its own. Following the road from fix to fix (stay on the current road
or one connected to it until the fix has left it by a set distance for a set time) was
measured with a prototype on simulated drives and is not built: it raised the share of fixes
on the driven road by 0.1 to 0.6 points only (for example 96.5 to 97.0 % at 10 m of noise)
and made the position jump 10 to 30 % less often. Most of the remaining misses are position
errors along the road at a turn, where the other road is connected and the rule cannot
exclude it. Following a known route settles those cases.

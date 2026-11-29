![header1](https://github.com/georgslabcom/minimap/blob/main/images/header1.png?raw=true)
![header2](https://github.com/georgslabcom/minimap/blob/main/images/header2.png?raw=true)

# minimap

**Compact OpenStreetMap road maps for microcontrollers.**

minimap turns OpenStreetMap extracts into small `.mmap` files, with roads stored as lines
and circular arcs plus street names. A dependency-free C driver reads and renders them
straight from flash on devices like the ESP32 and Cortex-M, finds routes and puts GPS fixes
on the road. Python tools handle encoding, viewing and inspection on the desktop.

```
 .osm.pbf ──► minimap_encode.py ──► hamburg.mmap ──► C driver on your device
                                         │
                                         └─────────► minimap_view.py / minimap_read.py
```

## Features

- **Small files.** All drivable streets of Hamburg (8,166 km) fit in ~600 KiB flash at 2 m
  accuracy without service roads.
- **Accurate.** Every decoded road stays within the chosen tolerance of the OSM source.
- **Made for MCUs.** The driver is C99, has no dependencies beyond libc and allocates no
  memory dynamically. It uses about 1.8 KiB RAM per open map and reads from SPI flash or
  memory-mapped storage. Straight road segments are projected and drawn with integers
  only, which keeps frames affordable on MCUs without an FPU.
- **Optional cache.** An optional RAM cache enables routing and speeds up render times: each
  tile is decoded once and then drawn from RAM, also with many region files open.
- **Infinite zoom levels** The driver supports unlimited zoom levels as map data is not pre-rendered
  but calculated on the fly. 
- **Rendering.** Lines arrive projected, clipped and in drawing order, with casings, street
  labels, place names and house numbers placed so they don't overlap. You only supply
  `line` and `text` callbacks.
- **Route search.** Fastest car route on the device. The search's work memory and the
  finished route both live in the tile cache, so one buffer is the whole RAM budget of
  drawing and routing. A route can start on the road the vehicle is on, in the direction
  it travels.
- **Navigation.** Finds the nearest road to a position, also by direction of travel, so a
  GPS fix lands on the right carriageway. Follows a route: position on it, distance and
  time left, arrival, and "the route was left", after which a new route starts from where
  the vehicle is. An optional module; the driver and the route search work without it.
- **Region files.** Neighbouring regions share one grid, so roads and routes join exactly
  at borders. Load several files at once.
- **Optional extras.** One-way bits, searchable house numbers and postcodes, and city,
  town and village names.

## Repository layout

| Path | Contents |
|---|---|
| [`python/`](python) | encoder, reader, desktop viewer, Germany download script |
| [`python/FORMAT.md`](python/FORMAT.md) | byte-level file format specification |
| [`c/`](c) | C driver (`minimap.h`, `minimap.c`), optional route search (`minimap_route.h`, `minimap_route.c`) and navigation (`minimap_nav.h`, `minimap_nav.c`) |
| [`c/tools/`](c/tools) | PC tools and the checks against the Python reader |
| [`c/examples/`](c/examples) | SDL emulator, with a demo drive |

## Quick start

### 1. Make a map

```sh
pip install osmium numpy shapely

cd python
curl -O https://download.geofabrik.de/europe/germany/hamburg-latest.osm.pbf
curl -O https://download.geofabrik.de/europe/germany/hamburg.poly

python3 minimap_encode.py hamburg-latest.osm.pbf hamburg.mmap \
        --region-id hamburg --poly hamburg.poly --routing --places
```

### 2. Look at it

```sh
python3 minimap_view.py hamburg.mmap                 # needs tkinter
python3 minimap_read.py info hamburg.mmap
python3 minimap_read.py search hamburg.mmap --street "Elbchaussee"
```

### 3. Build the C driver and tools

```sh
cd c
mkdir build && cd build
cmake .. && make
./mm_render_ppm out.ppm labels.txt 9.99 53.55 16 ../../python/hamburg.mmap
./sdl_demo ../../python/hamburg.mmap                 # if SDL2 + SDL2_ttf are installed
./sdl_demo --route 9.935,53.55,10.03,53.585 ../../python/hamburg.mmap
echo "9.935 53.55 10.03 53.585" | ./mm_route_test 200 ../../python/hamburg.mmap   # a route, 200 KiB cache
echo "9.9935 53.5525 10 0" | ./mm_nav_test 200 ../../python/hamburg.mmap          # a GPS fix: lon lat speed course
```

### 4. Use it on a device

```c
#include "minimap.h"

mm_io io = { my_flash_read, NULL, NULL };
static mm_map map;
mm_open(&map, &io);

mm_draw draw = { my_line, my_text, NULL, 1, 6, 10 };
mm_map *maps[] = { &map };
mm_view view = { 9.99, 53.55, 16.0f, 320, 480, -1 };   /* lon, lat, zoom, w, h */
static mm_render_mem mem;
mm_render(maps, 1, &view, &draw, &mem, NULL);
```

With a tile cache, a route and a GPS fix on its road:

```c
#include "minimap_route.h"
#include "minimap_nav.h"

static uint8_t cache_buf[200 * 1024];
static mm_cache cache;
mm_cache_init(&cache, cache_buf, sizeof cache_buf);
mm_render_cached(maps, 1, &view, &draw, &mem, NULL, &cache);

mm_route route;                                       /* its points live in the cache buffer */
if (mm_route_find(maps, 1, lon0, lat0, lon1, lat1, NULL, &cache, &route) == MM_OK)
    mm_route_draw(&route, &view, &draw);

mm_nav_fix fix = { lon, lat, speed_ms, course_deg, unix_ms };
mm_nav_pos pos;                                       /* the fix on its road */
mm_nav_snap(maps, 1, &fix, NULL, &cache, &pos);
```

The [C README](c/README.md) covers the ports, the tile cache, routing, navigation and
configuration.

## Documentation

- [Python tools](python/README.md): encoding options, viewer, reader CLI and library
- [C driver](c/README.md): building, integration, tile cache, route search, navigation,
  PC tools, emulator and checks
- [File format](python/FORMAT.md): full specification for writing your own reader

## Performance

| Measurement | Result |
|---|---|
| Driver code size, without the C library | 37 KiB on Cortex-M4 (Thumb-2, `-Os`), 47 KiB on RISC-V (RV32IMAC, `-Os`), 68 KiB on x86-64 (`-O2`); about 28 % of it is the optional route search and 10 % the optional navigation |
| RAM per open map | 1,848 bytes on a 32-bit CPU |
| Label memory (street and place labels, house-number grid) | about 1.5 KiB |
| Tile cache bookkeeping (optional, without its buffer) | 2.9 KiB on a 32-bit CPU with the default of 96 tiles |
| A stored route (inside the tile cache buffer) | 12 bytes per point, about 2–5 points per km |
| Render, 900 × 700 view of central Hamburg, PC | 11–21 ms incl. pixel drawing |
| Render, 184 × 74 view on ESP32-C6 (160 MHz, no FPU, no cache) | 92–176 ms per frame |
| Render, 184 × 74 view on ESP32-C6 (160 MHz, no FPU, 200kB cache) | 1–30 ms per frame |
| Required flash space (Germany, no service roads) | 67 MB |

## Verification

The driver is checked against the Python reader on the same files: every tile, road piece
and name, the house numbers, route times against the best possible time, and GPS fixes on
roads and on routes with simulated drives. These checks are in [`c/tools/`](c/tools) and
described in the [C README](c/README.md).

Routing tested from "Flensburg to Munich" which results in ~925 km of planned routing passed with 200 kB of assigned cache.
```
./sdl_demo *.mmap --cache-kb 200
route 9.32394,54.81588 -> 11.59481,48.17790: 925.7 km, 509 min, 140.4 ms, 3300 junctions (capacity 4778, 100 KiB), 2 attempt(s), 1629 points (19548 bytes kept in the cache)
```

minimap was tested against a custom ESP32-C6 board (ESP32-C6FH4: 512kB RAM, 4MB integrated flash) with an attached eInk display. minimap was given 200kB of RAM using the region "DE-SH" with a file size of 2.4MB for the demo.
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

## Status and roadmap

The file format is at version 1 and will stay there until the project is finished.
Optional parts are announced by header flags.

Not supported yet:

- Turn restrictions, speed limits and access rules in route search
- Turn-by-turn instructions
- Road closures and traffic jams
- Packages for Arduino, PlatformIO and ESP-IDF

The navigation has been tested with simulated GPS fixes so far; recorded drives are still
to come.

## Map data

Maps are built from [OpenStreetMap](https://www.openstreetmap.org) data,
© OpenStreetMap contributors, available under the
[Open Database License](https://www.openstreetmap.org/copyright). Files you build and
share must carry that attribution.

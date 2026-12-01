![header1](https://github.com/georgslabcom/minimap/blob/main/images/header1.png?raw=true)
![header2](https://github.com/georgslabcom/minimap/blob/main/images/header2.png?raw=true)

# minimap

**Compact OpenStreetMap road maps for microcontrollers.**

minimap turns OpenStreetMap extracts into small `.mmap` files. A dependency-free C driver
draws them straight from flash on devices like the ESP32 and Cortex-M, finds routes and
navigates along them. Python tools encode and view the maps on the desktop.

```
 .osm.pbf ──► minimap_encode.py ──► hamburg.mmap ──► C driver on your device
                                         │
                                         └─────────► minimap_view.py / minimap_read.py
```

## Features

- **Small maps.** All drivable streets of Hamburg fit in about 600 KiB, all of Germany in
  67 MB.
- **Made for microcontrollers.** C99, no dependencies beyond libc, no dynamic memory. Maps
  are read from SPI flash or memory-mapped storage; no FPU is needed.
- **Map drawing.** Any zoom level, with street labels, place names and house numbers. You
  supply two callbacks: draw a line, draw a text.
- **Route search.** The fastest car route, computed on the device.
- **Navigation.** Puts GPS fixes on the road, follows a route with distance and time left,
  reports the next turn, exit or roundabout, and notices when the route was left.
- **Search.** Streets, house numbers, postcodes and place names.
- **Region files.** Neighbouring regions join exactly at their borders; load several at
  once.

Route search and navigation are optional modules; the driver works without them.

## Key figures

| | |
|---|---|
| Map size | Hamburg (8,166 km of roads, 2 m accuracy): about 600 KiB. Germany: 67 MB. Both without service roads |
| Code size | 43 KiB on Cortex-M4, 54 KiB on RISC-V; almost half of it is the optional route search and navigation |
| RAM | about 3.3 KiB for one open map with its labels. An optional tile cache of any size speeds up drawing and is needed for routes (200 KiB in the examples) |
| Frame time on an ESP32-C6 (160 MHz, no FPU), 184 × 74 view | 92–176 ms without a cache, 1–30 ms with a 200 kB cache |
| Route search | 160 km in 0.76 s on the ESP32-C6; Flensburg to Munich (925 km) works with a 200 KiB cache |

More figures and how they were measured: [C driver, Resources](c/README.md#resources).

## Quick start

Make a map:

```sh
pip install osmium numpy shapely

cd python
curl -O https://download.geofabrik.de/europe/germany/hamburg-latest.osm.pbf
curl -O https://download.geofabrik.de/europe/germany/hamburg.poly

python3 minimap_encode.py hamburg-latest.osm.pbf hamburg.mmap \
        --region-id hamburg --poly hamburg.poly --routing --places
```

Look at it on the desktop:

```sh
python3 minimap_view.py hamburg.mmap                 # needs tkinter
```

Try the C driver in the emulator (needs SDL2 and SDL2_ttf):

```sh
cd tools/emulator
mkdir build && cd build
cmake .. && make
./sdl_demo --route 9.935,53.55,10.03,53.585 ../../../python/hamburg.mmap
```

Use it on a device:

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

The tile cache, route search and navigation are described in the [C README](c/README.md).

## Documentation

| Path | Contents |
|---|---|
| [`python/`](python/README.md) | encoder, reader and desktop viewer |
| [`python/FORMAT.md`](python/FORMAT.md) | the file format, byte by byte |
| [`c/`](c/README.md) | the C driver: integration, tile cache, route search, navigation |
| [`tools/emulator/`](tools/emulator/README.md) | the map in a window on the PC |
| [`tools/validation/`](tools/validation/README.md) | test programs and the checks of the driver against the Python reader |

## Status

The file format is at version 1 and will stay there until the project is finished. The
driver has run on a custom ESP32-C6 board with an e-ink display; the navigation has been
tested with simulated GPS fixes so far.

Not supported yet:

- Turn restrictions and speed limits in route search
- Exit numbers and destinations of motorway ramps
- Road closures and traffic jams
- Packages for Arduino, PlatformIO and ESP-IDF

## Map data

Maps are built from [OpenStreetMap](https://www.openstreetmap.org) data,
© OpenStreetMap contributors, available under the
[Open Database License](https://www.openstreetmap.org/copyright). Files you build and
share must carry that attribution.

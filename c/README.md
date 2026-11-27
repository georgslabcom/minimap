# minimap – C driver

Portable C99 driver that reads and renders `.mmap` road maps (create them with the
[Python tools](../python)). No dependencies beyond the C library, no dynamic memory, built
for MCUs with an FPU (ESP32, Cortex-M4F/M7) and runs on the PC too.

| File | Purpose |
|---|---|
| `minimap.h`, `minimap.c` | the driver: open, decode, render, labels, tile cache |
| `minimap_route.c` | optional route search |
| `tools/` | PC test tools |
| `examples/sdl_demo.c` | desktop emulator (SDL2) |

## Build on the PC

```sh
mkdir build && cd build
cmake ..
make
```

This builds the static library `libminimap` and the tools `mm_dump`, `mm_render_ppm` and
`mm_route_test`. If SDL2 and SDL2_ttf are found (via pkg-config), `sdl_demo` is built too
(Debian/Ubuntu: `sudo apt install libsdl2-dev libsdl2-ttf-dev pkg-config`).

## Use on a device

Add `minimap.c` (and `minimap_route.c` if you need routing) to your firmware build and
include `minimap.h`. You provide two small ports and call the renderer.

**1. Storage: open the map**

```c
static int my_read(void *user, uint32_t offset, void *buf, uint32_t len)
{
    return spi_flash_read(MAP_FLASH_BASE + offset, buf, len);   /* 0 = ok */
}

mm_io io = { my_read, NULL, NULL };   /* or { NULL, NULL, ptr } for memory-mapped flash */
static mm_map map;
int err = mm_open(&map, &io);        /* 0 = ok; mm_check_crc(&map) to verify */
```

**2. Display: draw lines and labels**

```c
static void my_line(void *user, int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                    const mm_style *st)
{
    lcd_draw_line(x0, y0, x1, y1, colour_for(st->cls, st->pass), st->width);
}
static void my_text(void *user, const char *utf8, int16_t x, int16_t y, float angle,
                    const mm_style *st)
{
    lcd_draw_text_rotated(utf8, x, y, angle);   /* centred, degrees counter-clockwise */
}

mm_draw draw = { my_line, my_text /* or NULL */, NULL, 1 /* casing */, 6, 10 /* font w,h */ };
```

Lines arrive projected, clipped to the screen and in drawing order.

**3. Render**

```c
mm_map *maps[] = { &map };                             /* list all region files */
mm_view view = { 9.99, 53.55, 16.0f, 320, 480, -1 };  /* lon, lat, zoom, w, h, auto classes */
static mm_render_mem mem;                              /* label memory, or NULL for none */
mm_render(maps, 1, &view, &draw, &mem, NULL);
```

### Optional: tile cache

A RAM buffer makes redraws and panning much faster. Any size works; too small is only slower.

```c
static uint8_t cache_buf[200 * 1024];
static mm_cache cache;
mm_cache_init(&cache, cache_buf, sizeof cache_buf);
mm_render_cached(maps, 1, &view, &draw, &mem, NULL, &cache);
```

Call `mm_cache_clear(&cache)` after closing or replacing a map.

### Optional: route search

Needs `minimap_route.c`, a map encoded with `--routing`, and a tile cache (the search
borrows its work memory from it).

```c
static mm_route_pt pts[1024];
mm_route route = { .pt = pts, .cap = 1024 };
int e = mm_route_find(maps, 1, lon0, lat0, lon1, lat1, NULL, &cache, NULL, 0, &route);
/* route.length_m, route.time_s */
mm_render_cached(maps, 1, &view, &draw, &mem, NULL, &cache);
mm_route_draw(&route, &view, &draw);   /* drawn with st->cls == MM_ROUTE_CLASS */
```

### Place names

Maps encoded with `--places` get city, town and village names through the same `text`
callback, with `st->cls = MM_PLACE_CLASS + MM_PLACE_CITY/TOWN/VILLAGE` so you can pick a
font. Set `draw.no_labels = MM_NO_STREET_LABELS` to show places only.

### Configuration

Compile-time limits in `minimap.h`: `MM_READ_BUF`, `MM_MAX_LABELS`, `MM_NAME_MAX`,
`MM_CACHE_TILES`. All functions return `MM_OK` (0) or a negative `mm_err` code.

## PC tools

```sh
./mm_dump hamburg.mmap > dump.txt                              # every tile and name as text
./mm_render_ppm out.ppm labels.txt 9.99 53.55 16 hamburg.mmap  # 900×700 image at lon lat zoom
echo "9.935 53.55 10.03 53.585" | ./mm_route_test 200 hamburg.mmap   # route, 200 KiB cache

./sdl_demo hamburg.mmap
./sdl_demo --at 9.9935,53.5525,16.3 hamburg.mmap
./sdl_demo --route 9.935,53.55,10.03,53.585 hamburg.mmap
```

`sdl_demo` uses the driver as a device would and shows its RAM use and timings. Drag and
scroll to move, left click sets the route start, right click the goal, `r` clears the
route, `l` cycles labels, `q` quits.
Run it without arguments to see all options (`--size`, `--cache-kb`, `--font`, …).

## Test against the Python reader

```sh
MINIMAP_PY=../../python MM_DUMP=./mm_dump python3 ../tools/compare_c.py hamburg.mmap
```

Run from `build/`. It reports any mismatch in tiles, pieces, elements or names.

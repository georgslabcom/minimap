# minimap emulator

`sdl_demo` shows a map in a window on the PC and uses the [C driver](../../c) the way a
device does. Everything it needs is in this folder; nothing of it is needed on a device.

| File | What it is |
|---|---|
| `sdl_demo.c` | the emulator; its head lists every option and what the status bar shows |
| `drive_hamburg.txt` | a demo drive for `--fixes`, simulated fixes on the Hamburg map |
| `CMakeLists.txt` | builds `sdl_demo` with the driver in `../../c`; needs SDL2 and SDL2_ttf; option `MINIMAP_NAV` (default on) |

## Build

```sh
mkdir build && cd build && cmake .. && make      # in this folder
./sdl_demo --at 9.9935,53.5525,16.3 hamburg.mmap
./sdl_demo --route 9.935,53.55,10.03,53.585 hamburg.mmap
./sdl_demo --at 9.9935,53.5525,17.5 --fix 9.9935,53.5525,0,10 hamburg.mmap
./sdl_demo --fixes ../drive_hamburg.txt --to 9.963328,53.546144 --play-speed 10 hamburg.mmap
cmake -DMINIMAP_NAV=OFF .. && make         # without the navigation module: no fixes, no drives
```

By hand it needs `-std=gnu99` (`M_PI`); CMake builds it as is.

## Use

`sdl_demo` uses the driver exactly like the device (memory-mapped map, one static 200 KiB
cache that also holds the route, a static label buffer). Route results are also printed to
the terminal. The font is searched in the usual places and with `fc-match`; `--font
file.ttf` overrides. Without `--at lon,lat,zoom` the view starts where the first map has
most of its data.

The bar at the top:

- **Line 1, RAM:** the driver's static state with the sizes of this PC build (a 32-bit device
  needs less, see Resources in the [driver's README](../../c/README.md)).
- **Line 2, cache:** the cache buffer: bytes held by tiles and their number, bytes lent to
  the route, bytes free. Then how the last frame got its tiles, from `mm_render_stats`:
  through the cache or, when it is too small for the frame, in part through it (tile
  decodes, tile visits served from RAM), or without a cache, with the number of tile
  decodes.
- **Line 3, the last frame:** the time of `mm_render_cached`, split into the driver's part
  and the time spent in the emulator's own drawing callbacks (SDL and the font renderer,
  usually most of it), and what was drawn. All times are of the PC: they compare frames
  with each other, not with a device.
- **Line 4:** the route and its search. **Lines 5 and 6** (navigation module): the GPS fix
  with the road it was put on (name, class, one-way, and roundabout, no through traffic or
  tunnel if the map has these attributes), and the drive.
- **Line 7** (navigation module): the road the drive is on and its next manoeuvre, for
  example "in 350 m turn left, onto Mittelweg" or "in 1.2 km at the roundabout take exit
  2". The driver reports a type, a side, an exit number, a distance and the index of the
  road's name (`mm_nav_progress.next`); the emulator makes the English text, as an
  application would make it in its own language. Needs a map with road attributes for
  roundabouts.

Each line fits a window 1000 pixels wide.

- **Map:** drag = pan, wheel = zoom. Key `l` switches between all labels, places only,
  streets only and none; `n` house numbers; `c` casing. Place names use larger, bold fonts
  with a white halo.
- **Route:** left click = start, right click = goal (keys `s`, `g`, `r` = clear), or
  `--route lon,lat,lon,lat`.
- **Other devices:** `--cache-kb n` (tile cache, default 200; it also holds the route),
  `--route-kb n` (most work memory the route search may borrow from it, default three
  quarters), `--route-levels near,mid,far` (hierarchy in km, default 1.5,6,20),
  `--route-weight w` (default 1.5, 1 = best route), `--route-attempts n` (most searches
  for one request, default 8), `--route-restricted` (roads without through traffic are
  driven like any other; by default only to leave the start's place and to reach the
  goal. The route line says "through restricted roads" when there was no way without).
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
  and whether the drive is on the route, the seventh the road it is on and the next
  manoeuvre, and when the route was left a new one is searched from the fix. Of a route that is followed only the part ahead of the vehicle is drawn
  (from the route point behind it, so up to one element of the route stays behind the
  marker): the emulator hands `mm_route_draw` the same points with a later start. `--play n` takes the first n fixes at once, for `--snapshot`.
- **Ready drive:** `drive_hamburg.txt` on the Hamburg map: the vehicle follows its
  route, misses a turn, gets a new route and arrives (the command is in the file's first
  lines). Other drives that leave their route can be written with `nav_check.py` of
  [`../validation`](../validation) (`NAV_DRIVE_FILE=drive.txt`); it prints the goal for
  `--to`.
- **Without a display:** `SDL_VIDEODRIVER=dummy ./sdl_demo --snapshot out.bmp ...` draws one
  frame, saves it and prints the lines of the bar. `--keys string` presses keys before
  that, one per frame, and prints the bar for every frame: the letters and signs above,
  `<` `>` `^` `_` for the arrow keys, `!` for Return. For example `--keys "cc"` draws the
  same view three times and shows what the second and third frame take from the cache.

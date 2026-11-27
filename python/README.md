# minimap

Compact road maps for microcontrollers: OpenStreetMap streets and names, stored as
lines and circular arcs, one file per region.

| File | Purpose |
|---|---|
| `minimap_encode.py` | OSM `.osm.pbf` → `.mmap` (needs `pip install osmium numpy shapely`) |
| `minimap_read.py` | reader library + CLI, Python standard library only |
| `minimap_view.py` | desktop viewer for `.mmap` files (tkinter, standard library only) |
| `minimap_common.py` | shared code (bit codes, Huffman, projection, arc maths) |
| `FORMAT.md` | byte-level specification for other implementations (e.g. C on an MCU) |

## Encode

```sh
# one region, clipped to its Geofabrik outline
python3 minimap_encode.py hamburg-latest.osm.pbf hamburg.mmap \
        --region-id hamburg --poly hamburg.poly

# options
--tol 2.0          max deviation from OSM in metres (default 2)
--grid 1.0         coordinate grid in metres (rounded down to a power of two)
--exclude service  drop classes (comma list); --classes sets the full list
--oneway           store a one-way bit per piece (+1.5 % size)
--routing          junction markers + one-way bits for route search (implies --oneway, +0.8 %)
--addresses        store house numbers with postcodes, searchable (format 1.1)
--addr-error 100   max position error of an interpolated house number along the road (m)
--addr-attach 100  max distance between a house and its street to join a range (m)
--places           store place names (OSM place=city, town, village)
--place-types city,town,village   which of these to store
--bbox minlon,minlat,maxlon,maxlat   region outline instead of --poly
--partition POLY|DIR ...  outlines of all neighbouring regions (own one included), e.g. the
                   folder with all .poly files: overlapping outlines (Geofabrik) are split so
                   that neighbouring files join exactly and store nothing twice. Use the same
                   set for every region, and extracts of the same day.
--coord-bits / --tile-level          fix the grid for a whole set of regions
```

For a set of neighbouring regions, use the outlines that come with the extracts
(Geofabrik publishes a `.poly` per region) and pass the same `--coord-bits` and
`--tile-level` to every file (for Germany, for example, `--coord-bits 25 --tile-level 13`).
Roads crossing a border are then cut at the same point in both files.

## View

```sh
python3 minimap_view.py hamburg.mmap                 # several region files at once are fine
python3 minimap_view.py hamburg.mmap --center 9.993,53.552 --zoom 16
```

Drag to pan, mouse wheel to zoom, click a road for its name, class, length, elements and
tile, or a house number for its address. The search bar finds streets (suggestions after
3 letters) and addresses (street + number + optional postcode) in all open files.
House numbers appear below about 1.3 m per pixel; brown ones are individual points.
Place names are drawn by size: cities from far out, towns closer in, villages closer still;
typing a place name in the search bar finds the place. Keys: `p` place names, `h` house numbers, `+`/`-` zoom, arrows pan, `Home` fit, `l` street names, `a` all classes at
every zoom, `e` show lines/arcs, `g` tile grid with tile sizes, `r` region boxes,
`o` open, `i` file info, `q` quit. Like a microcontroller, the viewer reads only the tiles
on screen, and only the major road classes when zoomed out.

tkinter comes with the python.org installers for Windows and macOS; on Debian/Ubuntu
install `python3-tk`.

## Read

```sh
python3 minimap_read.py info   hamburg.mmap
python3 minimap_read.py verify hamburg.mmap              # CRC + decode everything
python3 minimap_read.py geojson a.mmap b.mmap -o view.geojson --bbox 9.99,53.55,10.01,53.56
python3 minimap_read.py search hamburg.mmap sh.mmap --street "Elbchaussee" --number 186
```

```python
from minimap_read import MiniMap, MapSet
m = MiniMap("hamburg.mmap")
for p in m.pieces_in_bbox(9.99, 53.55, 10.01, 53.56, max_class=4):   # tertiary and above
    name, ref = m.name_and_ref(p.name_index)
    coords = p.lonlat(m, max_err_m=0.5)                              # [(lon, lat), ...]
```

## Results on Hamburg (OSM 2026-11-26, all drivable streets, 8,166 km)

| Variant | Size |
|---|---|
| all streets, 2 m tolerance | 551 KiB |
| without service roads | 247 KiB |
| with one-way bits | 559 KiB |
| split into two regions at 10° E | 262 + 290 KiB (+0.3 % in total) |

Every decoded piece was compared with the clipped OSM source: maximum deviation
1.98 m, mean 0.88 m, all 8,506 names correct. In the two-region split, all 263 roads
cut at the border meet at identical points in both files.

## Limits of version 1

* Roads connect exactly at their OSM junctions (FORMAT.md 4.1); route search uses
  distance only: no turn restrictions, speed limits, access rules or bridges/tunnels.
* No separate low-detail level: zoomed-out views read whole tiles, though they can
  stop after the major road classes.
* Encoding speed: about 30 s for Hamburg on 2 cores; a country takes correspondingly longer.

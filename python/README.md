# minimap

Compact road maps for microcontrollers: OpenStreetMap streets and names, stored as
lines and circular arcs, one file per region.

| File | Purpose |
|---|---|
| `minimap_convert.py` | a folder of `.osm.pbf` extracts with their `.poly` outlines → a folder of `.mmap` files; only the folder is needed |
| `minimap_encode.py` | the encoder: one OSM `.osm.pbf` → one `.mmap`, with every option (needs `pip install osmium numpy shapely`) |
| `minimap_read.py` | reader library + CLI, Python standard library only |
| `minimap_country.py` | sets the country of existing `.mmap` files without encoding them again |
| `minimap_view.py` | desktop viewer for `.mmap` files (tkinter, standard library only) |
| `minimap_common.py` | shared code (bit codes, Huffman, projection, arc maths) |
| `FORMAT.md` | byte-level specification for other implementations (e.g. C on an MCU) |

## Convert a folder

```sh
python3 minimap_convert.py germany/pbf                  # every region -> germany/mmap/
python3 minimap_convert.py germany/pbf hamburg bremen   # only these
python3 minimap_convert.py germany/pbf --list           # what a run would do
```

The folder holds the extracts and their outlines as Geofabrik names them
(`hamburg-latest.osm.pbf`, `hamburg.poly`); the outlines may also lie in `poly/` beside
it. The maps go to `mmap/` beside the folder (`-o` for another place). The script asks for
the country of the maps (`--country DE` or `--country none` for runs without a terminal).

It calls the encoder once per region with the settings of a set of maps that belong
together: one grid (`--coord-bits 25 --tile-level 13`), all outlines of the folder as
`--partition`, routing data, attributes, house numbers, places, no service roads.

| Option | |
|---|---|
| `-o FOLDER` | where the maps go |
| `--country CC` | the country, or `none`; without it the script asks |
| `--outlines FOLDER` | where the `.poly` files are, if not with the extracts or in `poly/` beside them |
| `--force` | convert also what is up to date |
| `--list` | show the regions and what a run would do |
| `--no-addresses`, `--no-places` | leave house numbers or place names out |
| `-v` | show the encoder's command and output |
| `-- ...` | what follows goes to the encoder as it is: `-- --tol 1 --exclude service,road` |

- A region is converted only if its map is missing or older than its extract or an outline.
  A map that is up to date but says another country gets the country set, in seconds.
  Changed options are not noticed: use `--force` then.
- One region after the other; a large one needs about ten times the size of its extract in
  RAM, and the script says so before it starts one that needs more than is free.
- A map is written beside its place, read back and moved there only when it is whole: a run
  that fails or is interrupted leaves the old maps as they were. Exit code 1 if a region
  failed.
- If the folder has outlines, a region without one fails. In a folder without any outline
  the maps are not clipped.

## Encode

```sh
# one region, clipped to its Geofabrik outline
python3 minimap_encode.py hamburg-latest.osm.pbf hamburg.mmap \
        --region-id hamburg --poly hamburg.poly

# options
--country DE       the country the region lies in (ISO 3166-1 alpha-2), stored in the file:
                   an application can pick by it the language to speak road names in
--tol 2.0          max deviation from OSM in metres (default 2)
--grid 1.0         coordinate grid in metres (rounded down to a power of two)
--exclude service  drop classes (comma list); --classes sets the full list
--oneway           store a one-way bit per piece (+1.5 % size)
--routing          junction markers + one-way bits for route search (implies --oneway, +0.8 %)
--no-attributes    leave out the attribute field of the road pieces (roundabout, no through
                   traffic, tunnel; +0.7 % on Hamburg): for C drivers before version 2026-11-30.8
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

A file that was encoded without `--country` gets it afterwards, in seconds and without the
`.osm.pbf`. The result is byte for byte what the encoder writes with the option:

```sh
python3 minimap_country.py DE germany/mmap/*.mmap           # in place
python3 minimap_country.py DE -o tagged germany/mmap/*.mmap # copies in tagged/, originals kept
python3 minimap_read.py info tagged/hamburg.mmap            # region 'hamburg', country DE, ...
```

A file with a wrong checksum or an unknown layout is left as it is (exit code 1).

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

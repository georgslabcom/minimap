# minimap – Python tools

Turn OpenStreetMap extracts into compact `.mmap` road maps, then view, inspect and search
them. The byte format is specified in [`FORMAT.md`](FORMAT.md); the C driver for
microcontrollers is in [`../c`](../c).

| File | Purpose |
|---|---|
| `minimap_encode.py` | `.osm.pbf` → `.mmap` encoder |
| `minimap_read.py` | reader library and command-line tool |
| `minimap_view.py` | desktop map viewer |
| `download_germany.sh` | download and encode all German states in one go |

## Requirements

- Python 3
- Encoder only: `pip install osmium numpy shapely`
- Viewer only: tkinter (included with the python.org installers; on Debian/Ubuntu
  `sudo apt install python3-tk`)

The reader needs nothing beyond the standard library.

## 1. Encode a map

Download a region from [Geofabrik](https://download.geofabrik.de), both the `.osm.pbf` and
its `.poly` outline, then:

```sh
python3 minimap_encode.py hamburg-latest.osm.pbf hamburg.mmap \
        --region-id hamburg --poly hamburg.poly
```

Common options:

| Option | Effect |
|---|---|
| `--bbox minlon,minlat,maxlon,maxlat` | clip to a box instead of `--poly` |
| `--tol 2.0` | max deviation from OSM in metres (default 2) |
| `--exclude service` | drop road classes (comma list) |
| `--routing` | add data for route search (includes `--oneway`) |
| `--addresses` | add searchable house numbers and postcodes |
| `--places` | add city, town and village names |
| `--coord-bits 25 --tile-level 13` | fix the grid; use the same values for neighbouring regions so roads meet exactly at borders |

`python3 minimap_encode.py -h` lists all options.

To encode every German state (or a few of them) with matching grids:

```sh
./download_germany.sh                  # all 16 states → ./germany/mmap/*.mmap
./download_germany.sh hamburg bremen   # only these
./download_germany.sh --list           # show available states
```

Re-running only downloads and encodes what has changed. Large states need several GB of
RAM and tens of minutes.

## 2. View a map

```sh
python3 minimap_view.py hamburg.mmap
python3 minimap_view.py hamburg.mmap sh.mmap --center 9.993,53.552 --zoom 16
```

Drag to pan, scroll to zoom, click a road for details. The search bar finds streets,
addresses and places. Keys: `+`/`-` zoom, arrows pan, `Home` fit, `l` street names,
`p` place names, `h` house numbers, `g` tile grid, `o` open, `i` file info, `q` quit.

## 3. Read and search

```sh
python3 minimap_read.py info    hamburg.mmap                 # summary
python3 minimap_read.py verify  hamburg.mmap                 # CRC check + full decode
python3 minimap_read.py geojson hamburg.mmap -o out.geojson --bbox 9.99,53.55,10.01,53.56
python3 minimap_read.py search  hamburg.mmap --street "Elbchaussee" --number 186
```

`search` takes several files and an optional `--postcode`; without `--number` it also
looks up place names.

From Python:

```python
from minimap_read import MiniMap

m = MiniMap("hamburg.mmap")
for p in m.pieces_in_bbox(9.99, 53.55, 10.01, 53.56, max_class=4):  # tertiary and above
    name, ref = m.name_and_ref(p.name_index)
    coords = p.lonlat(m)                                            # [(lon, lat), ...]
```

Use `MapSet([...files])` to query several region files together.

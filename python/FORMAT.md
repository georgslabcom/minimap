# minimap file format, version 1

A compact, read-only road map for microcontrollers and desktop tools: roads as lines and
circular arcs, street names, and optionally house numbers and place names.
One file holds one region (for example one Geofabrik extract). Files for neighbouring
regions share one global coordinate system and tile grid, so they can be stored, updated
or left out independently and still join exactly at their border.

Reference implementation: `minimap_encode.py` (writer, with `minimap_addr_enc.py` and
`minimap_places_enc.py`) and `minimap_read.py` (reader, Python standard library only).
File extension: `.mmap`. The format stays at version 1 until the project is finished;
the optional parts (sections 6 and 7) are announced by a header flag.

---

## 1. Conventions

| Item | Rule |
|---|---|
| Byte order | little-endian for all fixed-size integers |
| Bit order | bitstreams are MSB-first: the first bit is bit 7 of the first byte |
| `u8/u16/u32` | unsigned integers of 8/16/32 bits |
| `varint` | LEB128: 7 data bits per byte, low bits first, bit 7 = "more bytes follow" |
| `EG(k)` | exp-Golomb code of order k for an unsigned value v (below) |
| `SEG(k)` | `EG(k)` of `zigzag(v)` for a signed value v |
| `zigzag(v)` | `2v` if v >= 0, else `-2v-1` (0,-1,1,-2,2 → 0,1,2,3,4) |
| `bits(n)` | n raw bits, MSB first |

**Exp-Golomb, order k.** Let `w = v + 2^k` and `n` = number of bits of `w`.
Write `n-1-k` zero bits, then `w` in `n` bits.
Decoding: count zero bits `z` until a 1 is read; that 1 is the top bit of `w`; read
`z+k` more bits to complete `w`; `v = w - 2^k`.

All offsets marked *absolute* count from the start of the file.

---

## 2. Coordinates and tiles

Positions are integer **Web Mercator** coordinates in a square world of `2^B` units
(`B = coord_bits` from the header). X grows east, Y grows **south**:

```
X = (lon + 180) / 360 * 2^B
Y = (1 - asinh(tan(lat)) / pi) / 2 * 2^B
lon = X / 2^B * 360 - 180
lat = atan(sinh(pi * (1 - 2*Y / 2^B)))
```

One unit is `40075016.686 * cos(lat) / 2^B` metres (B = 25: 0.71 m at 53.5° N).
Web Mercator is conformal, so circular arcs on the ground stay circular arcs here.
GPS (WGS84) positions convert with the same formulas.

The **tile grid** is the standard web-map grid at zoom `T = tile_level`: tile `(tx, ty)`
covers `X in [tx·2^S, (tx+1)·2^S)`, `Y in [ty·2^S, (ty+1)·2^S)` with `S = B - T`, so
`tx = X >> S`, `ty = Y >> S`. Tile `(tx, ty)` at level T is the same area in every file.

---

## 3. File layout

```
offset 0                 header (64 bytes)
offset 64                region id: u8 length, UTF-8 bytes, zero padding to a multiple of 4
off_tile_index           road tile index                       (3.2)
off_names                name table, 4-byte aligned            (3.3)
off_tiles                road tile data                        (3.4)
off_extensions           optional: extension directory + sections (5, 6, 7)
file_size                end of file
```

### 3.1 Header (64 bytes)

| Offset | Type | Field | Meaning |
|---|---|---|---|
| 0 | char[4] | magic | `"MMAP"` |
| 4 | u8 | version | `1` |
| 5 | u8 | coord_bits | B: the world is `2^B` units wide |
| 6 | u8 | tile_level | T: tile grid zoom level |
| 7 | u8 | flags | see below |
| 8 | u32 | tile_x0 | first tile column of the index grid |
| 12 | u32 | tile_y0 | first tile row of the index grid |
| 16 | u16 | tiles_w | index grid width in tiles (W) |
| 18 | u16 | tiles_h | index grid height in tiles (H) |
| 20 | u8 | max_overhang | how many tiles a road piece may reach beyond its own tile |
| 21 | u8 | k_start | EG order: piece start deltas |
| 22 | u8 | k_count | EG order: element counts |
| 23 | u8 | k_delta | EG order: element end deltas |
| 24 | u8 | k_sag | EG order: free-arc sagittas |
| 25 | u8 | k_prefix | EG order: name prefix lengths |
| 26 | u8 | name_index_bits | width of a name index in bits (N) |
| 27 | u8 | reserved | 0 |
| 28 | u32 | off_tile_index | absolute |
| 32 | u32 | off_names | absolute |
| 36 | u32 | off_tiles | absolute |
| 40 | u32 | file_size | total size in bytes |
| 44 | u32 | n_names | number of labels in the name table |
| 48 | u32 | n_pieces | number of road pieces |
| 52 | u32 | data_timestamp | OSM data time, Unix seconds (0 = unknown) |
| 56 | u32 | crc32 | CRC-32 (zlib/IEEE) of bytes `[64, file_size)` |
| 60 | u32 | off_extensions | absolute offset of the extension directory, 0 = none |

**Flags.** Bits 0–3 change the road tile bitstream; a reader must reject a file with a
bit set here that it does not know. Bits 4–7 announce optional data that a reader may
ignore.

**Ranges.** A reader may rely on these and should refuse a file that breaks one, since a
single wrong byte in the header otherwise leads its arithmetic astray (the checksum does
not cover the header): `1 <= T <= B <= 31`; `tiles_w >= 1` and `tiles_h >= 1`;
`tile_x0 + tiles_w <= 2^T` and `tile_y0 + tiles_h <= 2^T`; `N <= 31`; the name table's
block offsets lie in the file and `n_blocks x block_size >= n_names` (3). Every point
stored in a tile (the start of a road piece, the end of an element, a place, a single house
number) lies at most `max_overhang` tiles from that tile and inside the world, and no
sagitta is larger than that reach: sums of the coded differences then never leave 31 bits.
In the sections: `pos_shift <= 31` and `pc_bits <= 16` (6.1), `type_bits <= 8` (7), a
house-number range has fewer than 65,536 numbers (6.2), and the tiles listed for a street
(6.4) lie in the grid. The C driver also refuses a `max_overhang` above 16
(its setting `MM_MAX_OVERHANG`): every lookup around a point reads
`(2 x max_overhang + 1)^2` tiles.

| Bit | Meaning |
|---|---|
| 0 | road pieces carry a one-way bit |
| 1 | elements carry a junction marker (route search, 4.1) |
| 2 | road pieces carry an attribute field (3.4) |
| 4 | `off_extensions` points to an extension directory (house numbers, places, …) |
| 5 | the road tile index has tile extents (3.2) |

### 3.2 Tile index

Only tiles that contain data are stored. A bitmap marks them; a rank table makes the
lookup O(1). The same structure is used for the road tiles and for every optional
section (6, 7), always over the header's grid (`tile_x0`, `tile_y0`, W, H).

```
u32   n_tiles                      tiles with data
u8    bitmap[ceil(W*H/8)]          cell c = (ty - tile_y0) * W + (tx - tile_x0);
                                   bit (c & 7) of byte (c >> 3), LSB first
      zero padding to a 4-byte boundary (counted from the start of this index)
u32   rank[ceil(len(bitmap)/64)]   set bits before bitmap byte 64·i
u32   offset[n_tiles + 1]          blob k is [offset[k], offset[k+1]), relative to the
                                   start of the blob data it belongs to
```

Road tile index only, if flags bit 5: after `offset[]` follow the **tile extents**,
`n_tiles × { s8 x0, s8 y0, s8 x1, s8 y1 }` in 1/32 tile, relative to the tile's corner
`(tx<<S, ty<<S)`. All geometry of the tile's pieces, arc bulges included, lies inside
`[tx·2^S + x0·2^S/32, tx·2^S + x1·2^S/32]` (same for y). A reader can skip a neighbouring
tile whose extent does not reach into the view (or search area) without reading it.

Lookup of tile `(tx, ty)`:

```
if tx, ty outside the grid, or bitmap bit c is 0:  no data
k = rank[c >> 9] + popcount(bitmap[(c>>9)*64 .. (c>>3)-1]) + popcount(bitmap[c>>3] & ((1 << (c&7)) - 1))
read offset[k], offset[k+1]     -> one 8-byte read
read the blob                    -> one contiguous read
```

### 3.3 Name table

Labels are stored once per file, sorted bytewise (UTF-8), and referenced by index
(0 … n_names-1). A label is a street name, `name 0x1F ref` (e.g. `"Kieler Straße\x1fB 4"`),
`0x1F ref`, or a name used only by house numbers or places.

```
u16   n_tokens
      n_tokens × { u8 length, bytes }            token dictionary of this file
u16   n_symbols
      n_symbols × { u16 symbol, u8 code_length } canonical Huffman code, sorted by symbol
u16   block_size                                  16
u32   n_blocks
u32   block_offset[n_blocks + 1]                  relative to the end of this array
      block bitstreams (each starts on a byte boundary)
```

**Symbols:** `0` = end of label, `1–255` = that byte, `256 + i` = the bytes of token i.
The encoder picks the tokens (frequent words, word endings, leading words such as "Am ")
from the file's own names, so the table adapts to any language.

**Canonical code:** sort symbols by (code length, symbol). The first gets code 0; each
next code is `(previous + 1) << (its length - previous length)`. Maximum length 15.

**Block b** holds labels `b·16 … b·16+15`. Each label is
`[prefix length EG(k_prefix), absent for the first label of a block]`, then Huffman
symbols up to symbol 0. The label is the first `prefix` bytes of the previous label
followed by the decoded bytes. To read label i: read one block (typically 80–200 bytes)
and decode up to i.

**Finding a name:** binary search over the first label of each block (always stored in
full), then decode that block. Labels with the same street name are adjacent
(`name` < `name\x1fref…` < `name …`).

### 3.4 Road tile blob

```
varint  n_runs
        n_runs × { u8 class, varint piece_count }
        bitstream of all pieces (starts on the next byte)
```

Pieces are ordered by road class (runs in ascending class id, most important first),
then along a Hilbert curve inside the tile. A renderer that only wants major roads stops
after the runs it needs. The **piece index** used by house numbers (6.3) counts pieces
in this stored order, across all runs, starting at 0.

| id | class | id | class | id | class |
|---|---|---|---|---|---|
| 0 | motorway | 5 | motorway_link | 10 | unclassified |
| 1 | trunk | 6 | trunk_link | 11 | residential |
| 2 | primary | 7 | primary_link | 12 | living_street |
| 3 | secondary | 8 | secondary_link | 13 | service |
| 4 | tertiary | 9 | tertiary_link | 14 | road |

**Piece** (repeated `piece_count` times per run):

```
SEG(k_start) dx,  SEG(k_start) dy      start = previous start + (dx, dy); before the first
                                        piece of the tile, previous start = (tx<<S, ty<<S)
[bits(1) one-way]                       only if flags bit 0; 1 = one-way in drawing direction
[bits(1) has_attributes]                only if flags bit 2
[bits(4) attributes]                    only if has_attributes; never 0 then
bits(1) has_name
[bits(N) name index]                    only if has_name
EG(k_count)   element count - 1
elements
```

**Attributes** (flags bit 2). A piece without the field, or in a file without the flag,
has none.

| Bit | Value | Meaning | From OpenStreetMap |
|---|---|---|---|
| 0 | 1 | the piece is part of a roundabout | `junction=roundabout` or `circular` |
| 1 | 2 | not open to through traffic of cars: closed to them, private, or only for those with a goal there | the first of `motorcar`, `motor_vehicle`, `vehicle`, `access` that the way has, if its value is `no`, `private`, `destination`, `delivery`, `customers`, `agricultural`, `forestry`, `permit`, `military` or `emergency` |
| 2 | 4 | the piece lies in a tunnel | `tunnel=yes` (not a passage through a building) |
| 3 | 8 | reserved: written as 0, a reader ignores it | |

A road changes its attributes only at the end of a piece: the encoder joins ways into one
piece only if class, name, one-way and attributes agree. The attributes describe the road;
what a route search makes of them (for example not leading through a piece with bit 1) is
up to the reader. A mini-roundabout is a point in OpenStreetMap, not a road, and appears as
an ordinary junction.

**Element** (P = end of the previous element, or the piece start):

```
type:   first element of a piece:  0 = line, 1 = free arc
        other elements:            0 = line, 10 = free arc, 11 = tangent arc
SEG(k_delta) dx, SEG(k_delta) dy        Q = P + (dx, dy)        (never both 0)
free arc only:  EG(k_sag) u             s = unzigzag(u + 1)      (s is never 0)
[bits(1) junction]                      only if flags bit 1, and not after the last
                                        element of a piece: 1 = Q is a junction (4.1)
```

---

## 4. Road geometry

An element goes from P to Q. Let `c = |Q - P|`, unit chord `e = (Q - P) / c` and normal
`n = (-e.y, e.x)`.

* **Line:** the segment P→Q (sagitta s = 0).
* **Arc with sagitta s:** the circular arc from P to Q whose midpoint is `(P+Q)/2 + s·n`.
* **Free arc:** s is stored (integer units).
* **Tangent arc:** s is not stored; the arc starts in the direction the previous element
  ended (tangent `t`):
  ```
  cos_a = t·e,   sin_a = t·n,   s = c/2 · sin_a / (1 + cos_a)
  ```

**End tangent** of each element (needed by a following tangent arc):

```
line:  t1 = e
arc:   u = 2s/c,  d = 1 + u²,  cos_a = (1 - u²)/d,  sin_a = 2u/d
       t1 = cos_a·e - sin_a·n          (the start tangent is cos_a·e + sin_a·n)
```

Only +, −, ×, ÷ and one square root are needed. Element end points are exact integers, so
float32 rounding on a microcontroller only changes arc shapes by tiny amounts and never
accumulates into positions.

**Drawing an arc** without trigonometry: split it recursively at the midpoint.

```
A  = (P+Q)/2 + s·n                     arc midpoint
u  = 2s/c
u' = u / (1 + sqrt(1 + u²))            same sign as s
s' = u' · |A - P| / 2                  sagitta of both halves (P→A and A→Q)
stop when |s| < allowed error (e.g. half a pixel) and draw the chord
```

The encoder guarantees that every element lies within the requested tolerance (default
2 m) of the OpenStreetMap geometry, checked in both directions, and `|2s/c| <= 6`.

**Pieces, tiles and regions.** Roads are joined into chains (same class and label, end to
end), clipped to the region outline, and split into pieces: a piece starts inside the
tile that stores it and ends at its first vertex outside that tile. A piece reaches at
most `max_overhang` tiles beyond its own tile, so **to draw a view, read every tile that
intersects the view grown by `max_overhang` tiles**, in every region file that overlaps
the view.

**Neighbouring regions** must use the same `coord_bits` and `tile_level`, and must not
overlap. Outlines such as Geofabrik's overlap their neighbours, so the encoder splits the
overlap (option `--partition` with the outlines of all neighbours): every point belongs to
the first region, in alphabetical order of the outline files, whose outline contains it. A
road segment (between two OSM nodes) belongs to the first region that contains both of its
nodes, else to the first region that contains its middle; house numbers and places belong to
the region that owns their position. Every file makes the same decision, so each road,
house number and place is stored once, and a road leaving one file ends exactly at the OSM
node where it continues in the next file (same integer point: the files join exactly).
Without `--partition` roads are clipped at the outline itself, which joins exactly only if
the neighbour was cut at the very same line.

### 4.1 Junctions and the road graph

Roads connect **exactly**: every OpenStreetMap node where roads meet is an element end
in every piece that passes through it, at the same integer point. Two road ends or
junctions share a point only if they are connected in OpenStreetMap (the encoder moves
an unconnected node that would round onto the same point, such as a road under a bridge,
by one unit). So for route search:

* **Graph nodes** are the *connection points*: every piece start, every piece end (last
  element end), and every element end marked as a junction (flags bit 1).
* **Edges** run along a piece from one connection point to the next; length = sum of the
  element lengths (line: c; arc: `c · (1+u²)/(2u) · 2·atan(u)` with `u = 2|s|/c`, or the
  polyline length of the flattened arc).
* Connection points with **equal coordinates are the same node**, also in pieces of
  other tiles and in other region files (region borders are cut at the same point).
* A one-way piece (bit 1) may only be travelled in drawing direction.

A piece end that is not a junction in OSM (a road leaving the tile, or the region
border) is still a connection point; it joins the next piece of the same road. The tile
extents (3.2) tell which neighbouring tiles can hold pieces that reach a point.

---

## 5. Extension directory (optional, flags bit 4)

At `off_extensions`:

```
u16   count
u16   reserved (0)
      count × { char[4] tag, u32 offset (absolute), u32 size }
```

Each section starts on a 4-byte boundary. Readers skip tags they do not know.

| Tag | Content |
|---|---|
| `ADDR` | house numbers with postcodes, searchable (section 6) |
| `PLAC` | place names: cities, towns, villages (section 7) |
| `CTRY` | the country the map lies in (section 8) |

Offsets inside a section are relative to the start of that section unless marked absolute.

---

## 6. House numbers (`ADDR`)

House numbers are stored per tile. Most of them are **anchored ranges** along a road
piece: first and last number, odd/even/all, and the positions of the first and last
number along the piece; numbers in between are interpolated. Numbers with a letter
("12a") are attached to the range that contains their base number. Everything else
("12-14", houses far from their street, `addr:place` villages) is an **individual point**.

### 6.1 Section layout

```
u8    pos_shift        positions along a piece are stored in units of 2^pos_shift grid units
u8    pc_bits          width of a postcode index
u8    k_piece, k_first, k_s, k_span, k_len, k_ppos, k_cnt, k_cell, k_sfxn, k_sfxo   (EG orders)
u16   n_postcodes
      n_postcodes × { u8 length, UTF-8 bytes }       postcode table ("" = no postcode)
      zero padding to a 4-byte boundary (from the section start)
u32   off_tile_index   tile index (3.2) of the address tiles; blob offsets are relative to off_blobs
u32   off_search       street search index (6.4)
u32   off_blobs        address tile blobs
```

### 6.2 Address tile blob

```
varint  n_ranges
varint  n_points
        bitstream: n_ranges ranges, then n_points points
```

A **postcode** field is `bits(1) same`; if `same` = 0 it is followed by
`bits(pc_bits) postcode index`. `same` = 1 repeats the postcode of the previous range or
point of the same blob (the first one in a blob is always explicit).

**Range:**

```
EG(k_piece)  piece index delta       piece = previous range's piece + delta (first: 0 + delta);
                                     index into the road tile (tx, ty) as in 3.4
bits(1)      side                    1 = right of the piece's direction (see below), 0 = left
bits(2)      kind                    0 = single number, 1 = every 2nd number (odd or even),
                                     2 = every number, 3 = reserved
EG(k_first)  first                   first house number
EG(k_s)      s_first                 position of `first` along the piece, × 2^pos_shift units
if kind != 0:
  EG(k_span)   count                 last = first + step · (count + 1),  step = 2 (kind 1) or 1 (kind 2)
  SEG(k_len)   ds                    s_last = s_first + ds   (numbers may run against the
                                     piece direction, so ds can be negative)
postcode
EG(k_sfxn)   n_letters               letter numbers attached to this range
n_letters × {
  EG(k_sfxo)  offset delta           base = first + step · (sum of offset deltas so far)
  bits(1)     0 → bits(5) letter 'a' + value      1 → bits(8) character byte
}
```

**Positions.** A piece's position s is measured along its **chord polyline** (the
straight lines between its start and element end points, 3.4), in grid units after
multiplying by `2^pos_shift`. Number n of a range lies at

```
s(n) = s_first + (n - first) · (s_last - s_first) / (last - first)      (s_first for a single number)
```

and is placed on the chord polyline at that distance (clamped to the piece). A letter
number (base + letter, e.g. "12a") lies at `s(base)`. Readers that draw the numbers move
the point onto the drawn element: at chord fraction t of an element with sagitta s, by
`4·s·t·(1-t)` along its normal n (the arc as a parabola; within centimetres of the arc). The side bit refers to the chord
segment at that point: with segment direction `d = (dx, dy)` in X/Y (Y south), the right
side is the direction `(-dy, dx)`.

The encoder guarantees that every real house of a range lies within `--addr-error`
(default 100 m) along the road of its true position, and that a range never implies a
number that exists as a real address elsewhere on the same street. Numbers between real
houses may be implied by a range even though they do not exist in OpenStreetMap.

**Point:**

```
SEG(k_ppos) dx, SEG(k_ppos) dy        position = previous point + (dx, dy); the first point of
                                      a blob is relative to the tile origin (tx<<S, ty<<S)
bits(1) has_name, [bits(N) name index]     street or place name (name table, 3.3)
postcode
EG(2) length, length × bits(8)        the house number text, UTF-8 (e.g. "12-14")
```

Range numbers are stored in the tile of their road piece, so they can lie up to
`max_overhang` tiles away; points are stored in the tile that contains them.

### 6.3 Reading the house numbers of a view

For every tile in the view grown by `max_overhang`: look up the address blob (3.2 with
the section's own index), decode the road tile (3.4) for the piece positions, then expand
ranges and points. A number with a postcode index is shown or searched with that postcode.
House numbers compare without spaces and case ("6 A" = "6a").

### 6.4 Street search index

Lists, for each label of the name table, the tiles that hold house numbers of that street.

```
u32   n_blocks                         = ceil(n_names / 16)
u32   block_offset[n_blocks + 1]       relative to the end of this array
      block bitstreams, label i in block i/16, in label order:
        EG(k_cnt)  n_cells
        n_cells × EG(k_cell) gap         cell = previous cell + gap + 1 (previous = -1 at start)
```

A cell number is the tile index cell `c = (ty - tile_y0) · W + (tx - tile_x0)`.

**Search "street, number, postcode":** find the label indices whose name part equals the
street (3.3), read their search entries, decode those address tiles, and keep the
numbers whose piece label (ranges) or point name equals one of the labels, with matching
number and, if given, postcode.

---

## 7. Place names (`PLAC`)

```
u8    k_pos          EG order for positions
u8    type_bits      2
u16   reserved (0)
u32   off_tile_index tile index (3.2); blob offsets relative to off_blobs
u32   off_search
u32   off_blobs
```

**Blob:** `varint n_places`, then per place:
`SEG(k_pos) dx, SEG(k_pos) dy` (first relative to the tile origin, then to the previous
place), `bits(type_bits) type` (0 = city, 1 = town, 2 = village), `bits(N) name index`.

**Search list:** `u32 n`, then `n × { u32 name index, u32 cell }` sorted by name index,
then cell: binary search for the name index, then read the place's tile.

---

## 8. Country (`CTRY`)

```
char[2]   country code, ISO 3166-1 alpha-2, capital letters ("DE")
```

The section is these two bytes (size 2). It says in which country the map's roads lie, as
the person who encoded the map stated it (`--country`): the map data has no single field
for it, and a region id is free text. An application takes from it what follows from the
country, for example the language in which a speech engine reads the road names. A file
for a region that lies in several countries has no such section. A reader takes a section
of another size, or with other characters, as "not stated", like a file without it.

---

## 9. Reading on a microcontroller

* At start-up read the 64-byte header (and the extension directory, 4 + 12 bytes per
  entry). Bitmaps and rank tables can stay in flash and be read on demand, or be cached.
* One tile = one contiguous read. Hamburg, all streets without service roads, 2 m: 132
  tiles, stored size average 1.5 KiB, largest 6.8 KiB; house numbers of a tile average
  2.3 KiB, largest 11.2 KiB.
* The decoder can draw each element as soon as it is decoded; then RAM per tile is only
  a read buffer (a few hundred bytes, refilled from flash) plus a few variables.
* Names are decoded only when needed: one block plus the Huffman table (at most
  256 + n_tokens symbols) and the token dictionary, both read once at start-up.
* Check `crc32` after writing or updating a region file to flash.
* Route search (4.1) needs no extra data structures in the file: it reads tiles like the
  renderer and matches connection points by their coordinates.

---

## 10. Compatibility

Readers must reject a file whose `version` they do not know, or with unknown flag bits
0–3. Flag bits 4–7 and unknown extension tags may be ignored: such a reader still draws
the roads. The `CTRY` section was added on 2026-12-03 that way: a reader from before
reads a file with it and does not see it. Flag bit 2 (piece attributes) was added on 2026-11-30: a reader from before
rejects a file that has it, a reader that knows it reads files with and without it.
`minimap_encode.py --no-attributes` writes a file without it. The format remains at version 1 until the project is finished; files from
earlier development snapshots should be re-encoded.

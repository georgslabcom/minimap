"""minimap encoder part for place names (optional 'PLAC' section, format 1.1).

Places (OSM place=city / town / village nodes with a name) are stored per tile as a
position, a type and a reference into the file's name table, plus a small search list
(name index -> tile) so a town can be found by name.
"""
import collections
import struct

from minimap_common import BitWriter, best_k, varint, zigzag

PLACE_TYPES = ["city", "town", "village"]          # type code = index


def build_section(places, lab_idx, name_bits, grid, tile_shift):
    """places: [(x, y, type_code, name)] in integer mercator units (already region-filtered)"""
    from minimap_encode import hilbert
    from minimap_addr_enc import _tile_index
    tx0, ty0, W, H = grid
    tiles = collections.defaultdict(list)
    for x, y, t, name in places:
        tiles[(x >> tile_shift, y >> tile_shift)].append((x, y, t, name))
    syms = []
    for tile, lst in tiles.items():
        ox, oy = tile[0] << tile_shift, tile[1] << tile_shift
        lst.sort(key=lambda p: hilbert(p[0] - ox, p[1] - oy, tile_shift))
        px, py = ox, oy
        for x, y, t, name in lst:
            syms += [zigzag(x - px), zigzag(y - py)]
            px, py = x, y
    k_pos = best_k(syms)
    blobs = {}
    for tile, lst in tiles.items():
        bw = BitWriter()
        px, py = tile[0] << tile_shift, tile[1] << tile_shift
        for x, y, t, name in lst:
            bw.seg(x - px, k_pos)
            bw.seg(y - py, k_pos)
            px, py = x, y
            bw.bits(t, 2)
            bw.bits(lab_idx[name], name_bits)
        blobs[tile] = varint(len(lst)) + bw.getbytes()
    cells = sorted(((t[1] - ty0) * W + (t[0] - tx0), t) for t in blobs)
    idx = _tile_index(cells, blobs, W, H)
    search = sorted({(lab_idx[name], ((y >> tile_shift) - ty0) * W + ((x >> tile_shift) - tx0))
                     for x, y, t, name in places})
    srch = struct.pack("<I", len(search)) + b"".join(struct.pack("<II", n, c) for n, c in search)
    head = struct.pack("<BBH", k_pos, 2, 0)
    off_ti = len(head) + 12
    off_search = off_ti + len(idx)
    off_blobs = off_search + len(srch)
    return (head + struct.pack("<III", off_ti, off_search, off_blobs) + idx + srch
            + b"".join(blobs[t] for _, t in cells))

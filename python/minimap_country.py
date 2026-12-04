#!/usr/bin/env python3
"""Set the country of existing .mmap files, without encoding them again.

    minimap_country.py DE map.mmap [more.mmap ...]        changes the files in place
    minimap_country.py DE -o folder map.mmap [...]        writes the changed files there

The country (ISO 3166-1 alpha-2, two letters) goes into the CTRY section of the file
(FORMAT.md, section 8), as `minimap_encode.py --country` writes it: the result is byte for
byte the file the encoder would have written with that option. Roads, names, house numbers
and places are not touched; the file grows by 14 to 17 bytes (18 to 21 if it had no
optional section yet), or not at all when it had a country before.

A file is checked before it is changed (checksum, layout) and read once more before it
takes the place of the old one; a file that fails either check is left as it was and the
exit code is 1. Standard library and numpy (through minimap_common), like the reader.
"""
import argparse
import os
import struct
import sys
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from minimap_common import FLAG_EXTENSIONS, HEADER_FIELDS, HEADER_FMT, HEADER_SIZE, MAGIC, VERSION, pack_extensions  # noqa: E402

TAG = b"CTRY"


def with_country(data, country):
    """the bytes of the file with that country; raises ValueError for a file it cannot change"""
    if len(data) < HEADER_SIZE or data[:4] != MAGIC:
        raise ValueError("not a .mmap file")
    h = dict(zip(HEADER_FIELDS, struct.unpack(HEADER_FMT, data[:HEADER_SIZE])))
    if h["version"] != VERSION:
        raise ValueError("format version %d, this tool knows %d" % (h["version"], VERSION))
    size = h["file_size"]
    if size != len(data):
        raise ValueError("the header says %d bytes, the file has %d" % (size, len(data)))
    if zlib.crc32(data[HEADER_SIZE:]) & 0xFFFFFFFF != h["crc32"]:
        raise ValueError("wrong checksum: the file is damaged")
    # the optional sections, which lie at the end of the file behind their directory
    sections = []
    end = size                                   # where the part before the directory ends
    if h["flags"] & FLAG_EXTENSIONS and h["off_extensions"]:
        end = h["off_extensions"]
        if end % 4 or end + 4 > size:
            raise ValueError("extension directory at %d: not a place for one" % end)
        count = struct.unpack_from("<H", data, end)[0]
        if end + 4 + 12 * count > size:
            raise ValueError("extension directory longer than the file")
        for i in range(count):
            tag, off, n = struct.unpack_from("<4sII", data, end + 4 + 12 * i)
            if off < end or off + n > size:
                raise ValueError("section %r lies outside the end of the file" % tag)
            sections.append((tag, data[off:off + n]))
        # nothing but the directory and its sections may lie behind 'end': rebuilt as they
        # are, they must be the bytes of the file
        if data[end:] != pack_extensions(end, sections):
            raise ValueError("the optional sections do not lie as the encoder writes them")
    for name in ("off_tile_index", "off_names", "off_tiles"):
        if h[name] >= end:
            raise ValueError("%s lies behind the optional sections" % name)
    sections = [s for s in sections if s[0] != TAG] + [(TAG, country.encode("ascii"))]
    body = data[HEADER_SIZE:end]
    body += b"\0" * ((-(HEADER_SIZE + len(body))) % 4)
    off_ext = HEADER_SIZE + len(body)
    body += pack_extensions(off_ext, sections)
    h["flags"] |= FLAG_EXTENSIONS
    h["off_extensions"] = off_ext
    h["file_size"] = HEADER_SIZE + len(body)
    h["crc32"] = zlib.crc32(body) & 0xFFFFFFFF
    return struct.pack(HEADER_FMT, *(h[f] for f in HEADER_FIELDS)) + body


def country_of(data):
    """the country a file's bytes say, "" for none (as the readers take it)"""
    h = dict(zip(HEADER_FIELDS, struct.unpack(HEADER_FMT, data[:HEADER_SIZE])))
    if not (h["flags"] & FLAG_EXTENSIONS and h["off_extensions"]):
        return ""
    off = h["off_extensions"]
    for i in range(struct.unpack_from("<H", data, off)[0]):
        tag, pos, n = struct.unpack_from("<4sII", data, off + 4 + 12 * i)
        if tag == TAG and n == 2:
            cc = data[pos:pos + 2].decode("ascii", "replace")
            return cc if all("A" <= ch <= "Z" for ch in cc) else ""
    return ""


def main():
    ap = argparse.ArgumentParser(description="set the country of .mmap files")
    ap.add_argument("country", metavar="CC", help="ISO 3166-1 alpha-2: DE, DK, NL")
    ap.add_argument("files", nargs="+")
    ap.add_argument("-o", "--output", metavar="FOLDER", help="write the changed files here and leave the given ones as they are")
    a = ap.parse_args()
    cc = a.country.upper()
    if len(cc) != 2 or not all("A" <= ch <= "Z" for ch in cc):
        sys.exit("country %s: two letters, ISO 3166-1 alpha-2 (DE, DK, NL)" % a.country)
    if a.output:
        os.makedirs(a.output, exist_ok=True)
    failed = 0
    for path in a.files:
        try:
            with open(path, "rb") as f:
                data = f.read()
            new = with_country(data, cc)
            old = country_of(data)
            out = os.path.join(a.output, os.path.basename(path)) if a.output else path
            if a.output and os.path.exists(out) and os.path.samefile(out, path):
                raise ValueError("-o is the folder the file lies in")
            if new == data and not a.output:
                print("%s: country %s already" % (path, cc))
                continue
            # written beside its place and read back, then moved there in one step
            tmp = out + ".tmp"
            with open(tmp, "wb") as f:
                f.write(new)
            with open(tmp, "rb") as f:
                back = f.read()
            if back != new or with_country(back, cc) != new or country_of(back) != cc:
                os.remove(tmp)
                raise ValueError("the written file does not read back right")
            os.replace(tmp, out)
            print("%s: country %s -> %s, %d -> %d bytes%s" % (path, old or "not given", cc, len(data), len(new),
                                                             " (%s)" % out if a.output else ""))
        except (OSError, ValueError, struct.error) as e:
            failed = 1
            print("%s: NOT CHANGED: %s" % (path, e), file=sys.stderr)
    sys.exit(failed)


if __name__ == "__main__":
    main()

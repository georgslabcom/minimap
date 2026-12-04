#!/usr/bin/env python3
"""Convert a folder of OSM extracts into minimap .mmap files, one per region.

    minimap_convert.py FOLDER                    every region in FOLDER
    minimap_convert.py FOLDER hamburg bremen     only these regions
    minimap_convert.py FOLDER --list             show what a run would do, convert nothing

FOLDER holds the extracts and their outlines as Geofabrik names them:
hamburg-latest.osm.pbf with hamburg.poly. The maps go to the folder 'mmap' beside FOLDER
(germany/pbf -> germany/mmap/hamburg.mmap), or to the folder given with -o.

Nothing else is needed: the settings are those of a set of maps that belong together.
All regions share one grid and every outline in FOLDER takes part in splitting the
overlaps between neighbours, so that roads and routes join exactly at the borders. The
maps have what the C driver can use: routing data, road attributes, house numbers with
postcodes, place names; service roads are left out.

The country of the maps (two letters, ISO 3166-1: DE) is asked for at the start, unless
--country says it. An application picks by it, for example, the language to speak road
names in.

A region is converted only if its map is missing or older than its extract or an outline;
--force converts again anyway. A run that was interrupted is simply started again. A map
that is up to date but says another country than asked for gets the country set, without
converting. Regions are converted one after the other: a large one needs about ten times
the size of its extract in RAM.

Options behind a lone '--' go to minimap_encode.py as they are and win over the settings
here:   minimap_convert.py FOLDER -- --tol 1 --exclude service,road

Needs minimap_encode.py and its packages (osmium, numpy, shapely) beside this script.
Exit code 0: every region is converted or up to date; 1: at least one failed.
"""
import argparse
import os
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from minimap_country import country_of, with_country  # noqa: E402
from minimap_read import MiniMap  # noqa: E402

ENCODER = os.path.join(HERE, "minimap_encode.py")

# One grid for all regions (so that neighbours join), and what goes into the maps.
# --addresses and --places are added unless switched off.
SETTINGS = ["--coord-bits", "25", "--tile-level", "13", "--exclude", "service",
            "--routing", "--addr-attach", "200"]

EXTRACT = re.compile(r"^(?P<id>.+?)(-latest|-\d{6})?\.osm\.pbf$")   # hamburg-latest, hamburg-261128
RAM_PER_BYTE = 10               # RAM an encoding needs, per byte of its extract (measured: 9 to 10)


class Region:
    def __init__(self, name, pbf, poly, out):
        self.name, self.pbf, self.poly, self.out = name, pbf, poly, out
        self.mb = os.path.getsize(pbf) / 1e6


def find_regions(folder, outlines, out_dir):
    """the extracts of the folder as regions, sorted by name"""
    regions = {}
    for f in sorted(os.listdir(folder)):
        m = EXTRACT.match(f)
        if not m:
            continue
        name = m.group("id")
        if name in regions:
            sys.exit("two extracts for '%s': %s and %s" % (name, os.path.basename(regions[name].pbf), f))
        poly = os.path.join(outlines, name + ".poly") if outlines else None
        if poly and not os.path.isfile(poly):
            poly = None
        regions[name] = Region(name, os.path.join(folder, f), poly, os.path.join(out_dir, name + ".mmap"))
    return [regions[k] for k in sorted(regions)]


def outline_files(outlines):
    if not outlines:
        return []
    return [os.path.join(outlines, f) for f in sorted(os.listdir(outlines)) if f.endswith(".poly")]


def up_to_date(region, polys):
    """the map exists and is newer than everything it is made from"""
    try:
        if os.path.getsize(region.out) == 0:
            return False
        t = os.path.getmtime(region.out)
    except OSError:
        return False
    return all(t > os.path.getmtime(p) for p in [region.pbf] + polys)


def file_country(path):
    """the country a map file says: "" for none, None if the file cannot be read"""
    try:
        with open(path, "rb") as f:
            return country_of(f.read())
    except Exception:
        return None


def valid_country(text):
    cc = text.strip().upper()
    return cc if len(cc) == 2 and all("A" <= ch <= "Z" for ch in cc) else None


def ask_country(suggestion):
    """the country from the user: two letters, or None for none"""
    if not sys.stdin.isatty():
        sys.exit("No terminal to ask for the country: give --country DE (or --country none).")
    hint = " [%s]" % suggestion if suggestion else ""
    while True:
        try:
            text = input("Country of these maps, two letters such as DE ('-' = none)%s: " % hint).strip()
        except EOFError:
            sys.exit("\nNo country given.")
        if not text and suggestion:
            return suggestion
        if text in ("-", "none"):
            return None
        cc = valid_country(text)
        if cc:
            return cc
        print("  Two letters after ISO 3166-1, for example DE, DK or NL; '-' for no country.")


def free_ram_mb():
    """RAM that can be had without swapping, in MB; None where the system does not say"""
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1024
    except OSError:
        pass
    return None


def encode(region, outlines, country, extra, addresses, places, verbose):
    """run the encoder for one region; returns (ok, last lines of its output)"""
    part = region.out + ".part"
    cmd = [sys.executable, ENCODER, region.pbf, part, "--region-id", region.name] + SETTINGS
    if addresses:
        cmd.append("--addresses")
    if places:
        cmd.append("--places")
    if region.poly:
        cmd += ["--poly", region.poly, "--partition", outlines]
    if country:
        cmd += ["--country", country]
    cmd += extra
    if verbose:
        print("\n    " + " ".join(cmd))
    tail = []
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    try:
        for line in proc.stdout:
            line = line.rstrip()
            if verbose:
                print("    " + line)
            tail = (tail + [line])[-15:]
        code = proc.wait()
    except KeyboardInterrupt:
        proc.send_signal(signal.SIGTERM)
        proc.wait()
        if os.path.exists(part):
            os.remove(part)
        raise
    if code == 0:
        # read the new file back before it takes the place of an old one
        try:
            m = MiniMap(part, verify_crc=True)
            said = (m.region_id, m.country)
            m.f.close()
            if said != (region.name, country or ""):
                code, tail = 1, ["the written file says region '%s', country '%s'" % said]
        except Exception as e:
            code, tail = 1, ["the written file cannot be read: %s" % e]
    if code != 0:
        if os.path.exists(part):
            os.remove(part)
        return False, tail
    os.replace(part, region.out)
    return True, tail


def set_country(path, country):
    """the country of an existing map, without converting it again (as minimap_country.py)"""
    with open(path, "rb") as f:
        data = f.read()
    new = with_country(data, country)
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(new)
    os.replace(tmp, path)


def main():
    argv = sys.argv[1:]
    extra = []
    if "--" in argv:                                 # what follows belongs to the encoder
        i = argv.index("--")
        argv, extra = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(
        description="Convert a folder of OSM extracts (.osm.pbf with their .poly outlines) into "
                    "minimap .mmap files. Only the folder is needed.",
        epilog="Options behind a lone '--' are passed to minimap_encode.py. More: the head of this file.")
    ap.add_argument("folder", help="folder with the extracts (hamburg-latest.osm.pbf) and outlines (hamburg.poly)")
    ap.add_argument("regions", nargs="*", metavar="REGION", help="convert only these (default: all in the folder)")
    ap.add_argument("-o", "--output", metavar="FOLDER", help="where the maps go (default: 'mmap' beside the folder)")
    ap.add_argument("--country", metavar="CC", help="country of the maps, ISO 3166-1 alpha-2 (DE), or 'none'; "
                                                    "without this option the script asks")
    ap.add_argument("--outlines", metavar="FOLDER", help="folder with the .poly files, if they are not in the "
                                                         "folder of the extracts (default then: 'poly' beside it)")
    ap.add_argument("--force", action="store_true", help="convert also the regions that are up to date")
    ap.add_argument("--list", action="store_true", help="show the regions and what a run would do, then stop")
    ap.add_argument("--no-addresses", action="store_true", help="maps without house numbers and postcodes")
    ap.add_argument("--no-places", action="store_true", help="maps without place names")
    ap.add_argument("-v", "--verbose", action="store_true", help="show the encoder's command and output")
    a = ap.parse_args(argv)

    folder = os.path.abspath(a.folder)
    if not os.path.isdir(folder):
        sys.exit("%s: no such folder" % a.folder)
    if not os.path.isfile(ENCODER):
        sys.exit("minimap_encode.py not found beside this script (%s)" % HERE)
    out_dir = os.path.abspath(a.output) if a.output else os.path.join(os.path.dirname(folder), "mmap")

    # the outlines: where the option says, in the folder itself, or in 'poly' beside it
    if a.outlines:
        outlines = os.path.abspath(a.outlines)
        if not os.path.isdir(outlines):
            sys.exit("%s: no such folder" % a.outlines)
    else:
        outlines = folder
        beside = os.path.join(os.path.dirname(folder), "poly")
        if not outline_files(folder) and os.path.isdir(beside) and outline_files(beside):
            outlines = beside
    polys = outline_files(outlines)
    if not polys:
        outlines = None

    regions = find_regions(folder, outlines, out_dir)
    if not regions:
        sys.exit("%s: no .osm.pbf files" % a.folder)
    if a.regions:
        known = {r.name for r in regions}
        unknown = [n for n in a.regions if n not in known]
        if unknown:
            sys.exit("not in %s: %s\nthere are: %s" % (a.folder, ", ".join(unknown), ", ".join(sorted(known))))
        regions = [r for r in regions if r.name in a.regions]

    # what is to do. With outlines in the folder, a region without one cannot be split from
    # its neighbours: it fails instead of getting a map that overlaps theirs.
    for r in regions:
        if polys and not r.poly:
            r.todo = "no outline"
        elif a.force or not up_to_date(r, polys):
            r.todo = "convert"
        else:
            r.todo = "up to date"
    width = max(len(r.name) for r in regions)
    n_conv = sum(r.todo == "convert" for r in regions)

    print("extracts: %s" % folder)
    print("outlines: %s" % (("%s (%d)" % (outlines, len(polys))) if polys else "none: the maps are not clipped"))
    print("maps:     %s" % out_dir)

    if a.list:
        print()
        for r in regions:
            note = r.todo
            if r.todo == "up to date":
                cc = file_country(r.out)
                note += ", country %s" % (cc or "not given") if cc is not None else ", cannot be read"
            elif r.todo == "no outline":
                note = "no %s.poly in the outlines folder: would fail" % r.name
            print("  %-*s %5.0f MB  %s" % (width, r.name, r.mb, note))
        print("\n%d of %d regions to convert" % (n_conv, len(regions)))
        return 0

    # the country: the option, or asked for, with what the existing maps say as the proposal
    if a.country is not None:
        if a.country.lower() == "none":
            country = None
        else:
            country = valid_country(a.country)
            if not country:
                sys.exit("--country %s: two letters after ISO 3166-1 (DE, DK, NL), or 'none'" % a.country)
    else:
        said = {file_country(r.out) for r in regions if os.path.isfile(r.out)}
        said.discard(None)
        country = ask_country(said.pop() if len(said) == 1 and "" not in said else None)
    print("country:  %s" % (country or "none"))
    print("%d of %d regions to convert\n" % (n_conv, len(regions)))

    os.makedirs(out_dir, exist_ok=True)
    failed = []
    counts = {"converted": 0, "up to date": 0}
    t_all = time.time()
    try:
        for r in regions:
            sys.stdout.write("  %-*s %5.0f MB  " % (width, r.name, r.mb))
            sys.stdout.flush()
            if r.todo == "no outline":
                print("FAILED: no %s.poly in %s" % (r.name, outlines))
                failed.append(r.name)
                continue
            if r.todo == "up to date":
                note = "up to date"
                have = file_country(r.out)
                if country and have != country:
                    try:
                        set_country(r.out, country)
                        note += ", country %s -> %s" % (have or "not given", country)
                    except (OSError, ValueError) as e:
                        print("FAILED: country not set: %s (--force converts it again)" % e)
                        failed.append(r.name)
                        continue
                elif not country and have:
                    note += ", keeps its country %s" % have
                print(note)
                counts["up to date"] += 1
                continue
            need, free = r.mb * RAM_PER_BYTE, free_ram_mb()
            if free is not None and need > free:
                sys.stdout.write("(needs about %.1f GB of RAM, %.1f GB are free) " % (need / 1000, free / 1000))
            sys.stdout.write("converting ... ")
            sys.stdout.flush()
            t0 = time.time()
            ok, tail = encode(r, outlines, country, extra, not a.no_addresses, not a.no_places, a.verbose)
            if a.verbose:
                sys.stdout.write("  %-*s           " % (width, r.name))
            if ok:
                print("%.0f KiB in %.0f s" % (os.path.getsize(r.out) / 1024, time.time() - t0))
                counts["converted"] += 1
            else:
                print("FAILED after %.0f s" % (time.time() - t0))
                if not a.verbose:                # the encoder's last line says why
                    why = [line for line in tail if line.strip()]
                    print("      %s   (-v shows all of the encoder's output)" % (why[-1].strip() if why else "no output"))
                failed.append(r.name)
    except KeyboardInterrupt:
        print("\ninterrupted: the maps finished so far are kept, start again to go on")
        return 130

    print("\n%d converted, %d up to date, %d failed, %.0f s: %s" % (
        counts["converted"], counts["up to date"], len(failed), time.time() - t_all, out_dir))
    if failed:
        print("failed: " + ", ".join(failed))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

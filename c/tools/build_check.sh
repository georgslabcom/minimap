#!/bin/bash
# build_check.sh [map.mmap]: what a change of the driver must pass before the checks run.
#
#   1. the three driver files compile without a warning with -Wall -Wextra -Wpedantic,
#      on gcc and on clang (C99)
#   2. the CMake build gives all programs, with and without the navigation module
#   3. code and static RAM of the ESP32-C6 build (riscv32-esp-elf-gcc -Os, object files), to
#      compare with the figures before the change; left out if that compiler is not found
#   4. with a map (one with routing data and house numbers, for example hamburg.mmap):
#      mm_probe built with the address and undefined-behaviour sanitizers, run on a few
#      routes, frames, house numbers, names and failing reads with caches down to 3 KiB
#
# Everything is built in a temporary folder. Exit code 1 if a step fails.
# Environment: ESP_GCC (the ESP32-C6 compiler, default: the newest under ~/.espressif).
C=$(cd "$(dirname "$0")/.." && pwd)
MAP=$1
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
bad=0

echo "1. warnings"
for cc in gcc clang; do
    command -v $cc >/dev/null || { echo "   $cc: not installed, left out"; continue; }
    for f in minimap minimap_route minimap_nav; do
        $cc -std=c99 -O2 -Wall -Wextra -Wpedantic -c "$C/$f.c" -o /dev/null 2> "$TMP/warn" || bad=1
        if [ -s "$TMP/warn" ]; then sed "s/^/   $cc: /" "$TMP/warn" | head -20; bad=1; fi
    done
    echo "   $cc: $($cc -dumpversion) done"
done

echo "2. CMake builds"
for nav in ON OFF; do
    mkdir -p "$TMP/nav_$nav"
    if (cd "$TMP/nav_$nav" && cmake -DCMAKE_BUILD_TYPE=Release -DMINIMAP_NAV=$nav "$C" > cmake.log 2>&1 &&
        make > make.log 2>&1); then
        echo "   navigation $nav: $(cd "$TMP/nav_$nav" && ls mm_dump mm_render_ppm mm_route_test mm_nav_test mm_probe sdl_demo 2>/dev/null | tr '\n' ' ')"
        grep -i "warning" "$TMP/nav_$nav/make.log" | head -10 | sed 's/^/   /'
    else
        echo "   navigation $nav: BUILD FAILED"
        tail -15 "$TMP/nav_$nav/make.log" "$TMP/nav_$nav/cmake.log" 2>/dev/null | sed 's/^/   /'
        bad=1
    fi
done

echo "3. ESP32-C6 build (-Os): bytes of code, bytes of static RAM"
G=${ESP_GCC:-$(ls ~/.espressif/tools/riscv32-esp-elf/*/riscv32-esp-elf/bin/riscv32-esp-elf-gcc 2>/dev/null | tail -1)}
if [ -x "$G" ]; then
    for f in minimap minimap_route minimap_nav; do
        "$G" -Os -march=rv32imac_zicsr_zifencei -mabi=ilp32 -ffunction-sections -fdata-sections -std=c99 \
            -c "$C/$f.c" -o "$TMP/$f.o" || bad=1
        "${G%gcc}size" "$TMP/$f.o" | awk -v f=$f.c 'NR == 2 { printf "   %-16s %6d %5d\n", f, $1 + $2, $3 }'
    done
else
    echo "   riscv32-esp-elf-gcc not found, left out"
fi

if [ -n "$MAP" ]; then
    echo "4. sanitizers, $(basename "$MAP")"
    P="$TMP/mm_probe_san"
    if gcc -O1 -g -std=gnu99 -fsanitize=address,undefined -fno-sanitize-recover=all -I"$C" -o "$P" \
        "$C/tools/mm_probe.c" "$C/minimap.c" "$C/minimap_route.c" -lm 2> "$TMP/san_build"; then
        export ASAN_OPTIONS=detect_leaks=0          # the probe does not free its maps and caches
        # a view and requests in the middle of the map's first tiles with data
        "$TMP/nav_ON/mm_probe" numbers 0 "$MAP" list 2>/dev/null | awk -F'\t' 'NF > 2 { print $2, $3 }' |
            awk 'NR % 4000 == 1' | head -24 > "$TMP/pts"
        python3 - "$TMP/pts" "$MAP" > "$TMP/in" <<'EOF'
import sys, math, struct
bits = open(sys.argv[2], "rb").read(6)[5]
def ll(x, y):
    n = 1 << bits
    return x / n * 360 - 180, math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n))))
p = [ll(*map(int, l.split())) for l in open(sys.argv[1])]
for a, b in zip(p, p[1:]):
    print("R %.6f %.6f %.6f %.6f" % (a + b))
for a in p:
    for z in (13, 16, 18):
        print("V %.6f %.6f %d 240 280" % (a + (z,)))
EOF
        grep '^R' "$TMP/in" | cut -c3- > "$TMP/routes"
        grep '^V' "$TMP/in" | cut -c3- > "$TMP/views"
        run() { "$@" > "$TMP/out" 2> "$TMP/err" || { echo "   FAILED: ${*:2}"; head -5 "$TMP/err" | sed 's/^/   /'; bad=1; }; }
        for kb in 3 16 200; do
            run "$P" routes $kb "$MAP" < "$TMP/routes"
            run "$P" frames $kb 2 "$MAP" < "$TMP/views"
            MM_CASING=0 run "$P" frames $kb 2 "$MAP" < "$TMP/views"
        done
        run "$P" numbers 8 "$MAP"
        run "$P" numbers -1 "$MAP"
        run "$P" names "$MAP"
        run "$P" faults snap 8 "$MAP" 60
        head -4 "$TMP/routes" > "$TMP/routes4"
        run "$P" faults route 64 "$MAP" < "$TMP/routes4"
        echo "   $(wc -l < "$TMP/routes") routes and $(wc -l < "$TMP/views") views at 3, 16 and 200 KiB, house numbers, names, failing reads: done"
    else
        echo "   BUILD FAILED"; head -10 "$TMP/san_build" | sed 's/^/   /'; bad=1
    fi
fi

[ $bad = 0 ] && echo "build check passed" || echo "BUILD CHECK FAILED"
exit $bad

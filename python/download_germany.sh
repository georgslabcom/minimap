#!/usr/bin/env bash
# download_germany.sh - download every German state from Geofabrik (.osm.pbf + .poly outline)
# and convert each one to a minimap .mmap file.
#
#   ./download_germany.sh                         all 16 states
#   ./download_germany.sh hamburg bremen          only these (Geofabrik ids)
#   ./download_germany.sh --list                  show the states and their download links
#
# Drop it next to minimap_encode.py. Files go to $WORK_DIR (default ./germany):
#   germany/pbf/<state>-latest.osm.pbf, germany/poly/<state>.poly, germany/mmap/<state>.mmap
#
# Geofabrik's outlines of neighbouring states overlap. The outlines of ALL states are
# downloaded first and given to the encoder (--partition): every road, house number and place
# then goes to exactly one state, and roads join exactly at the borders, so routes can cross
# them. Encode neighbouring states from downloads of the same day.
#
# Run it again later: a state is downloaded only if Geofabrik has a newer file, and encoded
# only if its .pbf, an outline or the encode command changed (FORCE=1 encodes again anyway).
# States are done one after the other, which also keeps the load on Geofabrik's free server
# low.
#
# Needs: bash 4.4 or newer, curl, python3 with the encoder's packages (osmium, shapely, numpy).
# Large states take long and need a lot of RAM to encode (Bayern, Nordrhein-Westfalen,
# Baden-Wuerttemberg: several GB, tens of minutes). Note that most state maps are larger
# than the 2.94 MB 'map' partition of the ESP32-C6 demo.
set -uo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"

# ---------------------------------------------------------------- settings
BASE_URL="${BASE_URL:-https://download.geofabrik.de}"
PARENT="germany"                       # Geofabrik id of the country
REGION_PATH="europe/germany"           # its path on the server (used if the index is missing)
WORK_DIR="${WORK_DIR:-./germany}"

# The encode command. --coord-bits and --tile-level are fixed so that all states share one
# grid: then roads (and routes) join exactly at the state borders. Placeholders, replaced
# for every state:
#   {pbf} input .osm.pbf   {poly} region outline   {out} output .mmap   {id} state id
#   {polys} folder with the outlines of all states   {encoder} minimap_encode.py next to this script
ENCODE='python3 "{encoder}" "{pbf}" "{out}" --region-id "{id}" --poly "{poly}" --partition "{polys}" --coord-bits 25 --tile-level 13 --exclude service --addresses --addr-attach 200 --places --routing'

# used when Geofabrik's index (index-v1-nogeom.json) cannot be read
FALLBACK_STATES="baden-wuerttemberg bayern berlin brandenburg bremen hamburg hessen
mecklenburg-vorpommern niedersachsen nordrhein-westfalen rheinland-pfalz saarland sachsen
sachsen-anhalt schleswig-holstein thueringen"

# ---------------------------------------------------------------- helpers
log() { printf '%s %s\n' "$(date +%H:%M:%S)" "$*"; }

# download URL to FILE, only if the server's copy is newer; returns 0 if FILE is there
fetch() {
    local url=$1 file=$2
    local part="$file.part"
    rm -f "$part"
    local cond=()
    [ -s "$file" ] && cond=(-z "$file")
    if ! curl -fL --retry 3 --retry-delay 5 -R -sS "${cond[@]}" -o "$part" "$url"; then
        rm -f "$part"
        return 1
    fi
    if [ -s "$part" ]; then
        mv -f "$part" "$file"
        log "  downloaded $(basename "$file") ($(du -h "$file" | cut -f1))"
    else
        rm -f "$part"                  # not modified on the server: keep the local copy
        log "  $(basename "$file") is up to date"
    fi
    [ -s "$file" ]
}

md5_of() {
    if command -v md5sum >/dev/null; then md5sum "$1" | cut -d' ' -f1; else md5 -q "$1"; fi
}

# check FILE against URL.md5, if the server offers one
verify_md5() {
    local url=$1 file=$2 want
    want=$(curl -fsSL --retry 2 "$url.md5" 2>/dev/null | cut -d' ' -f1) || true
    if [ -z "$want" ]; then
        log "  (no .md5 on the server: not checked)"
        return 0
    fi
    if [ "$(md5_of "$file")" != "$want" ]; then
        log "  MD5 MISMATCH for $(basename "$file"): deleting it"
        rm -f "$file"
        return 1
    fi
    log "  MD5 ok"
}

# list "id pbf-url" of the states, from Geofabrik's index (or the fallback list)
list_states() {
    local index="$WORK_DIR/index-v1-nogeom.json"
    if fetch "$BASE_URL/index-v1-nogeom.json" "$index" >/dev/null 2>&1; then
        python3 - "$index" "$PARENT" <<'EOF' && return 0
import json, sys
features = json.load(open(sys.argv[1]))["features"]
rows = sorted((f["properties"]["id"], f["properties"]["urls"]["pbf"]) for f in features
              if f["properties"].get("parent") == sys.argv[2] and "pbf" in f["properties"].get("urls", {}))
if not rows:
    sys.exit(1)
for i, url in rows:
    print(i, url)
EOF
    fi
    log "Geofabrik index not readable: using the built-in list of states" >&2
    for s in $FALLBACK_STATES; do
        echo "$s $BASE_URL/$REGION_PATH/$s-latest.osm.pbf"
    done
}

# ---------------------------------------------------------------- main
mkdir -p "$WORK_DIR/pbf" "$WORK_DIR/poly" "$WORK_DIR/mmap" || exit 1
mapfile -t STATES < <(list_states)
if [ "${#STATES[@]}" -eq 0 ]; then
    log "no states found"; exit 1
fi
if [ "${1:-}" = "--list" ]; then
    printf '%s\n' "${STATES[@]}"; exit 0
fi
WANT=" $* "
[ $# -eq 0 ] && WANT=""
for w in "$@"; do
    printf '%s\n' "${STATES[@]}" | grep -q "^$w " || { log "unknown state '$w' (see --list)"; exit 1; }
done

ENCODER="$HERE/minimap_encode.py"
[ -f "$ENCODER" ] || { log "minimap_encode.py not found next to this script ($HERE)"; exit 1; }

# the outline of a state: next to its .pbf (old and new server layout), else the classic place
fetch_poly() {
    local id=$1 pbf_url=$2 u
    for u in "${pbf_url%/*}/$id.poly" "$BASE_URL/$REGION_PATH/$id.poly" "$BASE_URL/$REGION_PATH/$id/$id.poly"; do
        fetch "$u" "$WORK_DIR/poly/$id.poly" 2>/dev/null >/dev/null && return 0
    done
    return 1
}

# outlines of ALL states first: each state's encoding needs its neighbours' outlines
log "outlines of all states"
for row in "${STATES[@]}"; do
    id=${row%% *}
    [[ "$id" =~ ^[a-z0-9-]+$ ]] || continue
    if ! fetch_poly "$id" "${row#* }"; then
        log "no .poly file found for $id: without it the overlaps cannot be split, stopping"
        exit 1
    fi
done
POLYS="$WORK_DIR/poly"
newest_poly=$(ls -t "$POLYS"/*.poly | head -1)

failed=()
summary=()
for row in "${STATES[@]}"; do
    id=${row%% *}
    pbf_url=${row#* }
    [ -n "$WANT" ] && [[ "$WANT" != *" $id "* ]] && continue
    if [[ ! "$id" =~ ^[a-z0-9-]+$ ]]; then  # ids go into a shell command: allow plain names only
        log "skipping unexpected id '$id'"; continue
    fi
    log "== $id"
    pbf="$WORK_DIR/pbf/$id-latest.osm.pbf"
    poly="$POLYS/$id.poly"
    out="$WORK_DIR/mmap/$id.mmap"

    old_pbf_time=$( [ -f "$pbf" ] && stat -c %Y "$pbf" 2>/dev/null || stat -f %m "$pbf" 2>/dev/null || echo 0 )
    if ! fetch "$pbf_url" "$pbf"; then
        log "  download of $pbf_url failed"; failed+=("$id"); continue
    fi
    new_pbf_time=$(stat -c %Y "$pbf" 2>/dev/null || stat -f %m "$pbf")
    if [ "$new_pbf_time" != "$old_pbf_time" ] && ! verify_md5 "$pbf_url" "$pbf"; then
        failed+=("$id"); continue
    fi

    cmd=${ENCODE//\{encoder\}/$ENCODER}
    cmd=${cmd//\{pbf\}/$pbf}
    cmd=${cmd//\{polys\}/$POLYS}
    cmd=${cmd//\{poly\}/$poly}
    cmd=${cmd//\{out\}/$out.part}
    cmd=${cmd//\{id\}/$id}
    if [ "${FORCE:-0}" != 1 ] && [ -s "$out" ] && [ "$out" -nt "$pbf" ] && [ "$out" -nt "$newest_poly" ] &&
       [ "$(cat "$out.cmd" 2>/dev/null)" = "$cmd" ]; then
        log "  $(basename "$out") is up to date ($(du -h "$out" | cut -f1))"
        summary+=("$id $(du -k "$out" | cut -f1) KiB (unchanged)")
        continue
    fi
    log "  encoding: $cmd"
    t0=$(date +%s)
    if eval "$cmd"; then
        mv -f "$out.part" "$out"
        printf '%s' "$cmd" > "$out.cmd"      # encoded with this command (re-encode if it changes)
        dt=$(( $(date +%s) - t0 ))
        log "  wrote $out ($(du -h "$out" | cut -f1)) in ${dt} s"
        summary+=("$id $(du -k "$out" | cut -f1) KiB (${dt} s)")
    else
        rm -f "$out.part"
        log "  encoding $id FAILED"; failed+=("$id")
    fi
done

echo
log "summary:"
for s in ${summary[@]+"${summary[@]}"}; do echo "  $s"; done
if [ ${#failed[@]} -gt 0 ]; then
    log "failed: ${failed[*]}"
    exit 1
fi
log "all done: $WORK_DIR/mmap"

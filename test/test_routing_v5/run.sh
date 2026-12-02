#!/bin/sh
# Builds the V5 routing dump twice - path fields as int and as the int16_t the
# firmware ships - and requires byte-identical output. Run from anywhere.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
J=$(cd "$HERE/../.." && pwd)
STUBS="$J/test/test_routing_og/stubs"
OUT=${TMPDIR:-/tmp}/paths_dump_v5
mkdir -p "$OUT"
# The router is compiled through a symlink so its own directory's headers
# (States.h, NetManager.h, ...) lose to the stubs in include order.
ln -sf "$J/src/routing/NetsToChipConnections.cpp" "$OUT/router_v5.cpp"
ln -sf "$J/src/routing/RouteSafety.cpp" "$OUT/routesafety.cpp"
# connectionNamesX, straight from the firmware source (see paths_dump.cpp).
awk '/^const char\* const connectionNamesX\[12\]\[16\] = \{/{f=1} f{print} f&&/^ *\};/{exit}' \
    "$J/src/routing/MatrixState.cpp" > "$OUT/connection_names_x.inc"
[ -s "$OUT/connection_names_x.inc" ] || { echo "could not find connectionNamesX in MatrixState.cpp"; exit 1; }
build() {  # $1 = storage type, $2 = output binary
    g++ -std=c++17 -O1 -DJL_PATH_INT="$1" -include config.h -include "$HERE/v5_stubs.h" \
        -I "$STUBS" -I "$OUT" -I "$J/src/routing" -I "$J/src" -I "$J/src/sensing" \
        -o "$2" \
        "$HERE/paths_dump.cpp" "$OUT/router_v5.cpp" "$OUT/routesafety.cpp" \
        "$J/src/boards/board.cpp" "$J/src/boards/og/board_og.cpp" "$J/src/boards/v5/board_v5.cpp" \
        2> "$OUT/build.log" || { grep -E "error|Undefined|\"_" "$OUT/build.log" | head -30; exit 1; }
}
build int     "$OUT/dump_int"
build int16_t "$OUT/dump_i16"
fail=0
#          iters seed maxBridges rowBias stack
for args in "3000 1 12 60 2" "3000 2 8 75 2" "2000 3 24 60 0" "2000 4 40 50 3"; do
    HIDE_WIDTH=1 "$OUT/dump_int" $args > "$OUT/int.txt"
    HIDE_WIDTH=1 "$OUT/dump_i16" $args > "$OUT/i16.txt"
    if cmp -s "$OUT/int.txt" "$OUT/i16.txt"; then
        echo "same : $args : $(tail -1 "$OUT/i16.txt")"
    else
        echo "DIFF : $args"; diff "$OUT/int.txt" "$OUT/i16.txt" | head -5; fail=1
    fi
done
"$OUT/dump_i16" 1 1 1 | head -1
exit $fail

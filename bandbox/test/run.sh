#!/bin/sh
# Host test of md400_bandbox.c against the reference frame builders of
# bandbox-midi-bridge (https://github.com/lucanenni/bandbox-midi-bridge).
# Usage: bandbox/test/run.sh <path to a bandbox-midi-bridge checkout>
set -e
BRIDGE="${1:?usage: run.sh <bandbox-midi-bridge checkout>}"
HERE="$(cd "$(dirname "$0")" && pwd)"
SRC="$HERE/../../apps/spp_and_le/examples/trans_data"
LIB="$BRIDGE/libraries/BridgeCore/src"
OUT="${TMPDIR:-/tmp}/nexfoot-bandbox-test"; mkdir -p "$OUT"
# the test expects the cards view on PRESET: build it with the canvas off
cc -DBB_USE_CANVAS=0 -c -Wall -Wextra -Wno-unused-parameter -I "$HERE/stub" -I "$SRC" "$SRC/md400_bandbox.c" -o "$OUT/bb.o"
c++ -std=c++17 -I "$HERE/stub" -I "$SRC" -I "$LIB" "$HERE/test.cpp" "$OUT/bb.o" -o "$OUT/t"
"$OUT/t" | grep -v '^\[MD400'

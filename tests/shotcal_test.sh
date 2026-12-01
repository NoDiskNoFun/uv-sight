#!/bin/sh
# Compiles the shot threshold calibration math of sketch.ino on the host and runs its test.
set -e
here=$(cd "$(dirname "$0")" && pwd)
out=${TMPDIR:-/tmp}/shotcal_test.$$
mkdir -p "$out"
awk '/>>> shotcal/{on=1;next} /<<< shotcal/{on=0} on' "$here/../sketch.ino" > "$out/shotcal_extract.h"
test -s "$out/shotcal_extract.h" || { echo "shotcal block not found in sketch.ino"; exit 1; }
g++ -std=c++11 -Wall -Wextra -I"$out" -o "$out/shotcal_test" "$here/shotcal_test.cpp"
"$out/shotcal_test"
rm -rf "$out"

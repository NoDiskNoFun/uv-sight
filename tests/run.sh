#!/bin/sh
# Compiles the pure-math parts of sketch.ino on the host and runs their tests: every block between
# ">>> <name>" and "<<< <name>" markers is cut out into <name>_extract.h and tested by tests/<name>_test.cpp.
set -e
here=$(cd "$(dirname "$0")" && pwd)
out=${TMPDIR:-/tmp}/anchored_tests.$$
mkdir -p "$out"
for name in shotcal batmath; do
  awk -v n="$name" '$0 ~ ">>> " n {on=1;next} $0 ~ "<<< " n {on=0} on' "$here/../sketch.ino" > "$out/${name}_extract.h"
  test -s "$out/${name}_extract.h" || { echo "$name block not found in sketch.ino"; exit 1; }
  g++ -std=c++11 -Wall -Wextra -I"$out" -o "$out/${name}_test" "$here/${name}_test.cpp"
  "$out/${name}_test"
done
rm -rf "$out"

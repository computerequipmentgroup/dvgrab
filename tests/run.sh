#!/bin/sh
# Build and run the standalone tests.  They need only a C++ compiler (no
# libraw1394 / libiec61883), so they also run on macOS and on a build box
# without FireWire.  Usage: tests/run.sh [seed]
set -e
cd "$(dirname "$0")"
CXX=${CXX:-c++}
OUT=${TMPDIR:-/tmp}/test_dif_align.$$
trap 'rm -f "$OUT"' EXIT
$CXX ${CXXFLAGS:--O2 -g -Wall -Wextra} -o "$OUT" test_dif_align.cc ../dif_align.cc
"$OUT" "$@"

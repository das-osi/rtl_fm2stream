#!/bin/bash
# Logic test of the stereo decoder (tools/logic_test.c): no stick, no recording, half a minute.
set -e
cd "$(dirname "$0")/.."
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
${CC:-cc} -O3 -ffast-math -Wall -Wextra -Isrc -o "$T/logic_test" tools/logic_test.c src/side.c src/stereo.c src/fft.c src/fir.c -lm
"$T/logic_test"

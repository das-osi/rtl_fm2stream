#!/bin/bash
# Stereo separation / distortion test with a synthetic signal (no stick needed).
#
#   tools/stereo_test.sh [build/rtl_fm2stream] [IF bandwidths...]
#
# Generates a 1 kHz left-only test signal at 80 % modulation (and a mono one at
# 100 %), streams it through the server at each IF bandwidth and prints
# separation, THD+N and harmonics. Needs python3 with numpy and the "flac"
# command line decoder.
set -e
BIN=${1:-build/rtl_fm2stream}; shift || true
BWS=${*:-"250 200 150"}
T=$(mktemp -d); trap 'rm -rf "$T"; pkill -P $$ 2>/dev/null || true' EXIT
cd "$(dirname "$0")/.."
python3 tools/synth_mpx.py "$T/left.bin" --mode left1k --level 0.8 > /dev/null
python3 tools/synth_mpx.py "$T/mono.bin" --mode mono1k --level 1.0 > /dev/null
capture() {   # capture OUT.wav FILE.bin IF
	local port=$((3000 + RANDOM % 1000))
	"$BIN" --port "$port" --file "$2" --if-bw "$3" > "$T/server.log" 2>&1 & local pid=$!
	sleep 0.5
	curl -s -m 5 -o "$T/cap.flac" "http://127.0.0.1:$port/stream/100.0.flac" || true
	kill $pid 2>/dev/null; wait $pid 2>/dev/null || true
	flac -d -f -s -o "$1" "$T/cap.flac"
}
for bw in $BWS; do
	capture "$T/left_$bw.wav" "$T/left.bin" "$bw"; capture "$T/mono_$bw.wav" "$T/mono.bin" "$bw"
	echo "IF $bw kHz:"; python3 tools/measure.py "$T/left_$bw.wav" "$T/mono_$bw.wav" | sed 's/^/  /'
done

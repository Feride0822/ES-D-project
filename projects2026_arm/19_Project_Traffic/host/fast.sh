#!/usr/bin/env sh
# FAST MODE: the traffic project without Wokwi.  Builds fast.c with the PC's
# compiler, runs it, opens the station on it; closing the station stops both.
set -e
cd "$(dirname "$0")"
bin="${TMPDIR:-/tmp}/traffic_fast"
gcc -std=c11 -O2 -Wall -Wextra -I.. -I../../_lib -o "$bin" fast.c \
    ../app.c ../sim.c ../ctrl.c ../ui.c \
    ../../_lib/oled.c ../../_lib/kbd.c ../../_lib/keys.c ../../_lib/proto.c ../../_lib/mirror.c
"$bin" &
board=$!
trap 'kill $board 2>/dev/null' EXIT INT TERM
sleep 1
kill -0 $board           # it could not start (port 4001 busy): stop here
cd ../../..
uv run tools/station/station.py --view traffic --port socket://localhost:4001

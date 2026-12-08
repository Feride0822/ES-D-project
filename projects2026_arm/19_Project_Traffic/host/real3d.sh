#!/usr/bin/env sh
# The intersection in a native 3D window.  Builds fast.c (the traffic code on
# this PC), runs it and opens real3d.py; closing the window stops both.
# The first run downloads Panda3D.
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
uv run --with panda3d python projects2026_arm/19_Project_Traffic/host/real3d.py "$@"

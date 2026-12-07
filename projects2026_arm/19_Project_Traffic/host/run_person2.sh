#!/usr/bin/env sh
set -eu
cd "$(dirname "$0")"

tmp="${TMPDIR:-/tmp}/traffic-person2-test-$$"
trap 'rm -f "$tmp"' EXIT HUP INT TERM

cc -std=c11 -O2 -Wall -Wextra -Werror \
    -Istubs -I../../_lib -I.. \
    ../app.c ../ctrl.c stubs/sim.c stubs/ui.c test_person2.c \
    -o "$tmp"
"$tmp"

#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
d=.pio/lacf_host
mkdir -p "$d"
c=lib/LacfFrame/src
n=lib/native_aprs/src
for unit in hb3 hbc hbi; do
    gcc -std=c99 -O2 -Wall -Wno-unused-function -DHB_FAST -I"$c" -c "$c/$unit.c" -o "$d/$unit.o"
done
g++ -std=c++17 -O2 -Wall -Wextra -Werror -I"$c" -I"$n" test/lacf_host/test.cpp \
    "$n/lacf_tracker.cpp" "$n/lacf_frame.cpp" "$n/native_aprs.cpp" "$n/rxt_protocol.cpp" \
    "$d/hb3.o" "$d/hbc.o" "$d/hbi.o" -o "$d/check"
"$d/check"

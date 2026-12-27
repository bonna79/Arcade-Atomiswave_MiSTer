#!/bin/bash
# run_track.sh [fields]: build and run the trackballs' bench (tb_track.cpp on rtl/aw_track.sv) in ~/build_aw/track
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/track}
mkdir -p $B
verilator --cc --exe --build -j 0 -O2 -Wall -Wno-fatal -Wno-DECLFILENAME --top-module aw_track -Mdir $B/obj $R/aw_track.sv $S/tb_track.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -40; exit 1; }
grep -E "%Warning" $B/build.log | head -10
$B/obj/Vaw_track "$@"

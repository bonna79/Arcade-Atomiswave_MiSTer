#!/bin/bash
# run_touch.sh [fields]: build and run the touch panel's bench (tb_touch.cpp on rtl/aw_touch.sv) in ~/build_aw/touch
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/touch}
mkdir -p $B
verilator --cc --exe --build -j 0 -O2 -Wall -Wno-fatal -Wno-DECLFILENAME --top-module aw_touch -Mdir $B/obj $R/aw_touch.sv $S/tb_touch.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -40; exit 1; }
grep -E "%Warning" $B/build.log | head -10
$B/obj/Vaw_touch "$@"

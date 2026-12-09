#!/bin/bash
# run_scan.sh: build and run tb_scan.cpp, the scan-out's Flip screen (rtl/aw2d_scanout.sv), in ~/build_aw/scan.
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/scan}
mkdir -p $B
verilator --cc --exe --build -j 0 -O3 --sv -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL --top-module aw2d_scanout -Mdir $B/obj -CFLAGS -O2 $R/aw2d_scanout.sv $S/tb_scan.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -40; exit 1; }
$B/obj/Vaw2d_scanout

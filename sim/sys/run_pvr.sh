#!/bin/bash
# run_pvr.sh <dump.bin> <out.ppm> [options]: build (once; NOBUILD=1 skips) and run the PowerVR2 glue bench (tb_pvr.cpp)
# VG: extra Verilator options (VG="-GURGW=7'd8": the list builder's writes urgent at the arbiter); VJ: compile jobs.
# in ~/build_aw/pvr: a captured frame (../work/awprof/tool AWD2 dump) played through rtl/holly_pvr.sv as a game would.
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/pvr}
mkdir -p $B
if [ -z "$NOBUILD" ]; then
verilator --cc --exe --build -j ${VJ:-0} -O3 --sv ${VG:-} -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM --top-module tb_pvr_top -Mdir $B/obj -CFLAGS -I$S/../common -CFLAGS -O2 $R/aw_pkg.sv $R/bg_bias.sv $R/holly_pvr.sv $R/ta_fifo.sv $R/aw2d_lb.sv $R/aw2d_wcomb.sv $R/aw2d_core.sv $R/aw2d_tex.sv $R/aw2d_fbw.sv $R/aw2d_rttw.sv $R/aw2d_scanout.sv $R/aw2d_ddrarb.sv $S/tb_pvr_top.sv $S/tb_pvr.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -40; exit 1; }
fi
$B/obj/Vtb_pvr_top "$@"

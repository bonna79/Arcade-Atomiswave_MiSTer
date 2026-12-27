#!/bin/bash
# run_dma.sh: build and run the Maple / G2 DMA / I/O register bench (tb_dma.cpp) in ~/build_aw/dma. Argument: rounds.
# DBGG2=1: the debug build's slow G2 bus (holly_g2dma.sv, AW_DBGG2), done after 240 clocks a 32 bytes.
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/dma}
mkdir -p $B
verilator --cc --exe --build -j 0 -O2 --sv -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL --top-module tb_dma_top -Mdir $B/obj -CFLAGS -I$S/../common ${DBGG2:+-DAW_DBGG2 -CFLAGS -DAW_DBGG2} $R/aw_pkg.sv $R/holly_maple.sv $R/holly_g2dma.sv $R/aw_io.sv $R/aw2d_ddrarb.sv $S/tb_dma_top.sv $S/tb_dma.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -40; exit 1; }
grep -E "%Warning" $B/build.log | grep -v PINCONNECTEMPTY | head -20
$B/obj/Vtb_dma_top "$@"

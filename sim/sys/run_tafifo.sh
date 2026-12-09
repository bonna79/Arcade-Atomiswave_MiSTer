#!/bin/bash
# run_tafifo.sh [clocks] [seed]: build and run the tile accelerator FIFO's bench (tb_tafifo.cpp: rtl/ta_fifo.sv) in
# ~/build_aw/tafifo, with the core's parameters or small ones (SMALL=1: a ring of 16 bursts, to fill it and wrap);
# LB=n: bursts of 2^n beats (default 3).
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
L=${LB:-3}
if [ -n "$SMALL" ]; then B=~/build_aw/tafifo_s$L; G="-GFB=$((L+4)) -GBB=$((L+3)) -GRB=4 -GLB=$L"; RB=4; else B=~/build_aw/tafifo$L; G="-GRB=$((17-L)) -GLB=$L"; RB=$((17-L)); fi
mkdir -p $B
verilator --cc --exe --build -j ${VJ:-0} -O2 --sv $G "-GBASE=26'h3440000" -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM --top-module ta_fifo -Mdir $B/obj -CFLAGS "-O2 -DRINGB=$RB -DLB=$L" $R/ta_fifo.sv $S/tb_tafifo.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A4 $B/build.log | head -40; exit 1; }
grep -E "%Warning" -A2 $B/build.log | grep -v -E "PINCONNECTEMPTY|BLKSEQ" | head -24
cd $B && ./obj/Vta_fifo "$@"

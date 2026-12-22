#!/bin/bash
# run_fsca.sh: rtl/sh4_fsca.sv (FSCA's sines, beside the CPU) against rtl/fsca_unit.sv (the register device it replaces):
# every angle as FSCA loads it (sine, cosine), then random loads (repeats, lone cosines, gaps, answers left waiting)
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/fsca}
mkdir -p $B
cp $R/fsca_quarter.hex $B/
verilator --binary -j 0 -O3 --timing -Wno-fatal -Wno-lint -Wno-style --top-module tb_fsca -Mdir $B/obj $R/fsca_unit.sv $R/sh4_fsca.sv $S/tb_fsca.sv > $B/build.log 2>&1 || { grep -E "%Error" -A3 $B/build.log | head -40; exit 1; }
cd $B && ./obj/Vtb_fsca

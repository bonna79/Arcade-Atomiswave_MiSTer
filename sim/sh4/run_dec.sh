#!/bin/bash
# run_dec.sh: every 16-bit opcode through the SH-4 core, one reset each (tb_dec.cpp on trace_top.sv). Writes
# $BDIR/dec.txt: "<opcode> <0 retired | 1 exception | -1 neither> <cause> <pc>". Compare with the opcodes a game
# executes (the profiler's "opcodes" in <game>.summary.json).
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl/sh4
B=${BDIR:-~/build_aw/sh4_dec}
mkdir -p $B
SRC="$(ls $R/*_pkg.sv) $R/../sh4_fpu.sv $R/../sh4_fvec.sv $R/../sh4_dpu.sv $(ls $R/*.sv | grep -v _pkg.sv)"
verilator --cc --exe --build -j 0 -O3 --sv --timescale 1ns/1ps -Wno-fatal -Wno-lint -Wno-style \
	$S/hs3/verilator_waivers.vlt --top-module trace_top -Mdir $B/obj -CFLAGS "-O2 -I$S" \
	$SRC $S/trace_top.sv $S/tb_dec.cpp > $B/build.log 2>&1 || { grep -E '%Error|error' -A3 $B/build.log | head -40; exit 1; }
cd $B && ./obj/Vtrace_top > dec.txt; awk '{print $2,$3}' dec.txt | sort | uniq -c

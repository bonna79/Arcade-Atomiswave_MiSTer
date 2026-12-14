#!/bin/bash
# run_divirq.sh [options]: libgcc's divide with interrupts at random clocks through the SH-4 core (tb_divirq.cpp on trace_top.sv).
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl/sh4
B=${BDIR:-~/build_aw/sh4_divirq}
mkdir -p $B
SRC="$(ls $R/*_pkg.sv) $R/../sh4_fpu.sv $R/../sh4_fvec.sv $R/../sh4_dpu.sv $(ls $R/*.sv | grep -v _pkg.sv)"
[ -z "$NOBUILD" ] && {
verilator --cc --exe --build -j 0 -O3 --sv --timescale 1ns/1ps -Wno-fatal -Wno-lint -Wno-style \
	$S/hs3/verilator_waivers.vlt --top-module trace_top -Mdir $B/obj -CFLAGS "-O2 -I$S" \
	$SRC $S/trace_top.sv $S/tb_divirq.cpp > $B/build.log 2>&1 || { grep -E '%Error|error' -A3 $B/build.log | head -40; exit 1; }; }
$B/obj/Vtrace_top "$@"

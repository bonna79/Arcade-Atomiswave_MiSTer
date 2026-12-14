#!/bin/bash
# run_hs3tb.sh: HS3's own core testbench (sim/sh4/hs3/cpu_core_tb.sv, 122 tests) on the SH-4 port's sources
# (rtl/sh4). Needs Verilator's timing mode, so g++ 10 (C++20 coroutines). Build in $BDIR (default ~/build_aw/sh4_hs3tb).
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl/sh4
B=${BDIR:-~/build_aw/sh4_hs3tb}
mkdir -p $B
SRC="$(ls $R/*_pkg.sv) $R/../sh4_fpu.sv $R/../sh4_fvec.sv $R/../sh4_dpu.sv $(ls $R/*.sv | grep -v _pkg.sv)"
verilator --binary -j 0 -O3 --sv --timescale 1ns/1ps -Wno-PINMISSING $S/hs3/verilator_waivers.vlt --top-module cpu_core_tb -Mdir $B/obj \
	-MAKEFLAGS "CXX=g++-10 LINK=g++-10" -CFLAGS "-std=gnu++20 -fcoroutines" \
	$SRC $S/hs3/cpu_core_tb.sv > $B/build.log 2>&1 || { grep -E '%Error' -A3 $B/build.log | head -30; exit 1; }
cd $B && ./obj/Vcpu_core_tb > $B/run.txt 2>&1
echo "exit $?"
echo "late-select notes: $(grep -c "NOTE nx_read" $B/run.txt)"
grep -E "^====|FAIL|Fatal|PASS" $B/run.txt | tail -6

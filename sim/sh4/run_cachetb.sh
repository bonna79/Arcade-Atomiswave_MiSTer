#!/bin/bash
# run_cachetb.sh [-v]: build the SH-4 cache and peripheral checks (tb_cache.cpp on cpu_top.sv: the whole CPU,
# rtl/sh4/sh4_cpu.sv) into $BDIR (default ~/build_aw/sh4_cachetb) and run them.
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl/sh4
B=${BDIR:-~/build_aw/sh4_cachetb}
mkdir -p $B
cp $R/../fsca_quarter.hex $B/
SRC="$(ls $R/*_pkg.sv) $R/../sh4_fpu.sv $R/../sh4_fvec.sv $R/../sh4_dpu.sv $R/../sh4_fsca.sv $(ls $R/*.sv | grep -v _pkg.sv)"
verilator --cc --exe --build -j 0 -O3 --sv --timescale 1ns/1ps -Wno-fatal -Wno-lint -Wno-style \
	$S/hs3/verilator_waivers.vlt --top-module cpu_top -Mdir $B/obj -CFLAGS "-O2 -I$S/../../../ref/skmp_fpu" \
	$SRC $S/cpu_top.sv $S/tb_cache.cpp > $B/build.log 2>&1 || { grep -E '%Error|error' -A3 $B/build.log | head -40; exit 1; }
cd $B && ./obj/Vcpu_top "$@" | grep -v 'NOTE nx_read late-select'

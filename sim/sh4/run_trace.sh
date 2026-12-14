#!/bin/bash
# run_trace.sh <trace.sh4trace.bin> [tb_trace options]: build the SH-4 trace bench (rtl/sh4 + trace_top.sv +
# tb_trace.cpp) into $BDIR (default ~/build_aw/sh4_trace) and run it on a trace. NOBUILD=1 skips the build.
# FSCA's table: $FSCA (default ~/awprof/sh4t/fsca.bin, made by tools/sh4_fsca/mkfsca.py), passed when it exists.
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl/sh4
B=${BDIR:-~/build_aw/sh4_trace}
mkdir -p $B
if [ -z "$NOBUILD" ]; then
	SRC="$(ls $R/*_pkg.sv) $R/../sh4_fpu.sv $R/../sh4_fvec.sv $R/../sh4_dpu.sv $(ls $R/*.sv | grep -v _pkg.sv)"
	verilator --cc --exe --build -j 0 -O3 --sv ${VDEFS:-} --timescale 1ns/1ps -Wno-fatal -Wno-lint -Wno-style \
		$S/hs3/verilator_waivers.vlt --top-module trace_top -Mdir $B/obj -CFLAGS "-O2 -I$S/../../../ref/skmp_fpu" \
		$SRC $S/trace_top.sv $S/tb_trace.cpp > $B/build.log 2>&1 || { grep -E '%Error' -A3 $B/build.log | head -40; exit 1; }
fi
F=${FSCA:-~/awprof/sh4t/fsca.bin}
if [ -f "$F" ]; then $B/obj/Vtrace_top "$@" -fsca "$F"; else $B/obj/Vtrace_top "$@"; fi

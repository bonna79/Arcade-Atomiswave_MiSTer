#!/bin/bash
# run_dpu.sh [cases a kind] [seed]: build and run tb_dpu (rtl/sh4_dpu.sv against the PC's doubles) in $BDIR
# (default ~/build_aw/sh4_dpu)
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
B=${BDIR:-~/build_aw/sh4_dpu}
mkdir -p $B
verilator --cc --exe --build -j 0 -O3 --sv -Wno-fatal -Wno-lint -Wno-style --top-module sh4_dpu -Mdir $B/obj \
	-CFLAGS "-O2 -msse2" $S/../../rtl/sh4_dpu.sv $S/tb_dpu.cpp > $B/build.log 2>&1 || { grep -E '%Error|error' -A3 $B/build.log | head -40; exit 1; }
$B/obj/Vsh4_dpu "$@"

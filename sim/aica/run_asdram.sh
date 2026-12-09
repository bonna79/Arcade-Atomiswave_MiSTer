#!/bin/bash
# run_asdram.sh: build and run the sound RAM SDRAM controller's bench (tb_asdram.cpp: rtl/aica_sdram.sv, the chip in
# sim/common/sdram_model.h) in ~/build_aw/asdram. Arguments: [clocks] [seed] [-busyarm]
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/asdram}
mkdir -p $B
verilator --cc --exe --build -j ${VJ:-0} -O2 --sv -GINIT_WAIT=200 -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM --top-module aica_sdram -Mdir $B/obj -CFLAGS "-I$S/../common -O2" $R/aica_sdram.sv $S/tb_asdram.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A4 $B/build.log | head -40; exit 1; }
grep -E "%Warning" -A2 $B/build.log | grep -v -E "PINCONNECTEMPTY|BLKSEQ" | head -24
cd $B && ./obj/Vaica_sdram "$@"

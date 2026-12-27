#!/bin/bash
# run_dsp.sh [args...]: builds the DSP bench (rtl/aica_dsp.sv against dsp_model.h) in WSL (~/build_aw/aica_dsp) and
# runs it (tb_dsp.cpp: random programs, or -trace <an AICA trace> for a game's)
set -e
R=/mnt/c/repos/atomiswave-mister/mister
B=${BDIR:-~/build_aw/aica_dsp}
mkdir -p $B
export PATH=~/tools/oss-cad-suite/bin:$PATH
if [ -z "$NOBUILD" ]; then
verilator --cc --exe --build -j 8 -O3 -Wno-fatal -Wno-WIDTH --top-module aica_dsp -Mdir $B -I$R/rtl \
  -CFLAGS "-O2 -std=gnu++17 -I$R/sim/aica" $R/rtl/aica_dsp.sv $R/sim/aica/tb_dsp.cpp \
  > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -60; exit 1; }
fi
$B/Vaica_dsp "$@"

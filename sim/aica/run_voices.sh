#!/bin/bash
# run_voices.sh <trace.bin> [args...]: builds the voice engine bench in WSL (~/build_aw/aica_voices) and runs it
# (VOICES=<file>: another aica_voices.sv, e.g. an older one).
set -e
R=/mnt/c/repos/atomiswave-mister/mister
B=${BDIR:-~/build_aw/aica_voices}
mkdir -p $B
export PATH=~/tools/oss-cad-suite/bin:$PATH
if [ -z "$NOBUILD" ]; then
verilator --cc --exe --build -j 8 -O3 -Wno-fatal -Wno-WIDTH +define+AW_DSP --top-module aica_voices -Mdir $B -I$R/rtl \
  -CFLAGS "-O2 -std=gnu++17 -I$R/sim/aica" \
  $R/rtl/bram_be.sv ${VOICES:-$R/rtl/aica_voices.sv} $R/rtl/aica_vregs.sv $R/rtl/aica_vdp.sv $R/rtl/aica_vstep.sv $R/sim/aica/tb_voices.cpp \
  > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -60; exit 1; }
fi
$B/Vaica_voices "$@"

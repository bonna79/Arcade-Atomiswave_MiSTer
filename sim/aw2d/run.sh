#!/bin/bash
# run.sh [args...]: builds the 2D tile core's bench in WSL (~/build_aw/aw2d) and runs it. See tb_core.cpp for the arguments.
set -e
R=/mnt/c/repos/atomiswave-mister/mister
B=${BDIR:-~/build_aw/aw2d}
mkdir -p $B
export PATH=~/tools/oss-cad-suite/bin:$PATH
if [ -z "$NOBUILD" ]; then
verilator --cc --exe --build -j ${VJ:-8} -O3 -Wno-fatal -Wno-WIDTH --public-flat-rw --top-module aw2d_core -Mdir $B \
  -CFLAGS "-O2 -std=c++17" \
  $R/rtl/aw2d_tex.sv $R/rtl/aw2d_core.sv $R/sim/aw2d/tb_core.cpp \
  > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -60; exit 1; }
fi
$B/Vaw2d_core "$@"

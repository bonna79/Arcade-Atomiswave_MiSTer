#!/bin/bash
# run_lb.sh [args...]: builds the list builder's bench in WSL (~/build_aw/aw2d_lb) and runs it. See tb_lb.cpp for the arguments.
set -e
R=/mnt/c/repos/atomiswave-mister/mister
B=${BDIR:-~/build_aw/aw2d_lb}
mkdir -p $B
export PATH=~/tools/oss-cad-suite/bin:$PATH
if [ -z "$NOBUILD" ]; then
verilator --cc --exe --build -j ${VJ:-8} -O3 -Wno-fatal -Wno-WIDTH --public-flat-rw --top-module aw2d_lb -Mdir $B \
  -CFLAGS "-O2 -std=c++17 -I$R/sim/aw2d" \
  $R/rtl/aw2d_lb.sv $R/sim/aw2d/tb_lb.cpp \
  > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -60; exit 1; }
fi
$B/Vaw2d_lb "$@"

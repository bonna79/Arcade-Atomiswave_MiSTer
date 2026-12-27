#!/bin/bash
# run_aw.sh <game.aw> [options]: build (once; NOBUILD=1 skips) and run the whole machine (tb_aw.cpp on rtl/aw_sys.sv) in
# ~/build_aw/aw. See tb_aw.cpp for the options. VDEFS=+define+AW_MAIN_SDRAM: main RAM in SDRAM (sim/common/sdram_model.h);
# VDEFS=+define+AW_SND_SDRAM: sound RAM there (rtl/aica_sdram.sv).
export PATH=~/tools/oss-cad-suite/bin:$PATH
S=$(cd "$(dirname "$0")" && pwd)
R=$S/../../rtl
B=${BDIR:-~/build_aw/aw}
mkdir -p $B
if [ -z "$NOBUILD" ]; then
SH4="$(ls $R/sh4/*_pkg.sv) $R/sh4_fpu.sv $R/sh4_fvec.sv $R/sh4_dpu.sv $R/sh4_fsca.sv $(ls $R/sh4/*.sv | grep -v _pkg.sv | tr '\n' ' ')"
cp $R/fsca_quarter.hex $B/
verilator --cc --exe --build -j ${VJ:-0} -O3 --sv ${VDEFS:-} --timescale 1ns/1ps -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTH \
	$S/../sh4/hs3/verilator_waivers.vlt -I$R --top-module tb_aw_top -Mdir $B/obj \
	-CFLAGS -I$S/../common -CFLAGS -O2 -CFLAGS -std=c++17 $(case "$VDEFS" in *AW_MAIN_SDRAM*) echo -CFLAGS -DAW_MAIN_SDRAM;; *AW_SND_SDRAM*) echo -CFLAGS -DAW_SND_SDRAM;; esac) \
	$R/aw_pkg.sv $SH4 $R/afifo.sv $R/sh4_l2.sv $R/cpu_bridge.sv $R/aw_bus.sv \
	$R/holly_sb.sv $R/holly_ch2.sv $R/holly_maple.sv $R/holly_g2dma.sv $R/aw_cart.sv $R/aw_io.sv \
	$R/bg_bias.sv $R/holly_pvr.sv $R/ta_fifo.sv $R/vram_snap.sv $R/dbg_log.sv $R/aw2d_lb.sv $R/aw2d_wcomb.sv $R/aw2d_core.sv $R/aw2d_tex.sv $R/aw2d_fbw.sv $R/aw2d_rttw.sv $R/aw2d_scanout.sv \
	$R/bram_be.sv $R/aica_wcache.sv $R/aica_dsp.sv $R/aica_top.sv $R/aica_arm.sv $R/aica_intc.sv $R/aica_voices.sv $R/aica_vdp.sv $R/aica_vstep.sv $R/aica_vregs.sv \
	$R/aw2d_ddrarb.sv $R/sdram_main.sv $R/aica_sdram.sv $R/aw_nvram.sv $R/aw_touch.sv $R/aw_sys.sv $S/tb_aw_top.sv $S/tb_aw.cpp > $B/build.log 2>&1 || { grep -E "%Error|error:" -A3 $B/build.log | head -40; exit 1; }
fi
cd $B && ./obj/Vtb_aw_top "$@"

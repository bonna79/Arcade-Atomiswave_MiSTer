#!/bin/bash
# pvr_all.sh: every frame dump (~/awprof/dumps, dumps_ab) through the PowerVR2 glue bench (tb_pvr.cpp) against the tile
# core bench's picture (~/build_aw/aw2d_new/Vaw2d_core -dump -ta); every other frame through the CPU's path, the rest
# through CH2, the DDR3 port busy 15% with a 30-clock read delay. One line per frame in $OUT (default /tmp/pvr_all.txt).
C=~/build_aw/aw2d_new/Vaw2d_core
P=${P:-~/build_aw/pvr/obj/Vtb_pvr_top}
OUT=${OUT:-/tmp/pvr_all.txt}
mkdir -p /tmp/pvr_all
: > $OUT
one() {
	d=$1; f=$(basename $d .bin)
	n=$(echo -n "$f" | cksum | cut -d' ' -f1)
	a=""; [ $((n % 2)) = 1 ] && a="-cpu"
	$C -dump "$d" -ta -ppm /tmp/pvr_all/$f.ref.ppm -quiet > /dev/null 2>&1
	r=$($P "$d" /tmp/pvr_all/$f.ppm -ref /tmp/pvr_all/$f.ref.ppm $a -busy 15 -lat 30 2>&1 | tail -1)
	echo "$f $r" >> $OUT
	rm -f /tmp/pvr_all/$f.ref.ppm /tmp/pvr_all/$f.ppm
}
export -f one
export C P OUT
ls ~/awprof/dumps/*.dump*.bin ~/awprof/dumps_ab/*.dump*.bin 2>/dev/null | xargs -P ${JOBS:-6} -I{} bash -c 'one {}'
echo "frames: $(wc -l < $OUT), with 0 pixels differ: $(grep -c 'against the reference: 0 pixels differ' $OUT)"

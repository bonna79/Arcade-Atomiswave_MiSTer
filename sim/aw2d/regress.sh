#!/bin/bash
# regress.sh <out dir>: the 2D renderer's checks after a change. Builds both benches, then:
#   tile core      random scenes, scenes that make one texture's lines share cache places, scenes with more VQ
#                  textures than codebooks are kept, scenes with fog; every game frame in ~/awprof/dumps and ~/awprof/dumps_v1 with
#                  lists made by the bench's floating-point code (pictures and a line each in <out dir>)
#   list builder   RTL against its model (lbmodel.h), word for word: random streams, every game frame's stream
#   both           every frame of ~/awprof/dumps drawn from its stream: with the model's lists, then with the list
#                  memory the list builder's RTL wrote (chain.sh); the RTL core against its model, and the pictures
#                  against the floating-point path's
#   speed          clocks a field of each game's heaviest captured frame at three memory delays; the list
#                  builder's clocks for the longest streams
# ~/awprof/dumps_v1 is the first capture (lists only), ~/awprof/dumps the second (with the raw polygon streams).
OUT=${1:?usage: regress.sh <out dir>}
S=/mnt/c/repos/atomiswave-mister/mister/sim/aw2d
B=~/build_aw/aw2d/Vaw2d_core
L=~/build_aw/aw2d_lb/Vaw2d_lb
bash $S/run.sh -scenes 1 -prims 100 -quiet > /dev/null || { echo "core bench: build failed"; exit 1; }
bash $S/run_lb.sh -scenes 1 -polys 20 -quiet > /dev/null || { echo "list builder bench: build failed"; exit 1; }
mkdir -p "$OUT"
echo "== tile core: random scenes"
$B -scenes 6 -prims 500 -seed 7 -busy 30 -quiet | tail -n 1
$B -scenes 3 -prims 2500 -seed 99 -quiet | tail -n 1
$B -scenes 4 -prims 800 -seed 5 -busy 60 -txlat 30 -lmlat 20 -quiet | tail -n 1
echo "== tile core: large textures and steep steps"
$B -scenes 4 -prims 400 -alias -txlat 12 -quiet | tail -n 1
$B -scenes 4 -prims 400 -alias -seed 3 -txlat 4 -busy 40 -quiet | tail -n 1
$B -scenes 4 -prims 400 -alias -seed 8 -txlat 30 -quiet | tail -n 1
$B -scenes 4 -prims 600 -alias -seed 21 -quiet | tail -n 1
echo "== tile core: forty textures, most of them VQ"
$B -scenes 4 -prims 1500 -books -quiet | tail -n 1
$B -scenes 4 -prims 800 -books -seed 12 -busy 40 -txlat 20 -lmlat 2 -quiet | tail -n 1
$B -scenes 3 -prims 600 -books -alias -seed 4 -txlat 2 -lmlat 30 -quiet | tail -n 1
echo "== tile core: fog by the table (random tables, densities and colours)"
$B -scenes 3 -prims 500 -seed 1 -fog -busy 30 -quiet | tail -n 1
$B -scenes 4 -prims 800 -seed 5 -fog -busy 60 -txlat 30 -lmlat 20 -quiet | tail -n 1
$B -scenes 4 -prims 400 -fog -alias -seed 3 -txlat 4 -busy 40 -quiet | tail -n 1
$B -scenes 4 -prims 1500 -fog -books -quiet | tail -n 1
echo "== tile core: game frames, lists by the floating-point code"
DUMPS=~/awprof/dumps_v1 bash $S/frames.sh "$OUT/frames_v1" > "$OUT/frames_v1.txt" 2>&1
bash $S/frames.sh "$OUT/frames" > "$OUT/frames.txt" 2>&1
for f in frames_v1 frames; do
	echo "$f: $(wc -l < "$OUT/$f.txt"), with 0 pixels differ: $(grep -c ' 0 pixels differ' "$OUT/$f.txt")"
	grep -v ' 0 pixels differ' "$OUT/$f.txt" | cut -c1-200
done
echo "== list builder: random streams, RTL against model"
$L -scenes 12 -polys 600 -seed 3 -quiet | tail -n 1
$L -scenes 8 -polys 400 -seed 11 -busy 50 -gap 30 -quiet | tail -n 1
$L -scenes 8 -polys 400 -seed 23 -busy 5 -gap 80 -quiet | tail -n 1
$L -scenes 6 -polys 1500 -seed 41 -busy 20 -quiet | tail -n 1
$L -scenes 12 -polys 1500 -seed 5 -small -quiet | tail -n 1
$L -scenes 8 -polys 1000 -seed 77 -small -busy 40 -gap 40 -quiet | tail -n 1
echo "== list builder: game streams, RTL against model"
: > "$OUT/streams.txt"
for d in ~/awprof/dumps/*.dump*.bin; do
	printf '%-26s %s\n' "$(basename "$d" .bin)" "$($L -dump "$d" -quiet | grep "words differ" | tail -n 1)" >> "$OUT/streams.txt"
done
echo "streams: $(wc -l < "$OUT/streams.txt"), with 0 words differ: $(grep -c '; 0 words differ' "$OUT/streams.txt")"
grep -v '; 0 words differ' "$OUT/streams.txt" | cut -c1-200
echo "== both: game frames drawn from their streams"
bash $S/frames.sh "$OUT/frames_ta" -ta > "$OUT/frames_ta.txt" 2>&1
echo "frames: $(wc -l < "$OUT/frames_ta.txt"), with 0 pixels differ (RTL core against its model): $(grep -c ' 0 pixels differ' "$OUT/frames_ta.txt")"
grep -v ' 0 pixels differ' "$OUT/frames_ta.txt" | cut -c1-200
echo "== both: the list builder's RTL makes the list memory, the tile core's RTL draws from it"
bash $S/chain.sh "$OUT/frames_chain" "$OUT/frames_ta"
echo "pictures against the floating-point path's:"
python3 $S/ppmdiff.py "$OUT/frames" "$OUT/frames_ta" > "$OUT/paths.txt"
sed -n '/^$/,$p' "$OUT/paths.txt" | grep .
echo "== 240p: list builder (RTL against model), tile core on every frame (RTL against model)"
$L -scenes 8 -polys 600 -seed 3 -p240 -quiet | tail -n 1
$L -scenes 8 -polys 1500 -seed 5 -small -p240 -busy 30 -gap 30 -quiet | tail -n 1
: > "$OUT/streams_p240.txt"
for d in ~/awprof/dumps/*.dump*.bin; do
	printf '%-26s %s
' "$(basename "$d" .bin)" "$($L -dump "$d" -p240 -quiet | grep "words differ" | tail -n 1)" >> "$OUT/streams_p240.txt"
done
echo "streams: $(wc -l < "$OUT/streams_p240.txt"), with 0 words differ: $(grep -c '; 0 words differ' "$OUT/streams_p240.txt")"
bash $S/frames.sh "$OUT/frames_p240" -ta -p240 > "$OUT/frames_p240.txt" 2>&1
echo "frames: $(wc -l < "$OUT/frames_p240.txt"), with 0 pixels differ: $(grep -c ' 0 pixels differ' "$OUT/frames_p240.txt")"
grep -v ' 0 pixels differ' "$OUT/frames_p240.txt" | cut -c1-200
echo "== speed: tile core, clocks a field, memory delay 4 / 8 / 24"
for f in samsptk.dump003300 kofnw.dump002100 kofxi.dump002100 sushibar.dump000900 mslug6.dump003900 ggisuka.dump003900 \
         vfurlong.dump002700 waidrive.dump002700 salmankt.dump001500; do
	printf '%-22s' "$f"
	for lat in 4 8 24; do
		r=$($B -dump ~/awprof/dumps_v1/$f.bin -quiet -lmlat $lat -txlat $lat 2>&1 | tail -n 1)
		printf ' %8d' "$(echo "$r" | sed -E 's/.*; ([0-9]+) clocks a field.*/\1/')"
	done
	echo
done | tee "$OUT/speed.txt"
echo "== speed: list builder, the five longest streams"
sed -E 's/^([^ ]+) +([0-9]+) words in, ([0-9]+) primitives, ([0-9]+) entries; ([0-9]+) clocks.*/\5 clocks: \1, \2 words, \3 primitives, \4 entries/' \
	"$OUT/streams.txt" | sort -n -r | head -n 5 | tee "$OUT/speed_lb.txt"

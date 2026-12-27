# A lean 2D renderer for 480i: experiment

Written 2026-11-22. The full PowerVR2 does not fit the DE10-Nano beside a CPU and a sound chip
(`architecture.md`: the one working implementation is 36k ALMs, and a 480i core has room for about 15k). This
experiment asks a narrower question: how small is a renderer that draws only what the flat 2D games draw, one field
at a time?

**Result so far: the renderer exists as RTL, a list builder (2,167 ALMs) and a drawing core (3,220 ALMs), both
closing at 81 MHz. One after the other they draw real frames of all ten games in simulation from the polygon stream
the game sent, each within a field's time, at 480i or 240p, with bilinear filtering where the game asks for it.**
Against MAME's PowerVR2 renderer on the same frames, 99.98% of the pixels match within a pixel and a small colour
tolerance, and the clusters that do not are MAME's errors, not this design's. With the slowest memory tried, the
heaviest captured frame takes 94% of a field to draw. A first build for the board plays captured frames through the
renderer (`player.md`); it has not been tried on the board yet. The CPU, the sound chip and the rest of the core are
still estimates.

| | |
|---|---|
| ![KOF XI](aw2d_kofxi.png) | ![Metal Slug 6](aw2d_mslug6.png) |
| ![Samurai Shodown VI](aw2d_samsptk.png) | ![Guilty Gear Isuka](aw2d_ggisuka.png) |

*Frames drawn by the RTL in simulation, both fields woven: KOF XI, Metal Slug 6, Samurai Shodown VI, Guilty Gear
Isuka.*

## Why a 2D renderer is enough for some games

The profiler now classifies every polygon strip by shape (`../work/awprof/tool/src/awprof.cpp`, the `*.shape` histograms;
all 28 games, 4,200 vblanks each with the recompiler, data in `work/awprof/shape-run/`). Share of the drawn area:

| Game | Plain sprites | Sprites with colour gradients | Other shapes at one depth | True 3D | CPU verdict at 100 MHz |
|---|---|---|---|---|---|
| Salaryman Kintaro | 100.0% | | | | fits |
| KOF NeoWave | 99.7% | | 0.3% | | brief slowdowns |
| Metal Slug 6 | 99.5% | 0.5% | | | fits |
| Victory Furlong | 98.5% | 1.5% | | | fits (weak coverage) |
| Animal Basket | 98.4% | | 1.6% | | fits |
| Guilty Gear Isuka | 97.4% | | 2.6% | | brief slowdowns |
| Guilty Gear X ver. 1.5 | 97.2% | 0.5% | 2.2% | 0.1% | needs about 150 MHz |
| Fist of the North Star | 94.1% | | 3.8% | 2.0% | needs more than 150 MHz |
| WaiWai Drive | 89.5% | | 10.5% | | fits |
| Sushi Bar | 86.9% | | 13.1% | | fits |
| Samurai Shodown VI | 84.6% | | 12.9% | 2.5% | fits (tight) |
| KOF XI | 80.9% | 16.4% | 2.7% | | fits (tight) |

- A **plain sprite** is a screen-aligned rectangle at one depth, with one colour and the texture's axes along the
  screen's. The first three columns together are everything that has one depth per polygon: no perspective is needed
  and sorting per polygon is exact.
- The other 16 games draw 23% to 80% of their area as true 3D and are out of scope.
- So ten games are both flat and within reach of a 100 MHz CPU: the eight that fit and the two with brief slowdowns.

The same games are uniform in what they ask of the chip (`work/awprof`, existing profile):

- **Shading:** "modulate alpha" on every textured polygon.
- **Blending:** source alpha with inverse source alpha on nearly all translucent polygons; additive in the Guilty
  Gear games; opaque polygons write directly.
- **Depth test:** greater-or-equal everywhere; no punch-through lists.
- **Texture formats:** ARGB1555, RGB565, ARGB4444, 4- and 8-bit palettes, VQ; almost all twiddled.
- **Scale:** 80–100% of the sprite area is drawn at exactly one texel per pixel, so point sampling loses little even
  where the games ask for bilinear filtering.

## What was built

### The tile core

`rtl/aw2d_core.sv` and `rtl/aw2d_tex.sv`. For each 32×32 tile it reads the tile's list, sorts the translucent
entries far to near, and draws each primitive a pixel a clock into a tile buffer in block RAM, then sends the tile
out while the next one is drawn. With `LINE_STEP = 2` it draws only the current field's 16 lines of a tile.

- **Primitives:** screen-aligned rectangles and triangles with one depth, affine texture coordinates, and optional
  colour gradients. They arrive prepared by the list builder: bounding box, first values, steps per pixel and per
  line.
- **Texture unit:** the formats above, clamp, repeat and flip, twiddled or scan order, point sampled or bilinear
  filtered, through a direct-mapped cache of 1,024 lines of 32 bytes. A queue of 64 pixels sits between the walker
  and the cache: the walker asks for a pixel's lines as soon as it knows the addresses and keeps going, several
  lines can be on their way at once, and the pixel waits in the queue until its lines are there.
- **Bilinear filtering:** the four texels around the sample point, weighed by the fractions of u and v (8 bits
  each), one pixel a clock. Across v it is the two rows' products summed, `h0 * (256 - fv) + h1 * fv`, not
  `h0 * 256 + (h1 - h0) * fv`: the same value to the bit, with no subtraction in front of the multiplier, so one DSP
  block takes it straight from the registers (build `am` placed the other form with one multiplier feeding the next and
  missed the system clock by 2.4 ns). The cache is four lanes of 16 bits; in a twiddled texture the four texels always lie in
  different lanes, or share a lane's word. A texture in scan order costs a clock more where two texels need one lane
  at two words. The back of the unit keeps each texel as soon as its line is there, so two texels whose lines share
  a cache place do not wait for each other. A point-sampled pixel, or one whose fraction is zero, fetches one texel.
- **Codebooks:** a VQ texture's codebook is kept whole, the last sixteen used, in a memory of their own. A field of
  these games uses up to 50 VQ textures; keeping sixteen means at most about 80 loads a field.
- **Records:** primitives are set up ahead of the walker. Records are fetched into four buffers, a request going out
  as soon as the last one is taken (the board's DDR3 arbiter keeps up to 8 reads on their way), and the next
  primitive is unpacked two words a clock into a second set of the walker's registers while the current one is
  walked. A primitive whose settings for the stages after the walker are the current one's (texture, blend and depth
  modes: most triangles of a model) takes over in the clock the walker leaves the last one; its depth exponent and
  perspective shifts travel with each pixel. Any other waits until the last one's pixels are through. A pixel about
  to read its place in the tile buffer while a pixel just ahead of it still owes a write there holds the stages before
  the read for a clock or two. The texture unit is told early which codebook comes next.
- **Pixel path:** shading (decal, modulate, modulate alpha), offset colour, fog by the table, the eight depth tests,
  the eight blend factors on both sides.
- **Not in it:** mip levels, fog by the vertex, bump and YUV textures, modifier volumes.

### The list builder

`rtl/aw2d_lb.sv`. It reads the polygon stream the game sends to the tile accelerator, 32 bits at a time, and writes
what the tile core reads: a record per primitive, an entry per primitive and tile, a header per tile.

- **Reads:** polygons with packed, float or intensity colours, with or without a texture, with float or 16-bit
  texture coordinates; sprites. That is every format the nine games sent (table below). Modifier volumes are skipped.
  Polygons with two volumes are read past and not drawn (float colours and an offset intensity are read since
  2026-11-28/30: list below).
- **Makes:** a strip of exactly four vertices that is a screen-aligned rectangle, and whose fourth vertex continues
  the texture coordinates and colours of the first three, becomes one rectangle. Every other strip becomes
  triangles. A sprite becomes one rectangle if it is screen-aligned, else two triangles. A primitive takes the
  depth of its first vertex.
- **Arithmetic:** all fixed point. Positions in 1/256 pixel, texture coordinates in 1/4096 texel, the record's
  steps and first values with 16 fraction bits. One multiplier and one divider do a primitive's sums in turn: per
  attribute four products and two 25-clock divisions for the steps, two more products for the first value.
- **Lists:** every tile has a block of 1536 entries in the list memory (128 at first). Opaque entries fill it
  upwards and translucent ones downwards, so both can grow as the polygons arrive; the counts sit in a small memory
  and become the headers at the picture's end. A tile holds at most 1535 entries; the longest list in the 2D games'
  captured frames is 113 (Maximum Speed), in the 3D ones 1,116 (Dolphin Blue's intro and first stage; Demolish
  Fist's intro 836, after leaving out the triangles within 2 x 2 pixels that cover none of their centres: 1,349 with
  them).
- **User clipping** (2026-12-16), by tiles: a user tile clip parameter (words 4 to 7: the first tile's x and y, the
  last tile's x and y, inclusive; the whole screen at a picture's start) sets the rectangle, and a polygon or sprite
  takes the one in force at its global parameter, whose PCW bits 17-16 say how: 2 entries only in the tiles inside
  it, 3 only in the tiles outside it (Group_En not needed, as Flycast has it). Of 1,041 captured frames of all the
  games only Faster Than Speed's use it: its race draws the rear-view mirror in the same picture, the scene behind
  the car inside the mirror's tiles (x 7-12, y 1-2) and the race outside them. Without the clipping the scene behind
  the car, nearer, covered the race: the owner's "view from back window behind the car", on the board and in the
  bench alike. The race frame's entries went from 16,814 to 13,796 (1.53 to 1.14 million clocks a field).
- **Not in it:** the cull modes' small-area test (culling by orientation is done since 2026-12-02:
  the last section), the punch-through list's
  alpha test (the list is drawn as opaque; the games leave it empty), the background plane (the bench gives the
  core its colour). A triangle with a corner beyond 1,024 pixels from the origin is left out, because its edge
  values would not fit the core's 32 bits; no captured frame has one.

`sim/aw2d/lbmodel.h` is the list builder in software, bit for bit. It was written first and tried on the frames,
then the RTL was written to match it.

## Measurements

### What the games send

The profiler's frame dumps now also hold the polygon stream as the game sent it (`AWPROF_DUMP_AT`,
`work/aw2d/tascan.py`). Six frames a game:

| Game | Stream a frame | Vertex formats | Polygons asking for bilinear filtering | Farthest coordinate |
|---|---|---|---|---|
| Samurai Shodown VI | 99 KB | packed colour, with and without texture | 42% | 3,112 |
| Sushi Bar | 29 KB | intensity with texture; packed without | none | 904 |
| Guilty Gear Isuka | 24 KB | packed colour, with and without texture | none | 1,267 |
| KOF XI | 20 KB | packed colour, with and without texture | 22% | 1,088 |
| Metal Slug 6 | 19 KB | packed colour, with and without texture | none | 767 |
| KOF NeoWave | 17 KB | intensity and packed with texture; packed without; sprites | none | 1,536 |
| Salaryman Kintaro | 7 KB | packed colour with texture | all | 640 |
| WaiWai Drive | 6 KB | intensity with texture | 46% | 1,476 |
| Victory Furlong | 6 KB | packed colour, with and without texture | all | 658 |

- **Lists:** every vertex is in the opaque or the translucent list. Some games open the punch-through and
  modifier volume lists and send nothing in them.
- **Strips:** 98% have four vertices; KOF XI and Samurai Shodown VI also send strips of eight and more.
- **Culling and clipping:** no polygon asks for culling by orientation or for user clipping (of the 3D games, only
  Faster Than Speed clips: above).
- **Coordinates:** more than half of Samurai Shodown VI's vertices fall between sixteenths of a pixel (it scales
  its sprites); the other games mostly use whole pixels.

### The tile core alone

**Random scenes** (`sim/aw2d/run.sh`, Verilator): 300 to 2,500 rectangles and triangles over twelve textures in
every format, both fields, with and without pauses in the memories, with large textures and steep texture steps
(`-alias`), and with forty textures of which most are VQ (`-books`). 40 scenes, 12.3 million pixels compared with
the model in `sim/aw2d/tb_core.cpp`: 0 differ. The model is this design's own arithmetic, so the bench shows the
logic does what was intended, not that the picture is a PowerVR2's.

**Real frames, lists made in software** (`sim/aw2d/frames.sh`). The bench turns the emulator's parsed polygon lists
into the core's records with floating-point code. This was the first way the frames were drawn, before the list
builder existed.

- **Frames:** two captures of six frames each from KOF XI, KOF NeoWave, Metal Slug 6, Samurai Shodown VI, Guilty
  Gear Isuka, Sushi Bar, WaiWai Drive, Salaryman Kintaro and Victory Furlong: titles, menus and play. The second
  capture holds the polygon streams too; its frames are not the first one's, because two runs of the emulator do
  not match to the vblank. Animal Basket is missing, because it does not run under the profiler's recompiler.
- **RTL against the model:** 0 pixels differ in all 108 frames.
- **Coverage:** no frame holds a texture format the core lacks. Two triangles in one frame of the first capture
  are not at one depth.
- **Pictures:** in `work/aw2d/regress_lb/`. Characters, backgrounds, HUDs, translucent overlays and hit effects are
  all where they belong, by eye. One Samurai Shodown VI menu frame shows a blue frame that may or may not be the
  game's own highlight.

### The list builder

**RTL against its model** (`sim/aw2d/run_lb.sh`), every word written to the list memory:

- **Random streams:** 54 streams, 3.9 million words in, 99,000 primitives. They hold every format including the
  ones not drawn, sprites both ways, strips of one to nine vertices, strips never ended, coordinates far off
  screen, infinities and not-a-numbers, tiles filled to the limit, and pauses on both sides. 3.7 million words of
  list memory compared: 0 differ.
- **Game streams:** the 54 frames of the second capture: 0 words differ. They make 7,511 rectangles and 749
  triangles. 1,107 primitives are left out: 903 cover no pixel centre on screen and 204 have no area. None is out
  of range, none uses a format the builder does not read.

**Both blocks, one after the other** (`sim/aw2d/chain.sh`). The list builder's RTL turns each frame's stream into a
list memory, and the tile core's RTL draws the picture from it.

- All 54 frames: the core's picture equals its model's, 0 pixels differ.
- The two blocks have not been in one simulation together. The list memory goes from one bench to the other as
  a file.

**Against the floating-point path.** The same 54 frames drawn both ways, pixels that differ:

| Game | Pixels that differ | Worst frame |
|---|---|---|
| Metal Slug 6, Salaryman Kintaro, Victory Furlong | none | none |
| KOF XI | 0.004% | 0.014% |
| Samurai Shodown VI | 0.005% | 0.017% |
| Guilty Gear Isuka | 0.039% | 0.081% |
| WaiWai Drive | 0.045% | 0.206% |
| Sushi Bar | 0.049% | 0.118% |
| KOF NeoWave | 0.089% | 0.177% |

- The pixels that differ are single ones: along the edges of rotated sprites, at texel borders of scaled
  sprites where a pixel centre falls exactly between two texels, and steps of one in Sushi Bar's colour gradients.
  No sprite is missing or misplaced.
- Position precision mattered here. With positions in 1/16 pixel Samurai Shodown VI differed in 0.43% of its
  pixels; 1/256 pixel brought that to 0.005%.

### Against MAME

`tools/mameref/` draws a frame dump with MAME's own PowerVR2 renderer. Its `build.sh` cuts the renderer out of MAME's
`src/mame/sega/powervr2.cpp` (BSD-3-Clause; not in this repository, fetched into `ref/mame-pvr2`) at build time:
the stream parser, the texture readers and the rasteriser run as MAME wrote them, fed the dump's polygon stream,
video memory, palette and registers. `compare.sh` draws all 54 frames four ways and compares them with this
design's pictures (the list builder and tile core RTL; the stream path above).

MAME does two things differently by choice, so they were tried both ways:

- **Order of translucent polygons.** All nine games ask the chip to sort translucent polygons (the profile's
  `autosort_passes` equals every pass). MAME draws them in the order they were sent. Victory Furlong's title, for
  one, loses a button's face that way. Given its strips sorted far to near, MAME agrees with this design there.
- **Bilinear filtering.** MAME has it behind a debug switch, off by default; the harness can turn it on.

Pixels that differ by more than 16 in a channel, this design against MAME in each variant:

| Game | Bilinear, order as sent | One texel, order as sent (MAME's default) | Bilinear, sorted | One texel, sorted |
|---|---|---|---|---|
| Salaryman Kintaro | 1.83% | 0.000% | 1.83% | 0.000% |
| KOF XI | 2.61% | 0.633% | 1.98% | 0.003% |
| WaiWai Drive | 4.38% | 1.431% | 3.21% | 0.028% |
| KOF NeoWave | 0.12% | 0.121% | 0.05% | 0.050% |
| Metal Slug 6 | 0.18% | 0.180% | 0.10% | 0.100% |
| Guilty Gear Isuka | 0.22% | 0.216% | 0.18% | 0.177% |
| Sushi Bar | 0.36% | 0.363% | 0.32% | 0.320% |
| Samurai Shodown VI | 6.42% | 1.106% | 6.29% | 0.970% |
| Victory Furlong | 7.17% | 3.410% | 5.00% | 1.248% |

**Against the variant that does what this design does** (one texel, sorted), a pixel counts as matched if the
other picture has, at the same place or one pixel away, a colour within 40 in every channel (`nearmatch.py`).
3,666 of the 16.6 million pixels have no match, 0.02%. They are of three kinds:

- **MAME's colour gradients on triangles with a level edge.** In `render_tri_sorted`, when the top two vertices
  share a line, the colour's change down the triangle is set to zero (the steps for the long edge test `dy01`
  instead of `dy02`). The triangle keeps its top colour all the way down. Guilty Gear Isuka's life bars (2,210
  pixels) and a Metal Slug 6 HUD panel (943) are such triangles; this design draws the gradient. MAME 0.289 has
  the same code.
- **Texel ties in scaled textures.** Samurai Shodown VI's map screen stretches a 1,024-texel texture over 640
  pixels, so some pixel centres fall exactly on a texel border. MAME divides by a depth of about 10⁻⁵ per pixel
  and lands on the texel before; this design's fixed point lands on the border's texel. 386 pixels, scattered.
- **A few dozen others** in KOF NeoWave, WaiWai Drive and Sushi Bar, at sprite edges.

**Small differences everywhere.** 38–100% of each game's pixels differ by a few steps. MAME multiplies colours as
x × y / 256 and turns its float colours into bytes by × 256, so white times a texel loses one step and every blend
another; this design uses x × y / 255, which keeps white times a texel exact. Which of the two the chip does is not
known from either; only a real board can say.

**What bilinear filtering changes**, in MAME's own pictures (sorted, bilinear against one texel), pixels that
differ by more than 16: Samurai Shodown VI 6.1% (worst frame much more: it scales its map and portraits), Victory
Furlong 3.7%, WaiWai Drive 3.2%, KOF XI 2.0%, Salaryman Kintaro 1.8%; the other four games none. The harness's
bilinear arithmetic is a stand-in for MAME's `rgbaint_t`, written for it, so these figures are approximate.

### Speed

**Tile core.** Clocks for one field, heaviest frame of each game in the first capture, by the memories' delay to
their first word, with bilinear filtering where the game asks for it. A field lasts 1,350k clocks at 81 MHz.

| Frame | Pixels walked | 4 clocks | 8 clocks | 24 clocks | 24, point sampled | 24, second design | 24, first design |
|---|---|---|---|---|---|---|---|
| Samurai Shodown VI, fight | 969k | 1,188k | 1,198k | 1,271k | 1,257k | 1,381k | 2,532k |
| KOF NeoWave, character select | 954k | 1,056k | 1,062k | 1,102k | 1,096k | 1,332k | 1,600k |
| Sushi Bar | 851k | 912k | 915k | 934k | 931k | 962k | 1,031k |
| Metal Slug 6 | 583k | 655k | 659k | 694k | 689k | 787k | 976k |
| KOF XI, play | 546k | 642k | 642k | 670k | 665k | 686k | 2,127k |
| Victory Furlong | 568k | 632k | 634k | 660k | 656k | 763k | 1,258k |
| Guilty Gear Isuka | 484k | 574k | 578k | 611k | 607k | 716k | 960k |
| Salaryman Kintaro | 476k | 532k | 534k | 555k | 550k | 561k | 1,178k |
| WaiWai Drive | 435k | 505k | 507k | 532k | 526k | 536k | 1,420k |
| Animal Basket (second capture) | | | | 337k | | | |

The three designs, in order:

1. **Every cache miss stopped the pipeline.** KOF XI spent three quarters of a field waiting.
2. **A queue of pixels between the walker and the cache**, with overlapping requests. That left two costs visible in
   the bench's count of clocks per state (`-dump` without `-quiet`): the pipeline still waited for every codebook
   line of a VQ texture (217k clocks a field in the KOF NeoWave frame), and every primitive paid the memory's
   delay for its record (175k in Samurai Shodown VI, which has 5,058 primitive-tile pairs).
3. **Whole codebooks in their own memory, and the next record fetched early.** The codebook wait in the KOF NeoWave
   frame fell to 2k clocks a field, with 69 codebooks loaded.

**Primitives set up ahead (2026-12-04).** Dolphin Blue's 3D stages draw about 21,800 small primitive pieces a
field, and each paid about 44 clocks before its first pixel: its record fetched only after the last one was
unpacked, unpacked a word a clock, and a wait until the last primitive's pixels were through. That was 42% of the
time. With the set-up ahead (the records bullet above), its first stage's 59 captured frames (memory delay 24) take
1,220k clocks a field on average instead of 1,912k (median 1,278k from 2,065k, worst 2,194k from 3,163k), 21 of them
over a field's 1,350k instead of 48; walking is now 85% of their time. The 2D games' heaviest frames gain up to 8%
(Samurai Shodown VI, 1,030k from 1,118k at delay 24), the others less than 1%. The bench's list memory takes
requests while earlier ones' words are still coming, as the board's arbiter does. The tile core alone: 5,126 ALMs
(204 more), 81 MHz with 1.08 ns to spare at the slow corners.

**Early depth check (2026-12-09).** Dolphin Blue's heaviest frames still walked about 600,000 hidden pixels a field,
a clock each (the worst: 1.57M pixels inside their primitives, 310k opaque and 290k translucent ones failing the
depth test). The walker now keeps a copy of the tile's depths, 16 bits a pixel (rounded down), a row of 32 read at
a time, and passes a run of 8 or 4 pixels in one clock when every pixel's depth there is at least the primitive's
nearest one: the record's depth, which for a triangle with a depth plane is now its nearest corner's (the list
builder's; the sort still uses the first corner's, in the entry). Only for the tests "greater" and "greater or
equal", the ones that can only raise a depth, so a copy a few clocks old is never too high. A triangle whose depth
steps saturated (a sliver; its plane goes past its corners) is flagged by the list builder and not checked: the
first version skipped 1 to 30 pixels in 22 of the 59 frames there. Through the list builder's path the stage's 59
frames (memory delay 24) take 962k clocks a field on average instead of 1,220k, the worst 1,773k instead of 2,194k,
6 over a field's 1,350k instead of 21, every pixel as before. What was tried on the way:

| Version | Mean | Worst | Over a field | Why not |
|---|---|---|---|---|
| 8 pixels a read, 16-bit, the read in the walker's own clock | 912k | 1,688k | 6 | Quartus 17 builds an unclocked read from registers (4,300 ALMs, 52 MHz); clocked at the next place, 69 MHz |
| A row a read, compared in the walker's clock | 948k | 1,750k | 6 | 65 MHz |
| A row a read, 10-bit codes (bits 29-20), registered | 1,016k | 1,852k | 8 | coarse: 12.5% steps |
| A row a read, 10-bit (6 exponent, 4 mantissa bits) | 985k | 1,793k | 7 | (compared in the walker's clock) |
| **A row a read, 16-bit, the runs registered** | **962k** | **1,773k** | **6** | |

A model in the bench (not kept) put what a deferred design would save, the chip's way (each pixel's last opaque
primitive found first, at 8 pixels a clock, then only those shaded): little more here (worst 1.38M walker steps
against the early check's 1.31M at its best), because most of the work left is translucent. The tile core alone:
5,628 ALMs (494 more), 32 more block memories (one a lane: Quartus makes no 32-lane memory with lane enables of
this), 83.1 MHz at the cold corner.

What is left is mostly the design's floor: one clock for every pixel of every primitive that is drawn, and for the
hidden ones the check does not pass (a row's first clock, runs shorter than 4, runs at a line's end).
Samurai Shodown VI and KOF NeoWave walk six screens' worth in a field, about 80% of their
time now. The rest is the end of each primitive, where the core waits for the queue to empty before the next
primitive's settings replace the current ones (143k clocks a field in Samurai Shodown VI).

**The TA's words through a FIFO (2026-12-09).** A debug build that counts the clocks the CPU's bus waits, by area (`AW_DBGWAIT`, `tools/board/awstat.py -w`, 101 MHz), showed what the slow 3D scenes wait for. Per field of 1.69 million CPU clocks, in the fields where the CPU runs slow (over 1.8 clocks an instruction): Dolphin Blue's 3D stage 160k to 395k clocks for the tile accelerator, 110k to 230k for main RAM; The Rumble Fish's fight 370k to 430k and 195k to 225k; The Rumble Fish 2's demo fight (a picture every second field) 300k to 450k and 225k to 245k. The list builder takes a word only between primitives (`M_RX`); while it sets one up (about 130 clocks) the CPU's next store waits, though for the whole stream it needs only about 400,000 system clocks of Dolphin Blue's 1.35 million (`tb_lb -prof`: 2,447 primitives drawn, 2,261 off screen and left out early). The two only took turns. Now the words go through a FIFO of 1,024 (`holly_pvr.sv`, 4 block memories); a picture's end goes to the list builder when the FIFO is empty, no word taken for it meanwhile. The same pictures (`pvr_all.sh`, 58 frames, 0 pixels differ). The entry cache (`aw2d_wcomb`'s `i_ent`, tied off for room) would save about 5% of a stream's time while the tile core draws (`tb_pvr -ahead`: Dolphin Blue 446k -> 425k, Demolish Fist 303k -> 287k); it stays off. The FIFO's read word is held in a register before the list builder (`tf_mq` -> `ta_data`): the block memory's output straight into the list builder's decode missed the system clock by 1.3 ns (build 20261209d). **4,096 words** (16 block memories, 2026-12-09): debug build `h` against `g` (101 MHz, the same attract loops), the TA wait a slow field Dolphin Blue 160k -> 104k, The Rumble Fish 249k -> 152k, The Rumble Fish 2 268k -> 197k, Demolish Fist 78k -> 50k; instructions a busy field +3%, +8%, +7%, +2%. The CPU sends in bursts longer than 1,024 words.

**A FIFO for the whole picture (`ta_fifo.sv`, 2026-12-09).** With the vblank elastic (`core.md`) a debug build that counts a TA store's waits by cause showed the rest: never the hand-off between pictures, always the FIFO full, for 240,000 to 435,000 clocks of a field's 1,351,000 through the Rumble Fishes' demo fights (52,000 to 72,000 words a picture) and as much in Demolish Fist (150,000 words, by CH2 DMA). 4,096 words even out a primitive, not a picture: the list builder needs 135 to 175 clocks a primitive, 0.9 to 1.9 million clocks for these games' heavy scenes, and the game stood still for the difference. Now the words go through 1,024 words of block memory, a ring of 262,000 words in DDR3 (`TAF_BASE`, 1 MB after the frame buffer) and 512 words of block memory in front of the list builder; while the ring is empty they go straight from the first to the last. The game waits only where it would start a picture before the list builder has finished the last one. The ring's bursts (8 beats, 16 words) go through the frame buffer copy's DDR3 master, which waits meanwhile (it runs only when no picture has been drawn for four fields). Six memory blocks where the 4,096 words took 13. Benches: `sim/sys/run_tafifo.sh` (the FIFO alone, numbered words, the ring filled and wrapped) and `run_pvr.sh -ahead`: the stream of Demolish Fist's heaviest captured scene is taken in 130,000 clocks (1.17 million before), Dolphin Blue's in 188,000 (914,000). On the board (debug build `k_dbg`, 101 MHz, the elastic vblank on, pictures a field against the 4,096-word FIFO): Dolphin Blue 0.77 to 0.82, The Rumble Fish 0.94 to 0.98, The Rumble Fish 2 0.84 to 0.91, Demolish Fist 0.36 to 0.38; the stores still waited 100,000 to 200,000 clocks in a sending field, the first 1,024 words full behind the ring's bursts of 16 words (each waiting for the arbiter), so the bursts are now 64 beats, 128 words (`TAF_LB`): in the bench a picture's stream then goes in without a stop. **The end-of-list interrupts** are raised as the game's end-of-list word goes into the FIFO (2026-12-10), as the chip raises them, not when the list builder reaches the word a picture's digestion later: `holly_pvr.sv` follows the parameters' lengths at the input for that (32 or 64 bytes, the list builder's own rules; in simulation a check compares the two, 58 captured frames and four 3D scenes without a difference). The elastic vblank's "a scene is being sent" is the input's open list likewise. A debug build has the old way on status bit 13 (`ta_late`), to compare on the board. Tried first and dropped: the list builder's writes ahead of the tile core's reads at the DDR3 arbiter (`VG="-GURGW=7'd8"`), 2 to 6% on the same scenes.

**The CPU's writes ahead of new reads (2026-12-09).** The CPU's reads queue behind its own posted writes (`cpu_bridge`), and the DDR3 arbiter let a write go only when no read was in flight, new reads stopped only after the write had waited 32 clocks. While the tile core reads textures all but continuously, each CPU write waited up to those 32 clocks, and the CPU's next read behind it. Now a waiting write from the CPU's bus (master 1, `URGW` in `aw2d_ddrarb.sv`) stops new reads at once, the scan-out's excepted. The King of Fighters XI on the whole-machine bench (`run_aw.sh`, 300 fields): the same pictures.

A late line once went wrong here: a real frame, not a random scene, found that a line arriving after its place in
the cache had been promised to another could be read half overwritten. The fix is in the texture unit's comments;
the bench's `-alias` scenes now provoke it.

**A picture ahead, and render done at its time (2026-12-10, 120afb8).** With the whole-picture FIFO a game has sent its picture and written STARTRENDER while the list builder is still on it for most of a field (heavy scenes: more than one), and three things in `holly_pvr.sv` still waited for the lists' end. (1) The next picture's words: a TA_LIST_INIT was held until the list builder was free (Dolphin Blue on the board: 312,000 clocks a field on average, of 1,351,000). Now a TA_LIST_INIT that finds the picture before it closed (its STARTRENDER taken, or the LIST_INIT itself finishing it) opens the next picture at the input (`ahd`): its words go into the FIFO behind the last one's, and the list builder gets none of them until it has been started for it (`lz`: a count of the older words left inside). One picture ahead; a second TA_LIST_INIT waits (`init2`). The picture ahead is started before a STARTRENDER that waits, which is its own. (2) Render done: it waited for the hand-over (`T_SHOW`), which was no wait while the lists were all but finished at STARTRENDER. Now it comes after its delay once the STARTRENDER's change of texture sets is made (below); a STARTRENDER that waits counts its delay from its write. A game that waits for render done before it builds the next picture took a picture's digestion plus its own time for each; now the longer of the two. (3) The background: its ISP/TSP words and colour were read when the lists were finished, with PARAM_BASE and ISP_BACKGND_T/D as they were then; now at STARTRENDER (the registers taken with it), while the lists are being finished. **The texture copy's sets** (`vram_snap.sv`) changed at the hand-over, one pulse for both; with the lists finished long after STARTRENDER a picture would have had textures written after it (KOF NeoWave's fighters, Knights of Valour's summon). Now `flip` (STARTRENDER taken) changes the sets and `req` (the hand-over) makes the pass owed. A STARTRENDER that finds the last picture's pass owed or running changes sets when that pass is over, its render done held back meanwhile (before, that pass took both sets, and the last picture had the next one's textures). `ta_late` (status 13 of a debug build) keeps the old waits of (1) and (2). Bench, pictures sent back to back (`tb_pvr -pipe`, clocks a picture, the DDR3 port busy 15% with 30 clocks of read delay): The Rumble Fish 2's fight 990,000 to 804,000, Dolphin Blue's 3D scene 1,587,000 to 1,272,000 (a field is 1,351,000), Demolish Fist's heaviest 1,662,000 to 1,374,000; Dolphin Blue's heaviest start scene (210,000 words) stays at 3.1 million, the list builder's own time. `run_snap.sh -gap n` puts the hand-over up to n clocks after the STARTRENDER.

**The list builder's dividers, two steps a clock (2026-12-10; taken out again the same day).** In the chip the two chained steps cost the system clock 1.1 ns (builds `as`, `b`, `c2` missed by 1.5 to 2.0 ns on the tile core's codebook path, which is not theirs: with the dividers one step a clock, `c1`, the miss was 0.8), and on the board they gained nothing that could be measured (debug build `20261210a_dbg` against `k_dbg`: Dolphin Blue 0.79 to 0.82 against 0.82 pictures a field). What they were: A triangle's attribute took 17.4 clocks, set by the two dividers (16 clocks a division, two quotient bits a clock; the attribute after it waits in `A_D0`). With two digit steps chained in a clock a division is 10 clocks and an attribute 14.2 (now the one multiplier's twelve states): The Rumble Fish 2's fight 585,000 clocks to 540,000, Demolish Fist's heaviest scene 1.17 million to 1.07 million, Dolphin Blue's heaviest start scene 1.86 million to 1.71 million, the lists bit for bit the same (`run_lb.sh`: 40 random streams and all 196 captured ones against `lbmodel.h`).

**A line ends where an edge leaves it (2026-12-19, from bonna79's fork).** The walker went on along a triangle's line to its bounding box's edge, a pixel or a run of 8 or 4 a clock, after the triangle had left the line. Now the line ends where an edge is below zero and its step along the line is negative: no pixel after it can be inside (`x_out`). Only a value from -2^30 to 0 counts. The edges' 32 bits wrap in a big triangle, and as the fork has it a value just above -2^31 ended lines that come back inside: Dolphin Blue lost a block of up to 370 pixels at the bottom of four saved pictures, Dirty Pigskin 3 pixels in one. From -2^30, a span of the tile's 32 pixels (a step is below 2^25) stays above -2^31. The fork's second part (`x_out1`: the line ends after a pixel when the next one is outside) gave half a point more for three 32-bit adders in the walker's one-clock loop; left out. Bench (`tb_core -txlat 24 -lmlat 24 -busy 30`, 811 saved pictures of 22 games, all of them the same), clocks a field: Knights of Valour -5.6%, Dolphin Blue -5.3%, Extreme Hunting 2 -3.7%, Sega Bass Fishing -3.0%, Demolish Fist -2.9%, the Rumble Fishes -1.5%, Dirty Pigskin -1.5%, the 2D games 0 to -0.8%; pictures over a field (1.35 million clocks) 27 to 14 (Knights of Valour 10 to 4, Demolish Fist 6 to 1, Dolphin Blue 11 to 9).

**Fog by the table (2026-12-19).** The PowerVR2's table fog, the one mode the measured games use (TSP bits 23:22 = 0; the list builder passes it as beat 0's bit 18), as Flycast draws it: the pixel's 1/w times FOG_DENSITY (mantissa 1.7, signed exponent), clamped to [1, 256); its exponent and the mantissa's first 4 bits pick one of FOG_TABLE's 128 entries, the next 8 bits weigh the entry's two bytes, f = b1 + (b0 - b1) * fr / 256. The colour after the offset is mixed toward FOG_COL_RAM: c * (255 - f) / 255 + FOG_COL_RAM * f / 255, alpha as it was; then the blend. A triangle with a depth plane gets its f per pixel in the perspective stages (Q1 to Q8, from the reciprocal they already take), so an untextured one with fog goes through them too; a primitive with one depth gets one f, worked out from its depth in five clocks while its record is unpacked (the unpacker waits for it at most that long). In stage 8 the product (c + offset) * (255 - f) is taken as c * k + offset * k, with 255 * k for a sum that saturates, so the multipliers have their inputs straight from registers. The table and both registers are taken at STARTRENDER and handed to the core with the palette (`holly_pvr.sv`: FOG_TABLE as entries 0 to 127, FOG_COL_RAM 128, FOG_DENSITY 129, through a live and a pending copy). Not drawn: fog by the vertex (mode 1, FOG_COL_VERT by the offset's alpha) and the table's second mode (3); no measured game uses them, and Ranger Mission, Sports Shooting USA and Extreme Hunting 1 have no saved frames. Bench (`tb_core -fog`: random tables, densities and colours; RTL against `lbmodel.h`'s `fogValue`, pixel for pixel): 0 differ in millions of fogged pixels; on the 817 saved pictures of 22 games the RTL is its model's wherever it was before. Clocks a field +0.026% over all of them, at most +0.30% (a Dolphin Blue frame: a primitive after an untextured fogged triangle with a depth plane waits for the eight perspective stages to empty); no picture went over a field. Against `r3d -fog` (Flycast's arithmetic in floating point) on the 124 frames both drew (seven of them from the game's stream, `-ta`: the bench's own reading of their strips leaves out most of Faster Than Speed's camera frames): the same share of pixels fogged within 0.1 point, the fogged colour more than 16 apart in at most 1.8% of them (Bass Fishing's lake, where the fog changes fast with depth: the 16-bit reciprocal). In pixels it changes Sega Bass Fishing 33% (26.5% by more than 16), Faster Than Speed 30% (9.2%), Knights of Valour 22% (7.0%), Dolphin Blue 37% (3.2%), the Rumble Fishes and Dirty Pigskin 1.4 to 1.6% (0.5 to 1.1%).

**List builder.** The longest stream captured (Samurai Shodown VI, 914 primitives, 156 KB) takes 183k clocks with a
list memory that never makes it wait: 14% of a field, about 200 clocks a primitive. It works while the game sends
the stream, so its time is not taken from the tile core's field.

### Size and clock

`sim/aw2d/ooc/`, Quartus 17.0.2 Lite, 5CSEBA6U23I7, default settings, each block alone in the device. The clock is
the slower of the two slow corners (−40 °C here); the constraint is 81 MHz.

| | Tile core | List builder |
|---|---|---|
| ALMs | 3,220 (texture unit 1,844 of them) | 2,167 |
| Block memory | 824 kbit: texture cache and codebooks 262 kbit each | 7 kbit |
| DSP blocks | 26 | 4 |
| Fmax | 84.9 MHz | 84.1 MHz |

- The tile core was 1,656 ALMs before the pixel queue, 1,747 before the codebook memory and 2,145 before bilinear
  filtering. Filtering doubled the texture unit: four tag copies front and back, four lanes, four palette copies,
  the filter's twelve products. Its first compile missed the clock (71 MHz): the walker's coordinates ran through
  the increment, the wrap, the twiddle and the address sum into the cache tags in one clock. A register stage after
  the wrap fixed it.
- The list builder grew from 2,074 to 2,167 ALMs with 240p, and its Fmax fell from 90.7 to 84.1 MHz.
- An earlier version of this page gave the tile core's Fmax at the warm corner only (87.8 MHz); the cold corner
  was 85.8 MHz then.
- The list builder's first compile missed the clock on one path, the rectangle test, which is now spread over five
  clocks.

## Bilinear filtering, 240p and the board build

### Bilinear filtering

Five of the ten games ask for it: Salaryman Kintaro and Victory Furlong on every textured polygon, WaiWai Drive,
Samurai Shodown VI and KOF XI on part of them. The tile core now does it at a pixel a clock (above). Checks, all on the
final sources (`sim/aw2d/regress.sh`):

- **Random scenes:** 40 scenes, 12.3 million pixels, half the textured primitives filtered: 0 pixels differ from the
  model. The model filters as `h = c(u0) · (256 − fu) + c(u1) · fu` per row, then across rows, rounded once.
- **Game frames:** all 108, through both RTL blocks: 0 pixels differ from the model.
- **A livelock the random scenes found.** In the first version, a pixel waited until all four of its lines were in
  the cache at once. Two lines that share a cache place, at a texture's wrap or with sizes that line up, then pushed
  each other out for ever: 14 million line fetches in one field. The back of the texture unit now keeps each texel as
  soon as its line is there. The same scene then fetched 7,492 lines.
- **Cost in time:** about 1% of a field in the heaviest frames (the table above).

**Against MAME with filtering** (`tools/mameref/compare.sh`, MAME's pictures with bilinear filtering where the game
asks and the translucent strips sorted). Pixels that differ by more than 16, before and after:

| Game | Ours point sampled | Ours filtered |
|---|---|---|
| Samurai Shodown VI | 6.29% | 0.07% |
| WaiWai Drive | 3.21% | 0.84% |
| KOF XI | 1.98% | 0.39% |
| Salaryman Kintaro | 1.83% | 1.14% |
| Victory Furlong | 5.00% | 5.00% |

- **Victory Furlong does not change, and its differences are MAME's.** Its sprites are drawn a texel a pixel with
  every sample point on a texel's centre. There the filter's fraction is zero and the texel comes out unchanged, as
  ours does. MAME's floating-point coordinates land a hair off the centres, and its filter mixes in some of the next
  texel. At sprite edges that next texel is the transparent key colour, and MAME's picture shows red and magenta
  fringes.
- **Salaryman Kintaro and WaiWai Drive** keep about 1% of pixels with no match within a pixel. They were not traced
  one by one. The filter's rounding differs from MAME's: MAME's own filter could not be compiled here, so the
  harness has a stand-in for it.
- The other four games ask for no filtering and do not change.

### 240p

Marty_MiSTer, an FM Towns Marty core, offers 240p next to its console's 480i. Here 240p costs no drawing time, because
the renderer already draws one field's lines: in 240p it draws the even lines every frame, and the scan-out runs
progressive. These games draw their art at 480 lines, though, so drawing every other line breaks thin horizontal
strokes. The ideal 240p picture averages each pair of lines. Drawing both lines would double the work, so the list
builder (`p240`) instead samples each line pair at its middle, and the tile core filters every texture vertically
there. A sprite drawn a texel a pixel then shows the exact average of its two lines. In translucent primitives a
texel with alpha 0 takes its partner's colour first (record bit 55), so an edge becomes half sprite, half background,
as the average would, not tinted by the colour the game keyed out.

**A primitive's top edge on a sampled line (fixed 2026-11-30, build `au`).** When a rectangle's top edge falls exactly
on the middle of a line pair (an odd 480-line row), its first sample takes half its colour from the texel row above
its picture: another picture's in video memory. On the board that showed as short lines along the edges of the
pieces KOF NeoWave builds its attract pictures from (the owner's report, seen in the frame buffer; other games' now and
then). The list builder now writes the texel rows the corners' v spans into the record (beat 0 [59]; the first row,
beat 3 [63:52]; how many follow, beat 1 [31:21]: the floor of the least v to the ceiling of the greatest less one),
and the tile core keeps v within them before the texture unit: a sample whose pair of rows would reach outside takes
the edge row alone. At such an edge the line shows the lower picture's first row instead of half of each, which is
not visible. 480i is unchanged (it samples rows at their centres, as the chip). Checked: the list builder's RTL equals
lbmodel.h in 240p and 480i (random streams), the tile core equals its model with random clamped primitives, and
`sim/aw2d/p240check.py` finds no stray lines in the captured frames of KOF XI, Metal Slug 6 and Guilty Gear Isuka.

**The same for u (fixed 2026-12-14).** A sprite turned on its side runs u down the screen: the "ATOMISWAVE" text of
Block Pong-Pong's logo is one. Its top edge on a sampled line filtered half a texel from the far side of its texture,
a white dot under the logo in 240p (the owner's report, 2026-12-13; the bench showed it at (396, 346) of the logo's
frames, 50% of a white texel at u = -1). The list builder now writes the texel columns the corners' u spans as well
(beat 0 [61]; the first column and how many follow in u's step-down word, [48:37] and [36:26], zero without), and the
tile core keeps u within them as it does v. Checked: `sim/aw2d/regress.sh` (random scenes and streams with random
column ranges, every captured frame, 240p and 480i: RTL equal to the models), `sim/sys/pvr_all.sh` (58 frames) and the
logo's frames through the glue bench in 240p (no stray pixels left; 4 before).

Pixels that differ by more than 16 from the ideal (the 480i picture averaged in pairs), six frames a game:

| Game | Even lines only | 240p as built |
|---|---|---|
| Salaryman Kintaro | 35.1% | 0.5% |
| Guilty Gear Isuka | 23.0% | 0.6% |
| Samurai Shodown VI | 19.1% | 9.7% |
| Sushi Bar | 18.1% | 1.2% |
| WaiWai Drive | 13.3% | 1.2% |
| KOF NeoWave | 12.9% | 4.1% |
| KOF XI | 10.3% | 1.6% |
| Victory Furlong | 6.5% | 0.1% |
| Metal Slug 6 | 2.3% | 0.2% |

- **What is left:** Samurai Shodown VI scales its map screen by 1.6 texels a pixel; there a sample between two lines
  is not their average. KOF NeoWave's thin railings are geometry, not texture, and break up as with even lines.
- **Checks:** the list builder's RTL equals its model in 240p on every random and game stream, and the tile core's
  RTL equals its model on every frame.
- **Cost:** 240p takes the same time as 480i.

### The board build

`Atomiswave.sv` with `rtl/aw2d_sys.sv` around the two blocks: a frame player (`player.md`). It loads a frame image
(polygon stream, palette, video memory) into DDR3, builds the lists, and draws a field at every vertical blank into a
frame buffer in DDR3. A scan-out shows the frame buffer at 480i or 240p, NTSC line timing, 13.5 MHz pixels. The
framework (`sys/`), the PLL, the DDR3 arbiter and the diagnostic overlay come from the owner's Gaelco 3D core.

- **Simulation** (`sim/aw2d/tb_sys.cpp`, a DDR3 model with random busy clocks and a 20–40 clock read delay): the
  video output equals the tile core bench's picture exactly, on five frames in both modes, with the image fast
  loaded or streamed in. A scan-out bug was found this way and fixed: a field's first three lines were fetched with
  the previous field's row parity. Then all 58 captured frames, in both modes, six fields each, with the DDR3 model
  busy 15% of the time and 30 clocks late (`../work/aw2d/sys_all.sh`): 116 runs, every one exact, no late field.
- **Quartus:** 13,703 ALMs (33%), 208 M10K, 53 DSP blocks. The 81 MHz clock meets setup with 0.40 ns to spare and
  hold with 0.25 ns.

| Block, in the board build | ALMs |
|---|---|
| Tile core | 3,456 |
| List builder | 2,321 |
| DDR3 arbiter, frame-buffer writer, scan-out | 427 |
| The player's controller | 372 |
| Framework without the scaler | about 4,250 |
| HDMI scaler | 1,879 |

## What a 2D core would add up to

For a CRT-only build of the ten games, with the measured parts in place:

| Block | ALMs | Basis |
|---|---|---|
| Framework without the scaler | 4,250 | measured in the board build |
| SH-4 integer core | 7,500 | HS3's measured blocks plus store queues |
| FPU arithmetic | 1,214 | measured alone (`rtl/sh4_fpu.sv`, `sh4.md`) |
| FPU registers and moves | 800 | estimate |
| AICA's ARM | 1,265 | measured alone (`rtl/aica_arm.sv`, `aica.md`) |
| AICA's voices, DSP, timers | 5,200 | estimate |
| Glue | 3,000 | estimate |
| 2D renderer: tile core | 3,460 | measured in the board build |
| 2D renderer: list builder | 2,320 | measured in the board build |
| 2D renderer: DDR3 arbiter, frame-buffer writer, scan-out | 430 | measured in the board build |
| 2D renderer: registers, the stream from the CPU, lists for two pictures | 1,000 | estimate |
| **Total** | **30,440** | **73% of 41,910** |
| with the HDMI scaler | 32,320 | 77% |

More than half of that total (57%) is still estimated, and the two largest estimated blocks (the SH-4 integer core and the
AICA's voices) are projects of their own.

## What is not shown yet

- **A real board.** The pictures agree with MAME's renderer, which is itself an emulation with known errors. The
  colour arithmetic in particular differs between the two by a step or two everywhere, and nothing here says which
  is the chip's.
- **The board.** The player build is ready but untried: whether the real DDR3 keeps up, and how 480i and 240p look
  on a CRT and over HDMI.
- **The parts between the renderer and the CPU.** The registers the game writes, the stream's path from the CPU, a
  list memory that holds two pictures (one being built, one being drawn), the background plane's colour read from
  video memory. 1,000 ALMs is an estimate.
- **More of each game.** Twelve frames a game from the first minute of play. Later stages may send a format the
  list builder does not read, or more than 127 primitives over one tile.
- **Exactness.** Colour rounding follows this design's model, not the chip. The flicker filter (the games' Y_COEFF
  0x8040) is done in the frame player's scan-out from the frame buffer's rows (docs/player.md). In a running game, the
  rows above and below would come from the field before, a frame older than the board's.
- **Timing in a full device.** The clocks above were reached with the device 5% full.

## The 3D parts of the games around the CPU (2026-11-28)

The renderer is in the whole machine now (`holly_pvr.sv`), and some of the games it serves draw part of their
picture in 3D: The Rumble Fish's fights, Dolphin Blue's intro and stages, Demolish Fist throughout. Frames of them
from Flycast (`../work/awprof/shape-run/dump_run2.sh`, every 200 vblanks to 4,200; The Rumble Fish's fight from an
earlier capture) were drawn through the tile core's bench as the machine draws them (`-ta`: the lists from the game's
polygon stream through the list builder's model) and through `tools/r3d` (the study renderer: per-pixel depth,
perspective, the chip's translucency order), side by side (`../work/r3d/cmp3d.sh`, `why.sh`, `whyall.sh`). The bench now
says which textures and polygons it leaves out and why. What was wrong, in the order of what shows most:

1. **Mipmapped VQ textures**: The Rumble Fish's backgrounds (2,208 of 2,400 triangles), Demolish Fist's title tunnel
   and stages (up to 2,452). The largest level's codes follow the smaller levels' (6, 0x16, 0x56 ... bytes after the
   codebook), which the texture unit did not know, so it drew the smallest levels' codes as the picture: garbage.
   **Fixed**: the record carries a bit for it (bit 56 of its first word) and the texture unit adds the level's offset to
   a code's address; mipmapped textures are also taken as square (their height from the width's field), as MAME does.
2. **Intensity polygons with an offset colour**: Dolphin Blue's dolphin (about 100 polygons, 4,500 vertices a frame) was
   not drawn. **Fixed**: the list builder reads the face offset colour from the header's second half and gives the
   primitive the first vertex's offset intensity times it (the core has one offset colour a primitive: the dolphin's
   highlights are flat per triangle).
3. A triangle with a coordinate out of the core's range (more than 1,024 pixels from the screen's corner) or too large
   is left out: up to 2,042 a frame in Demolish Fist, 969 in Dolphin Blue (holes in grounds, water and models).
   Measured since (`far.sh`, and the list builder's model with `-far 1`, an experiment: a far triangle's longest edge
   halved until the pieces are within range, pieces off the screen left out): most of those vertices belong to
   triangles that miss the screen anyway. What would be drawn is 29 to 45 pieces a frame in Dolphin Blue (the faces
   of some buildings) and 5 in Demolish Fist, at most four halvings deep; on the board those are the black wedges
   in Demolish Fist's floors near the camera. By the farthest corner of the triangles that reach the screen: most
   within 2,048 pixels, many within 4,096, a few up to 32,768 and very rarely more. **Fixed up to 4,096 pixels** (the
   list builder's coordinates reach that far already, and its sums are wide enough): the limit was the tile core's
   32-bit edge values. An edge whose steps reach 2^19 is now scaled down by one or two bits until they do not, and
   every edge's value at the first pixel is clamped to +-2^30; with steps below 2^19 its sign over the screen stays
   right, so the clamp changes no pixel, and the scaling moves an edge a few thousandths of a pixel. The halving
   experiment is gone again. Corners beyond 4,096 pixels are still left out (a few a frame at most). **Since then up
   to 32,768** (2026-11-29): the list builder's coordinates have 24 bits, its products and sums 53, its divisions take
   numerators of 52 bits by denominators of 50, and an edge is scaled by up to 6 bits; the model (`lbmodel.h`) does
   the same in 128-bit arithmetic where it must. In-range triangles get the same numbers as before (every captured
   stream word for word). What it gains is small: most such corners belong to triangles off the screen anyway
   (Dolphin Blue's frame at 2,600 vblanks draws 23 more, Demolish Fist's at 2,400 four; Knights of Valour's at 2,100
   none). Its new long paths (the edges' scales, the bounding box, the depth plane's exponent) take a clock more
   each: alone it closes 81 MHz with 1.76 ns to spare, 3,690 ALMs.
   **Still open** (2026-11-30): corners beyond 32,768 pixels (fixed up to 2^23 pixels in commit 410eba4, then
   taken out again for room: 974 ALMs, with the chip at 99% and 115.7 MHz placements needing space). Knights of Valour's tower intro (the owner's "small black
   plane", build `ai`) has sky triangles with one or two corners at 0.7 to 2.2 million pixels, 1 / w = 1.0 there
   (`~/awprof/dumps_kovtower`, captured every 25 vblanks from 300): at 1,975 and 2,001 vblanks seven of the 55 such
   triangles reach the screen, and leaving them out leaves 11,060 and 75,803 pixels black (a wedge at the right).
   Clipped to +-8,192 pixels before they are made (a floating-point experiment on the model, the pieces a fan, every
   attribute at the new corners linear on the screen) the wedges are gone and the frames match r3d's. For the RTL
   the arithmetic can stay as narrow as it is: a far coordinate kept as its rounded mantissa at a scale of its own
   (2^(exponent - 141)), the triangle's deltas from a corner on the screen side (at the far corners' common scale
   where they involve one), every edge measured from a corner it holds that is in range, and the two products of an
   attribute's step put on one scale; a triangle with no corner in range stays left out.
   **Back** (2026-12-01, 410eba4 again, merged with the 240p fix: the v span is taken again after the corners are
   turned round, as the x and y spans are): `tb_lb` RTL against the model word for word on 90 random streams (with
   far corners, 240p, small primitives) and all 330 captured streams; `pvr_all.sh` 58 of 58 frames with 0 pixels
   differing; Knights of Valour's two tower frames 11,095 and 75,764 black pixels -> 1 and 4. Demolish Fist's intro
   leaves 50 to 79 triangles a frame out of range without it, 0 to 63 with it (those with no corner in range); its
   frames at 700, 900, 1,000 and 1,500 vblanks draw the same pictures either way. It fits with the entry cache
   tied off (6. below): build `fx6`, 95% of the chip; on the board the tower intro's black wedges at its right edge
   are gone.
   **Wider** (2026-12-05): far coordinates up to 2^31 pixels (float exponents 141 to 157, the scale 5 bits; a
   saturating shift where a far value's scale is below the triangle's), for Demolish Fist's corners at 2^25 to 2^27
   pixels. Over the 842 captured 3D frames the triangles left out for a coordinate out of range go from 1,937 to 540
   in Demolish Fist and from 30 to 18 in Dolphin Blue (the rest are beyond 2^31); triangles whose three corners are
   all far (Knights of Valour 8,125, Demolish Fist 622, Dolphin Blue 351, Dirty Pigskin 38) are still left out.
   Every captured stream word for word against the model, every bench frame as before.
   **Cracks between far triangles** (2026-12-05): a scaled edge's steps were floored, and the neighbour sharing the edge
   has the negated steps, so the pair lost a unit a pixel stepped from the first pixel (their shared edges summed -415
   to -518 in Knights of Valour's frames): single pixels of what lies behind between them. The steps are now rounded
   up (`aw2d_lb.sv`, `lbmodel.h`): the walk goes only right and down from the first pixel, so each edge errs outward
   and the two overlap by that much instead. `tb_lb` RTL = model on every stream; of about 70 frames of Knights of
   Valour's tower and dragon intros 10 change (1 to 17 pixels), their isolated pixels against r3d 85 -> 80 (the
   others have other causes).
4. A tile holds at most 127 entries; busy 3D tiles drop what comes last (up to 3,065 entries a frame), often the text
   and the meters drawn over the 3D, or the background drawn after the models (on the board: black squares around
   Dolphin Blue's ships in its intro, scenery showing through its black bars). **Fixed**: 511 entries a tile, in
   blocks of 512 (`tiles.sh` in `../work/r3d`: the busiest tiles of the 3D frames want up to 771 in Demolish Fist, 528
   in Dolphin Blue, 513 in Extreme Hunting 2). The tile core's entry memory was two M10K blocks already (128 x 61
   bits); it reads a tile's entries in bursts of up to 128. With 511 two tiles of Demolish Fist's intro still dropped
   the sky behind the helicopter's rotor (734 entries: a black box beside it), so it is **1023 entries a tile**, in
   blocks of 1024, and the entry memory seven M10K blocks. A list buffer stays 4 MB (8 MB since 2026-12-02: Dolphin
   Blue's first stage wants 13,700 records, `system.md`): the entries take 2.4 MB of it,
   the records the rest (about 9,000 primitives of 24 beats; Demolish Fist's busiest frame has 3,200), and a primitive
   whose record could pass the buffer's end is left out (before, it would have run into the next buffer).
   The owner still saw a black box on the helicopter by the sun in build `ai`: captured every 10 vblanks
   (`~/awprof/dumps_dfintro`), the helicopter far away wants up to 1,349 entries of one tile (1,230 to 1,310 vblanks,
   all but 1,280 over 1023; the box, one tile, moves from tile (7,2) to (8,2), so it flickers). Most of them are the
   distant model's triangles that cover no pixel centre at all (639 of 1,254 at 1,300). **Fixed**: a triangle whose
   bounding box is within 2 x 2 pixels and covers none of their centres gets no entries, its record's place taken by
   the next (the list builder tests the four pixels with the edge values it writes, the tile core's own test, so no
   pixel changes). The busiest tile of those frames then wants 836 at most.
   The owner then saw a see-through box come and go on the left of Dolphin Blue's intro (2026-12-06). Captured from
   the start (`~/awprof/dumps_dolstart`), the busiest tiles want up to 1,116 entries; the translucent intro picture,
   drawn last, was what 1023 dropped (frame 919: the box at pixels 32-63, 256-287, against Flycast's picture).
   **Fixed**: **1535 entries a tile**, in blocks of 1536 (the counts 11 bits each), and the tile core's two entry memories
   2,048 deep (were 1,024). The entries take 3.7 MB of an 8 MB list buffer, the records the rest (about
   22,000 primitives of 24 beats). Frame 919 then matches Flycast's picture, and the pictures of every captured 3D
   frame whose tiles stayed within 1023 are unchanged.
5. One depth a triangle (its first vertex's) and texture coordinates without perspective: floors and large ground
   polygons warp, some overlaps are wrong (Demolish Fist: the trees' trunks cut off where they meet the ground, the
   water drawn over the grass in strips). **Depth fixed**: a polygon triangle whose corners' depths differ gets a
   depth plane, which the tile core interpolates like a colour and tests per pixel. Block floating point, as the 3D
   study chose (`other_games.md`): the list builder puts the three depths (1 / w, floats) on the scale of the largest
   exponent, as integers whose largest is that depth's 24-bit mantissa, and makes a plane through them with its
   attribute arithmetic (four more fraction bits); the record carries the exponent. Per pixel the core turns the
   plane's value back into float bits (its highest one bit, a shift; two stages beside the texel pipeline, which now
   carries the value) for the test and the tile buffer. Rectangles and sprites keep one depth (a sprite's fourth
   corner has none), and translucent entries are still sorted by their first vertex's depth. Demolish Fist's stage
   frames now match the study renderer's (`r3d`) where they did not. **Perspective fixed too**: a textured
   triangle with a depth plane gets planes of u / w and v / w instead of u and v: the list builder multiplies each
   corner's u and v by its depth on the depth plane's scale (three products each through its one multiplier) and
   shifts them down so that the largest stays below 2^24 (by the bit lengths of the two factors, so the products
   need not be kept), shifts that the record carries. The tile core divides per pixel, in six stages between the
   walker and the texture unit that move together with it: the depth normalised, its reciprocal from a table of
   1024 (each step's middle) and one Newton step (2^-16, what the 3D study found enough: `other_games.md`), times u /
   w and v / w, shifted to texels; half a texel back where filtered. Three DSP blocks and an M10K for the table;
   primitives without it go to the texture unit as before, so the 2D games draw exactly as they did. Demolish Fist's
   floors and Dolphin Blue's water lose their bends (r3d's pictures, side by side).
6. Speed: these frames take 1.2 to 2.9 million clocks to draw against a field's 1.35 million (The Rumble Fish's fight
   1.5 million: its demo at half speed). Three quarters of it is walking the triangles' bounding boxes a pixel a
   clock, about half of those pixels outside the triangle. **Faster**: where one edge is below zero at both ends of
   the next 8 (or 4) pixels of a line, all of them are outside, and the walker passes them in one step (the edges'
   values 3 and 7 pixels on come from steps of their own, set when the edge is loaded; every attribute steps 8 or 4
   times as far). Same pictures; Dolphin Blue's heaviest frame 2.16 -> 1.48 million clocks a field, Demolish Fist's
   2.19 -> 1.66 and 1.84 -> 1.42, and the 2D games that draw triangles gain too (Samurai Shodown VI's heaviest frame
   1.19 -> 1.06 million, Sushi Bar's 0.91 -> 0.62).
   Demolish Fist then spent 7 to 35% of a heavy frame sorting its translucent entries (tiles of up to 771, an
   insertion sort: quadratic; Dolphin Blue under 1%). **Faster**: a stable merge sort, runs of 1, 2, 4 ... merged
   from the entry memory into a second one and back (two clocks an entry a pass; seven more M10K blocks), and none at
   all when the translucent entries arrive in order already (checked as they are loaded: they come last first, so
   each must be no farther than the one before), as sprites of one depth do. Same pictures; Demolish Fist's frame at
   2,400 vblanks 1.54 -> 1.15 million clocks a field.
   Between two primitives the core waited for the last one's pixels to leave the texture unit and the stages after
   it (about 16 clocks), then unpacked the next record (a beat a clock, up to 24). **Overlapped**: the next record is
   unpacked as soon as the last pixel is walked; what the stages after the walker read (the control word, texture
   address, depth, offset colour, depth exponent and perspective shifts) waits in shadow registers until they are
   empty (`S_SWAP`), and the walker's own registers take their values at once. Same pictures; Dolphin Blue 1.58 ->
   1.44 million clocks a field, Demolish Fist 1.64 -> 1.48, Samurai Shodown VI 0.65 -> 0.62, KOF XI 2% less.
   The list builder was then the slower half of a 3D picture (`../work/r3d/lbspeed.sh`; `tb_lb -prof` gives its
   clocks by state): Demolish Fist's heaviest frame took it 3.09 million clocks against the tile core's 1.68, Dolphin
   Blue's 2.07 (1.47), The Rumble Fish's fight 0.84 (1.04). The game waits for it: the CPU's stores to the tile
   accelerator stop while it is behind. 57% of its time went to the divider, a quotient bit a clock, an attribute's
   two steps in turn. **Faster**: two dividers, two quotient bits a clock each (of the remainder and the next two
   bits, the largest of 0, d, 2d and 3d not above it; 3d made once a primitive), the two steps side by side; the
   attributes overlapped (while one is divided, the next one's products are made and wait if need be, and the one
   before has its first value made and written); a word for the list memory goes out in one clock, the next waiting
   only until it is taken, an attribute's or an edge's second word sent early where nothing else is written. Same
   lists, word for word (`tb_lb` on random streams with the memory busy and the stream gapped, and on every captured
   frame); Demolish Fist 3.09 -> 1.17 million clocks, Dolphin Blue 2.07 -> 0.85, The Rumble Fish 0.84 -> 0.39,
   Knights of Valour 0.29 -> 0.15. Two long paths there were cut with a register each on the way (an edge's scaled
   steps, a perspective triangle's scales): the list builder alone closes 81 MHz again (3,382 ALMs, 7 DSP blocks, 0.91 ns
   to spare at the cold corner).
   On the board it was slower still (build `ag`'s debug build at 101 MHz, `../work/board6/slow.sh`): The Rumble Fish's
   fights made a picture every third field, two of the three spent in Sammy's library's loop that sends the vertices
   to the tile accelerator (32 bytes a store queue, `PREF` to send it: 8C1EA5A2-8C1EA664), the CPU at 3.2 and 9.5
   clocks an instruction there, waiting; Demolish Fist a picture every ninth field, in the same loop (8C1061FE-
   8C1062C0) at up to 16 clocks an instruction. That is about 1,100 system clocks a primitive, four times what the list
   builder needs. The rest is its writes: every word of the list memory was a DDR3 write of its own, and the arbiter
   lets a write go only when no read is in flight (or after 32 clocks), while the tile core drawing the picture
   before reads textures all but continuously and the CPU, the scan-out and the sound chip use the same port.
   `tb_pvr -ahead` (each stream sent while the picture before is drawn) shows it: The Rumble Fish's stream 0.40
   million clocks alone, 0.64 while drawing, 0.98 with the DDR3 model slower (`-busy 30 -lat 60`). **Gathered into
   bursts** (`aw2d_wcomb.sv`): the words of one aligned block of eight (a record's, in any order; the headers) are
   collected and written as one burst, the words not written masked; a word for another block hands the block on;
   the lists count as built when the last has gone. 0.51 and 0.77 million clocks; the entries (one word each, each in
   its tile's block) are what still go one at a time. Same pictures (`pvr_all.sh`: 58 frames, and The Rumble Fish's,
   Demolish Fist's and Dolphin Blue's 3D frames: 0 pixels differ). With the entries not written at all (an experiment)
   the stream takes 0.40 and 0.41 million clocks while drawing: they were nearly all of what was left. A tile's
   entries are consecutive words, and a primitive's go mostly to the tiles the one before used, so **an entry cache**:
   the list builder marks its entries (`lw_ent`), and they go to 16 blocks of eight words, matched by their block's
   address, a new block taking the next in turn (the one there written first, and the one after it a step ahead).
   `../work/r3d` (`entcache.cpp`, the model's entries in order) counted 2.5 to 3 entries a block write with 16 blocks
   (3 to 3.6 with 32), against one. Records and headers keep the collecting block, now not broken up by entries.
   All the blocks' words are in one RAM (144 words), one flush stage reads a block out as a burst. 0.46 and 0.53
   million clocks; same pictures (58 frames, the three 3D frames, three 240p frames with the slower DDR3 model). **Taken
   out again** (2026-11-29, 873644b reverted): the builds with it (`aj`, `ak`, `al`) were never right on the board. In
   `ak` Fist of the North Star's pictures turned into large flat-coloured blocks over their upper part from its third
   capture on, where `ai` without it plays the game right; `aj` stopped in the same game. **Found and back**
   (2026-12-01): an entry word taken into the very block handed to the flush queue in the same clock (a hit: the
   block is marked queued only at the clock's end) was written into the RAM, but its bit was missing from the mask
   the queue took, so it was never written to DDR3. The memory then held the tile's entry of the picture before: in
   the simulation that was nearly always the same word (the same frame drawn again), on the board a moving scene's.
   `sim/aw2d/tb_wcomb.cpp` (`run_wcomb.sh`) found it at once: random records and entries, each address written once
   with data of its own, the memory busy at random and filled with a pattern beforehand, every word checked after
   each picture: about 150 entries lost in 350,000 at every seed and busy level, none with the bit added to the
   queued mask. Then 58 frames with 0 pixels differing (`pvr_all.sh`); on the board (build `ec1`, seed 1, timing
   met, 93% of the chip) Fist of the North Star's attract and demo fight right, and the quick 115.7 MHz check passed.
   The Rumble Fish's stream drawn a field ahead (`tb_pvr -ahead`): 0.52 -> 0.44 million clocks, 0.90 -> 0.52 with the
   slower DDR3 model; Demolish Fist 0.59 -> 0.56, Dolphin Blue 0.94 -> 0.90. On the board (debug builds, 115.7 MHz)
   it moves little: The Rumble Fish's fight still makes a picture every second field (its drawing takes 1.48 million
   clocks against a field's 1.35, and the CPU is busy for 1.56 fields of every two, 1.63 before), Dolphin Blue's
   demo one every second or third as before (one stretch 33% -> 41% of the fields). **Tied off** the same day
   (`holly_pvr.sv`: `i_ent` low, every word through the record blocks as before it; synthesis drops the cache,
   about 370 ALMs): with it the far corners (3. above) did not fit (4,208 LABs of 4,191), without it they do (95%),
   and Knights of Valour's tower is a fault the owner sees where the cache's gain is not. `tb_wcomb -noent` tests
   that path; the cache comes back when room is made.
7. Polygons with float colours were read past and not drawn (2026-11-30). Block Pong-Pong draws its ball, the ball's
   and the paddles' shadows and the fairy with them (non-textured, translucent, Gouraud: 55 to 63 polygons, about
   2,600 vertices a frame; `~/awprof/dumps_blokpong`, captured every 50 vblanks from 1,500), so the owner saw no ball
   in build `ai`. The profile has them in Bass Fishing (74% of its triangles, textured ones too), Maximum Speed,
   Extreme Hunting and Clay Challenge (about 31% each), Faster Than Speed (10%): the "many glitches" and "black planes"
   the owner noted there may be these. **Fixed**: the list builder reads them, a colour as an intensity is read (the
   float clamped to 0..1, times 255); a textured vertex's colour and offset colour come in its second 32 bytes. Block
   Pong-Pong's ball, shadows and fairy are where r3d has them. What still differs there is the order of translucent
   polygons: everything in that game is translucent, and with each primitive sorted by its first corner's depth and
   writing its depth, a primitive sorted earlier can hide parts of one behind it that the chip, which sorts per pixel,
   would draw first and blend over (the walls under the paddles' shadows show streaks; a star effect blended with the
   destination's alpha leaves a black sliver over the bottom wall at 3,900 and 4,500 vblanks). Not writing a
   translucent primitive's depth is no better: then a paddle's face loses its lower half to the floor drawn after it.

8. Translucent pixels with alpha 0 wrote their depth (2026-12-01). The chip sorts translucent polygons per pixel, so a texel nothing can be seen of hides nothing; here, sorted per primitive, its depth kept out what came after it and lay behind. NeoGeo Battle Coliseum draws its whole picture translucent (its stages, the fighters, the people in the background): on the board black blocks around the sprites and black wedges across the stages, two demo fights in three. **Fixed**: a pixel blended source alpha / inverse source alpha with alpha 0, which leaves the colour as it was, now leaves the depth as it was too (`aw2d_core.sv`, the model in `tb_core.cpp`). 139 frames of its attract from Flycast (`~/awprof/dumps_ngbc`, every 300 vblanks): the pixels black here that `r3d` draws, 43,981 -> 171 at 8,400 vblanks, 41,367 -> 333 at 7,200, 38,136 -> 3,526 at 35,400. Of the other captured frames (266) about 40 change, all 3D: 1.42 million pixels nearer `r3d`, 90,000 farther (Block Pong-Pong, Bass Fishing, Extreme Hunting 2, Maximum Speed, Dolphin Blue, Demolish Fist); the 2D games' frames are unchanged. RTL = model on random scenes (240p too); `pvr_all.sh` 58 of 58.

9. Knights of Valour's beast summon (its gameplay demo, and in play): grey and black wedges and boxes across the glow
   and fire (the owner, 2026-12-04; Flycast's frames every 10 vblanks from 4,900, `~/awprof/dumps_kovdragon`, through
   the bench reproduce it). The effect triangles pass the camera: two corners 2^19 to 2^23 pixels away with 1 / w = 1.0
   (the nearest depth there is), the third on the screen at 1 / w near 0.0002. The planes are right (at a probed pixel
   the model's depth and texel match `r3d`'s to a texel); what goes wrong is the order and the depth translucent pixels
   write. **Fixed** (the same kind as 8.): a translucent triangle adding black (one / one with texel 0) wrote its depth
   and hid the white glow behind it (a black wedge at 5,260 vblanks); now a pixel whose source term is zero and whose
   destination factor is whole (255) in every channel, the colour left as it was, leaves the depth as it was
   (`aw2d_core.sv` p9_unseen, `tb_core.cpp`); 8.'s case is one of these; opaque and punch-through pixels (one / zero)
   never are. RTL = model on random scenes (busy, 240p). **Open:** the glow at 5,400-5,440 vblanks still loses to a
   full-screen veil: sorted by its first corner's depth (a far corner's 1.0), it ties with the veil, is drawn after it
   and fails its depth test. Sorting such a triangle by its corner in range draws that glow, but hid the beast at 5,320
   and holed the swirl at 5,210 (drawn earlier, its depth then hides what the chip, sorting per pixel, blends): tried
   and taken out. What would fix both is per-pixel order for translucent layers, or not letting translucent depth
   hide translucent layers where the order cannot matter.
   On the board (build `20261205s`, the owner, 2026-12-06): Knights of Valour's intro without its black planes and
   wedges.

10. Large translucent polygons in the wrong order (the owner, 2026-12-10: Clay Challenge's black shapes on the ground
    and black ragged edges on its explosions, Bass Fishing's water olive with an orange middle at the docks, Block
    Pong-Pong's tile partly see-through when hit, Dirty Pigskin's field showing through the black bar at the bottom).
    All four through the bench from Flycast's frames. One cause: a translucent triangle was sorted by its first
    corner's depth everywhere. A ground or a water surface drawn translucent, or a triangle with a far corner, then
    went before or after everything else whole, and where it lay behind what was already drawn it failed its depth
    test (Clay Challenge at 2,110 vblanks, pixel 100,150: the ground drawn last, behind the glow: the background's
    black stayed). **Fixed** (2026-12-11): a translucent triangle with a depth plane is sorted per tile, by the
    plane's value at the tile's middle (wherever the triangle lies in the tile), kept within its corners' depths
    (`aw2d_lb.sv` B_Z0..B_K2, `lbmodel.h`; the tile core is unchanged, it sorts by the entry's key). Pixels more than
    16 off `r3d`'s per-pixel picture, before -> after: Bass Fishing 408,259 -> 68,245 (10 frames), Clay Challenge
    120,415 -> 21,255 (12), Block Pong-Pong 375,394 -> 269,878 (51), Knights of Valour's summon 2,758,141 -> 615,196
    (67) and attract 592,319 -> 245,420 (101), NeoGeo Battle Coliseum 62,824 -> 34,131 (139), Demolish Fist's intro
    123,231 -> 119,885 (91). Tried and worse: the depth at the middle of the triangle's part of the tile (Block
    Pong-Pong 490,988: wall blocks lost beside a paddle); the per-tile key only for triangles of 3 or 5 tiles.
    RTL = model word for word on 160 random streams and every captured stream; `regress.sh` clean. What stays wrong
    is order inside a tile (polygons that cross there), which only per-pixel order would mend.

11. Victory Furlong's horse see-through under the red veil (the owner, 2026-12-10; the race replay's close-up at
    about 11,000 vblanks, through the bench from Flycast's frames). The game draws a white flash with the depth test
    "always" at depth 0.02, behind the horse (0.043 at pixel 150,200), then the red veil at 0.025 with "greater or
    equal". The flash wrote its depth over the horse's, and the veil then passed where the horse should hide it.
    The chip tests a translucent layer against the opaque depth only. **Fixed** (2026-12-11): a pixel from the
    translucent list never puts the depth back (record bit 60 says the list; `aw2d_core.sv` p9_z, `tb_core.cpp`).
    Pixels more than 16 off `r3d`'s per-pixel picture at 11,030 vblanks: 47,783 -> 524; every other captured set
    unchanged to the pixel. RTL = model on random scenes; `regress.sh` clean. (`r3d` prints what it draws at one
    pixel with `R3D_PROBE=x,y`.)

12. Demolish Fist's intro: thin strips of sky inside the cabin window's white frame (the owner, 2026-12-10; 1,500
    to 1,660 vblanks). The frame is three translucent layers within 0.001 of depth, their planes steep, so the
    order by the tile's middle is wrong at some pixels: a faint glass layer (alpha 0x30) came first, wrote its depth,
    and the solid white layer behind it failed the test. **Fixed** (2026-12-11): a translucent pixel that keeps half
    or more of the destination in every channel (the destination's factor 128 or more) leaves the depth as it was,
    like one that adds nothing; a layer behind it drawn late is then blended over it instead of lost. Pixels more
    than 16 off `r3d` per pixel: Clay Challenge 21,255 -> 4,649, KOV dragon 615,196 -> 546,903, KOV attract 245,420
    -> 228,755, Victory Furlong 18,991 -> 17,207, Demolish Fist's intro 119,885 -> 116,494, Bass Fishing 68,245 ->
    67,562; Block Pong-Pong 136,376 -> 137,044; the rest unchanged. RTL = model; `regress.sh` clean.
    The same rule cures two faults found after it: Demolish Fist's boot, wedges in the heel plate for about ten
    pictures after it lands (seen only on the board: the core's vertex values differ from the emulator's in the last
    places, enough to turn the layers' order; drawn from the board's own polygon words read out of DDR3), and Block
    Pong-Pong's paddle, a hole where the hit's glow lies over it (frame 2,965 of the dense capture).
13. Dirty Pigskin Football's guide panel in the play demo ("DEFENSE / DIVING TACKLE / ..."): the text dim, hard to
    read (the owner, 2026-12-10, photo 37; missed until 12-11). The game is the only one of those profiled that
    asks the chip **not** to sort its translucent polygons: bit 29 (pre-sort) of its region array's entries is set
    (the long entries, FPU_PARAM_CFG bit 21; with the short ones the bit is ISP_FEED_CFG's bit 0), so the chip draws
    them in the order sent, as a plain depth buffer. It sends the dark panel (depth 0.9, test always) and then the
    white text (depth 0.5, test always); sorted far to near, the panel covered the text. `r3d -sort pixel` drew it
    dim too: a reference that sorts is no reference for this game. **Fixed** (2026-12-11): `holly_pvr.sv` keeps
    REGION_BASE, FPU_PARAM_CFG's bit 21 and ISP_FEED_CFG's bit 0, and at STARTRENDER, after the background, reads
    the region array's first entry over the 32-bit path (and the second's first word if the first has no list:
    the games put a dummy there; Flycast's `getRegionTileAddrAndSize`); the bit goes with the picture's buffer to
    `aw2d_core` (`presort`), which then skips its sort (the entries are drawn as sent) and takes its translucent
    pixels as plain ones (rules 11 and 12 are for the sorted case). The scoreboard at the top of the demo and
    "PUSH START BUTTON / CREDIT(S)" in the demo's bottom bar, both lost before, are there too. The tile bench reads
    the bit from the dump (`AW_PRESORT=0/1` overrides); `tb_pvr` writes the three registers. RTL = model.
14. Dirty Pigskin Football's title: noise in its top 47 rows, 512 pixels wide, for about 0.7 s before the play demo
    (the owner, 2026-12-10). Caught in the board's frame buffer (`work/board6/gamecap.sh`, `noisetl.sh`). After its
    last title picture the game sends no polygons for 1.3 s and loads the demo, the first block (47,808 bytes = 46.7
    rows of a 512-texel-wide texture) over the title's background texture, but still writes STARTRENDER every
    frame, without flipping the frame buffers. The chip would draw the old lists again, with the new texels, into
    the buffer that is not shown; Flycast draws nothing (its first STARTRENDER takes the TA context away). This
    core, which shows whatever was rendered last, drew and showed it: on the board the texture's write, the texture
    copy's pass and the frame buffer's change follow each other 17 ms apart. **Fixed** (2026-12-11): a STARTRENDER
    for lists that one has drawn already (`taken`, cleared when new lists are begun in the buffer) raises render
    done and draws nothing. `tb_pvr`'s modes unchanged.

The fixes keep the ten 2D games' frames exactly as they were (`regress.sh`: the list builder against its model and
the core against its model on every captured frame, word for word and pixel for pixel; the pictures against the
floating-point path's the same as before), and the random scenes now include mipmapped VQ textures.

Dolphin Blue's demo on the board then showed its two fields' rows from pictures seconds apart (the lines of one
picture interleaved with those of an older one). Each parity's draw took about 1.5 fields with a new picture waiting at
every blank, so each draw began two fields after the last, at the same field parity, the coming field's, and the other
parity's rows kept an old picture. **Fixed**: at a blank with both parities to draw, the one holding the older picture
goes first (the coming field's when they hold the same, as before, so the 2D games are drawn as they were). `tb_pvr
-loop` now reports how far apart the two parities' pictures get: a Dolphin Blue frame with the DDR3 model slowed (`-busy
30 -lat 60`) was 29 pictures apart with one parity never drawn, and is 1 apart now; the 2D games' loops and all 58
captured frames (`pvr_all.sh`) are as before.

## Culling (2026-12-02)

The ISP word's bits 28:27 give a polygon's cull mode: 0 none, 1 drop a triangle whose area is below `FPU_CULL_VAL`
(the "small" test), 2 also drop one whose area is negative, 3 one whose area is positive; the sign is the other way round
for a strip's odd triangles, whose corners turn the other way. The list builder now culls by orientation (modes 2 and
3): a triangle's determinant (corners as sent; the far corners' turning round and scale keep its sign) against the mode,
flipped by the triangle's place in its strip (a sprite's two count as a strip's first). The model (`lbmodel.h`) does the
same, and the RTL equals it on the random streams (whose ISP words are random, cull modes included) and on all 544
captured streams, normal and 240p. The small test is not done.

What the captured frames ask for (`cull.py`, Flycast's rule, over `~/awprof/dumps*`): no Atomiswave polygon asks for
culling by orientation. The 3D games use mode 1, and its small test would drop slivers whose area is below the register's
value: 40,517 of Demolish Fist's intro's 546,313 triangles (91 frames), 6,536 of 209,340 in `dumps3g`, 516 of NGBC's
22,058, 204 of the 2D games' 17,214. The list builder already leaves out a triangle within 2 x 2 pixels that covers none
of their centres; whether the longer slivers show is not measured yet. So the change draws every captured Atomiswave frame
as before; it is there for the scenes and games the captures do not hold.

The small test is a bench option (`tb_core -smallcull`, FPU_CULL_VAL from the dump's registers): every 3D capture (422
frames) drawn with and without it, 0 pixels differ, and the tile entries and clocks a field are the same within 0.04%
(the triangles it drops cover no pixel centre, and most were left out already as such). It stays out of the list builder.

## Far rectangles (2026-12-03)

Dolphin Blue's title fades to white under a full-screen quad, a strip of four untextured vertices of one colour with its
corners 128,000 pixels off the screen: its two triangles have no corner in range and were left out, so the title cut
to the game instead (the one primitive in all the captures left out while covering pixels: `farcov.py`, 59 frames of
the game's start from Flycast). A strip's rectangle with a far corner is now a rectangle when it looks the same
everywhere (no texture; one colour when Gouraud shaded; one depth): saturated to the 24 bits its corners cover the same
pixels and every step is 0. Its corners are compared exactly (a far coordinate by its mantissa and scale too, as two
far values saturate alike). A sprite with a far corner is still left out. `tb_lb`'s random streams now hold such quads
(some textured, some of two colours, some one corner off by 1,000 pixels), RTL equal to the model; every capture as
before; the title's fading frame against `r3d`: 286,576 pixels differing, now 0.

## Renders to a texture (2026-12-05)

A render whose STARTRENDER comes with FB_W_SOF1 bit 24 set goes into texture memory, for the game to draw with
afterwards. The core does not draw such a picture into video memory, and it used to show it like any other: the latest
STARTRENDER's picture is the one shown. Demolish Fist's character select renders, every other frame, its picture and
then a texture of its own (4444, 512 x 480 at 0x6DE020: a dark overlay drawn over the picture), so the board showed
that texture's render, a black screen, while the music played (the owner, 2026-12-05, on every build). A render to a
texture is now not shown (`holly_pvr.sv`: its buffer is not handed over; render done as before), and the select screen
is drawn. The texture keeps what the game uploaded there (`../work/board6/mem_dfsel_aero2`, a board grab on the black
screen: the select picture drawn with that video memory comes out as Flycast's but for a faint overlay). `tb_pvr -rtt`:
a picture, then a render to a texture: render done comes and the picture stays shown (the old RTL showed the second).

Maximum Speed's intro (frames 369 to 694 of its start) builds a blurred title in a texture it renders into every other
frame and draws on the screen, and the texture's render reads its own last picture: without the texture drawn it is
garbage either way.

**Drawn into video memory** (2026-12-05, the same day): a render to a texture is now drawn where the game asks, after
the fields of the picture shown (`aw2d_rttw.sv`). At its STARTRENDER the core takes FB_W_SOF1 (bit 24 set, the offset
into the 64-bit path), FB_W_LINESTRIDE, FB_X_CLIP's and FB_Y_CLIP's maxima and FB_W_CTRL's pack mode (0555 with the K
bit, 565, 4444, 1555 with the alpha threshold); its buffer is held, not handed over, until the tile core has drawn it:
two passes of the field walker (both parities), in clocks free of the fields' own drawing. The tile core's pixels (now
with their alpha, `fb_a`) are packed four to a 64-bit beat, a tile row one burst, the columns and rows outside the clip
masked off; the next texture copy (`snap_req`) carries the written words to the texture reads. A second render to a
texture before the first is drawn waits in the STARTRENDER queue. `tb_pvr -rtt` now also draws a captured frame as a
565 texture (640 x 480, 2048 bytes a row) and as a clipped 4444 one (512 x 401), and checks every pixel against the
reference picture converted, the bytes outside the clip and the frame buffer untouched: 0 of 307,200 and 0 of 205,312
wrong. The frame benches are unchanged (`pvr_all`: 58 frames, 0 pixels differ; the tile core's random scenes too).
Maximum Speed's intro renders into 0x68C400 as 565 (1,024 pixels a row, 640 x 480): played as a chain (each texture
the bench draws written into the next frame's dump), it builds up the white screen with the title's blurred trails
instead of garbage. On the board (build `20261205s`, the owner, 2026-12-06): the intro right, and Demolish Fist's
character select drawn.

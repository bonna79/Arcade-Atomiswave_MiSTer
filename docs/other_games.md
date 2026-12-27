# The other 18 games: what stood in the way, and where they stand now

The study below was written 2026-11-23, before there was a core. It expected two cores for 16 of the 28 games and
none for the other 12. It was wrong about the CPU: one core now boots all 28 (2026-12-13). The first section is
today's state; the rest is the study as written, kept for its measurements (the renderer's bit widths, fog, mip
levels), which `renderer2d.md` and `sh4.md` still refer to.

## Where every game stands today (2026-12-13)

One core, one renderer, build `20261212d`. The SH-4 runs at 73.6 MHz, or per game at up to 115.7 MHz, which is how
the owner runs every game they test (27 of 27 pass the board qualification there). The README's games table has each
game's state; by the study's groups:

| The study's group | Games | The study said | Now |
|---|---|---|---|
| A. 2D | Salaryman Kintaro, KOF NeoWave, Metal Slug 6, Animal Basket, Guilty Gear Isuka, WaiWai Drive, Sushi Bar, KOF XI, Samurai Shodown VI | the 2D core | work |
| | Victory Furlong | the 2D core | runs, slowly; played on a touch screen, which the core does not have (main folder since 12-16, the owner's call) |
| B. 3D, CPU in reach | NeoGeo Battle Coliseum | a lean 3D core | works |
| | Knights of Valour 7 Spirits | the same | works, small audio issues |
| | Maximum Speed | the same | works, with the wheel (the owner, 12-16) |
| | Extreme Hunting 2, Sega Clay Challenge, Sega Bass Fishing Challenge | the same | guns are in the core since `20261212d`; Extreme Hunting 2 past its network-board stop with its MRA's patches (12-16) and Sega Clay Challenge with its own default gun calibration (12-16): both work, in the main folder since the owner's test of `20261217b` (12-18; Extreme Hunting 2 slows in heavy 3D scenes); Sega Bass Fishing Challenge with its two trackballs (since `20261220`): works, in the main folder since the owner's test of `20261223a` (12-24; slow gameplay) |
| C. 2D, CPU too slow | Guilty Gear X ver. 1.5, Fist of the North Star | none on this board | work |
| D. 3D, CPU too slow | The Rumble Fish, The Rumble Fish 2 | none on this board | work, near full speed at 115.7 MHz (the owner, 12-13) |
| | Dolphin Blue | none on this board | works, slowdowns in heavy 3D scenes |
| | Demolish Fist, Dirty Pigskin Football | none on this board | play, slow in their heavy scenes |
| | Block Pong-Pong | none on this board | works, with its paddles (the owner, 12-13); its logo right in 240p since `20261215b` (the owner, 12-16) |
| | Extreme Hunting | none on this board | works, with the guns (the owner, 12-16) |
| | Ranger Mission | none on this board | works, with the guns, slowly (the owner, 12-16) |
| | Faster Than Speed, Sports Shooting USA | none on this board | work; Faster Than Speed slowly: in the main folder since the owner's test of 12-18 (its controls working with a fresh save), at about two-thirds of its speed in a race (20 pictures a second for its 30, its own race clock 0.68 s a second: the board, 12-18). Before: guns and a wheel are in the core since `20261212d`; Faster Than Speed reaches its race since `20261215b`, seen from a wrong place until the renderer's user clipping (12-16: its rear-view mirror's scene covered the race; right in the owner's test of `20261217b`, 12-18), its steering dead in that test with a save from 12-10, before the core had the wheel (the controller setting screen's calibration empty; with a fresh save it steers, the board 12-18); Sports Shooting USA's own gun calibration is empty, and its MRA gives the core's table when it is (12-16); in the main folder since 12-16 (the owner's two-player game: both players' shots where aimed) |

What changed against the study's reasoning:

- **The CPU.** The study took 100 MHz single-issue as the limit and 150 MHz as what groups C and D need. The core's
  SH-4 runs at 115.7 MHz on the owner's boards (timing analysis signs off 73.6 MHz only), and the work per clock
  rose: caches and a second-level cache with read-ahead, a pipelined vector unit for FTRV and FIPR, the 8-clock divide (`sh4.md`). The games that are
  still slow are bound by CPU time per picture in their heaviest scenes (`core.md`).
- **One renderer, not two.** The 2D renderer grew the study's additions instead of a second core: depth per pixel,
  perspective-correct textures (the 16-bit reciprocal with one Newton step, as measured below), a list builder
  2.4 to 2.7 times faster, an early depth check, render to texture.
- **Fog by the table is in the renderer** (2026-12-19, `renderer2d.md`; not built yet). **Still not in it:** fog by
  the vertex, modifier volumes (shadows), mip levels other than the largest, bump and YUV textures. The study's
  measurements of what each costs in pictures are below and still hold.
  Faster Than Speed (2026-12-18, the owner: its surfaces look rough beside a video of the arcade board): its race
  pictures (`r3d` on three of Flycast's frames, `../work/r3d/fts/`) change in 29 to 33% of their pixels with fog, 8 to
  12% by more than 16, the far city darkened into its night haze; mip levels change 0.15 to 0.33%. Its car shadows
  (modifier volumes) are not drawn either.
- **Room.** The study estimated 89% of the chip for a lean 3D core without the HDMI scaler. The core is at 93 to
  95% (38,809 to 39,639 of 41,910 ALMs by seed) without the scaler, with the sound RAM on the SDRAM module.

## The study of 2026-11-23

As written then; read its "cannot" and "none on this board" against the table above. The 2D-only core
(`renderer2d.md`) is for ten games. This page sorts the other 18 by what stops
them, and looks at one more core that could take six of them. The numbers come from the workload profile
(`workload.md`, `workload_tables.md`) and, for the six, from frames captured for this study and drawn by a study
renderer (`tools/r3d/r3d.cpp`).

### Where every game stood

Two things decide a game: what its pictures need from the renderer, and how fast an SH-4 it needs. A soft SH-4 in this
FPGA reaches about 100 MHz single-issue (`architecture.md`). Owner's constraint: no emulator on the board, so the CPU
has to be logic.

| Group | Games | Renderer | CPU at 100 MHz | Way forward |
|---|---|---|---|---|
| A. 2D | Salaryman Kintaro, KOF NeoWave, Metal Slug 6, Victory Furlong, Animal Basket, Guilty Gear Isuka, WaiWai Drive, Sushi Bar, KOF XI, Samurai Shodown VI | flat sprites (97.5–100% of the area) | fits, or brief slowdowns | the 2D core |
| B. 3D, CPU in reach | NeoGeo Battle Coliseum, Extreme Hunting 2, Sega Clay Challenge | 24–62% of the area real 3D | fits | a lean 3D core (below) |
| | Knights of Valour 7 Spirits, Maximum Speed, Sega Bass Fishing Challenge | 54–77% real 3D | brief slowdowns | the same |
| C. 2D, CPU too slow | Guilty Gear X ver. 1.5, Fist of the North Star | flat (97–98%) | needs about 150 MHz; more than 150 | none on this board |
| D. 3D, CPU too slow | The Rumble Fish, The Rumble Fish 2, Demolish Fist, Faster Than Speed, Block Pong-Pong, Dirty Pigskin Football, Extreme Hunting, Ranger Mission | real 3D | needs about 150 MHz | none on this board |
| | Dolphin Blue, Sports Shooting USA | real 3D | needs more than 150 MHz | none on this board |

So 16 of the 28 games could run on the DE10-Nano with two cores, and 12 cannot.

### Why groups C and D looked out of reach

The CPU, not the renderer. They need a 150 MHz-class SH-4 or more: the original runs at 200 MHz and issues two
instructions a clock. A soft core on this Cyclone V that would do that work:

- **A faster clock is not there.** The one open SH core (HS3, an SH-3) closes at about 75 MHz in static timing and
  runs at 103 MHz on boards. Double the clock is not a matter of tuning.
- **Two instructions a clock might give about 1.3 times the work.** That is still short of what most of these games
  need, at maybe one and a half times the logic of a single-issue core. With the renderer, the sound chip and the
  framework, that is beyond the 41,910 ALMs.
- **The emulated CPU on the ARM is ruled out twice:** by the owner's constraint, and by the measurement. Even with idle
  loops skipped, the work alone exceeds a frame in these games' busy seconds (`architecture.md`, "Hybrid").

A larger FPGA board would change this, but that is a different platform from MiSTer.

## Group B: a lean 3D core (the study)

These six games are within the CPU's reach. Their pictures need what the 2D renderer leaves out:

- **Depth per pixel**, not per polygon.
- **Perspective-correct textures.** u / w, v / w and 1 / w are linear on screen, so each pixel needs one division.
- **Mipmaps:** at least the right base address of the largest level, at byte offsets for VQ and 4-bit textures.
  Better, a level chosen per triangle.

**Study frames.** Six frames each, captured with the profiler like the 2D games' frames. Drawn by a study renderer
with the 2D renderer's texture and blend arithmetic plus the three features above, in floating point. On these frames
it agrees with MAME's renderer where MAME is right. Knights of Valour 7 differs from MAME in 1.1% of its pixels by
more than 16. In NeoGeo Battle Coliseum and Bass Fishing, MAME's own errors show: a gradient background half black,
water in pink and blue patches.

### What the chip does that a lean core could skip

| | NGBC | Ext. Hunting 2 | Clay Ch. | KOV7 | Max. Speed | Bass Fishing |
|---|---|---|---|---|---|---|
| Translucency sorted per triangle, not per pixel: pixels off by more than 16 | 0.08% | 0.35% | 0.00% | 0.04% | 0.00% | 1.1% (worst frame 5%) |
| Fog (share of triangles) | 0 | 5% | 0 | 37% | 22% | 78% |
| Modifier volumes (shadows) | none | 3% | none | none | 11% | none |
| Render to texture | none | none | none | none | 113 frames | none |
| Mipmapped triangles | 0 | 67% | 0 | 97% | 29% | 3% |

- **Per-pixel translucency sorting is not needed.** The chip sorts translucent polygons per pixel, which a tile
  renderer would do in several passes per tile. Sorting per triangle, as the 2D renderer already sorts its entries,
  changes almost nothing in five of the six. In Bass Fishing a few frames show it.
- **Fog is needed** for KOV7, Maximum Speed and Bass Fishing: a table lookup by depth and one more blend per pixel.
- **Modifier volumes and render to texture would be left out.** That costs Extreme Hunting 2's and Maximum Speed's
  shadows, and Maximum Speed's render-to-texture frames.

### Drawing time per 480i field

At a pixel a clock and 81 MHz, a field lasts 1,350,000 clocks. Two ways to walk a triangle:

| | NGBC | Ext. Hunting 2 | Clay Ch. | KOV7 | Max. Speed | Bass Fishing |
|---|---|---|---|---|---|---|
| Bounding box (as the 2D renderer) | 47% | 130% | 149% | 64% | 64% | 178% |
| Covered pixels only | 26% | 53% | 80% | 36% | 33% | 68% |
| Translucent layers per pixel, mean (deepest) | 1.2 (10) | 2.3 (8) | 5.1 (12) | 2.8 (11) | 0.7 (5) | 3.3 (11) |

Worst of six frames each. Both rows add about 30 clocks per tile entry, as the 2D renderer spends. The "covered" row
assumes a walker that steps from edge to edge on each line, which the 2D renderer does not have. Its bounding-box
walk would leave three of the six games too slow: triangles fill about half their box.

### Its arithmetic: how many bits

The study renderer can now compute depth and the perspective divide as hardware would (`r3d -fixed zbits,rbits`).
Depth (1 / w), u / w and v / w become planes in block floating point: per triangle, each takes the exponent of its
largest vertex value and keeps zbits + 8 bits below it, and is stepped from the bounding box's corner in exact
integer arithmetic. Depth is then tested and stored as a float with zbits mantissa bits; u and v are u / w and v / w
times a reciprocal of 1 / w with rbits bits. Against the floating-point pictures, all 36 frames
(`../work/r3d/fixed.sh`, `fixed.txt`):

| zbits, rbits | Pixels off by more than 16, worst game | Pixels that differ at all, worst game |
|---|---|---|
| 40, 40 (the floor: float against double) | 0.04% (NGBC) | 7.5% (Bass Fishing) |
| 24, 24 | 0.04% (NGBC) | 8.3% (Bass Fishing) |
| 24, 16 | 0.06% (NGBC) | 11.2% (Bass Fishing) |
| 20, 20 | 0.44% (Bass Fishing) | 10.6% (Bass Fishing) |
| 24, 12 | 0.59% (NGBC) | 35.5% (Bass Fishing) |
| 16, 16 | 2.5% (Bass Fishing) | 17.9% (Bass Fishing) |
| 24, 10 | 2.4% (KOV7) | 57.8% (Bass Fishing) |

- **Depth needs 24 mantissa bits.** At 20, Bass Fishing's near-coplanar layers start to fight. So the tile buffer
  keeps a 32-bit float depth per pixel, as the 2D renderer's already does, and the planes are 32-bit integers with a
  per-triangle exponent.
- **The reciprocal needs 16 bits.** At 12, texels shift in up to a third of the pixels (by more than 16 in up to
  0.6%, NGBC). Sixteen bits is a small table and
  one Newton–Raphson step (two 18 × 18 products), then two products for u and v: about five DSP blocks, as estimated.
- **Colours can stay affine.** Flycast interpolates Gouraud colours perspective-correct (`-pcol`); MAME and this
  renderer do not. The difference is at most a step or two: up to 44% of KOV7's pixels differ, but only 0.002% by
  more than 16 (`../work/r3d/pcol.sh`). Affine saves eight products a pixel.

**Mipmaps** (`r3d -mip pixel|tri`, `../work/r3d/mip.sh`): the level of detail from the perspective-correct
derivatives of u and v, with the D-adjust bias as Flycast gives it to the GPU, and the nearest level. Drawing only
the largest level, as MAME does, is off by more than 16 in 3.7% of KOV7's pixels against a level per pixel
(Extreme Hunting 2 0.28%, Maximum Speed 0.08%, the others none). **One level per triangle**, from its centroid, is
off in 0.43% of KOV7's pixels and in practically none elsewhere. So the list builder can pick the level once per
triangle (a reciprocal and a logarithm per triangle, not per pixel), and the walker draws from that level as from a
smaller texture.

**Fog** (`r3d -fog`), as Flycast draws it: the table's index is FOG_DENSITY times 1 / w, clamped to [1, 256); its
exponent (3 bits) and the first 4 bits of its mantissa pick one of 128 entries, the next 8 bits weigh the entry's
two bytes; mode 0 blends to FOG_COL_RAM by that value, mode 1 to FOG_COL_VERT by the offset colour's alpha, mode 3
replaces the base colour. The registers come from the frame dumps. KOV7's distant hills get their haze, and Bass
Fishing's attract scene turns from a blue sky into murky green water. Bass Fishing also fades to white through the
fog table (every entry 0xFF, fog colour white). Maximum Speed's six frames have fog off. In hardware: a 128 × 16-bit
table, a leading-zero count, an 8-bit interpolation and one more blend.

### What it would cost

Estimates, in ALMs, added to the 2D renderer (list builder 2,074 and tile core 3,152 as measured):

| Addition | ALMs | Note |
|---|---|---|
| Depth as an interpolated attribute, per-pixel test | 200 | the tile buffer already keeps a depth per pixel |
| Perspective: u / w, v / w, 1 / w, a reciprocal and two products per pixel | 600 | plus about 6 DSP blocks |
| Edge-to-edge walking | 500 | the walker's line start and end from the edge values |
| Fog: table, depth to index, blend | 300 | 128 × 16 bits: one M10K or MLABs |
| Mipmaps: level per triangle, byte offsets | 200 | |
| List builder: more planes per triangle, a depth to sort by | 500 | |
| **Renderer total** | **about 7,500** | the 2D renderer is 5,200 |

The rest of the core is the 2D core's, with one difference: these games use the FPU far more. FTRV, the 4×4 matrix
times vector instruction, runs up to 20,000 times a vblank in Bass Fishing and 17,000 in KOV7, against a few hundred
in the 2D games. The "slow shared FPU" of the 2D budget (3,000 ALMs) would need to be a pipelined one, perhaps 5,000–
6,000.

| | 2D core | lean 3D core |
|---|---|---|
| Renderer | 5,200 measured + 2,000 estimated around it | 7,500 + 2,000 |
| CPU, FPU, sound, glue, framework without scaler | 24,600 (estimates and measurements, `renderer2d.md`) | about 27,600 (a faster FPU) |
| **Total, CRT only** | **about 31,800 (76%)** | **about 37,100 (89%)** |
| with the HDMI scaler | about 33,500 (80%) | about 38,800 (93%) |

89% is at the edge of what fits and still closes timing; 93% probably is past it. So a lean 3D core looks possible
only as a CRT build, and only if the estimates for the CPU and sound hold. That is a reason to build the 2D core first:
its CPU and sound chip will turn these estimates into measurements.

## Order of work the study suggested

1. **The 2D core.** The renderer is built and checked; next come the SH-4 (from HS3: SH-4 instructions, FPU, store
   queues) and the AICA.
2. **The lean 3D core, as a second build.** Same CPU, sound and glue; the renderer grows by the additions above.
   Before any RTL, the study renderer can become its bit-exact model (fixed point, the 2D renderer's walker and
   texture unit), as `lbmodel.h` was for the list builder.
3. **Groups C and D:** not on this board.

## Files

- `tools/r3d/r3d.cpp`: the study renderer (`r3d <frame.bin> <out.ppm> [-sort pixel|tri] [-point] [-stats]
  [-fixed zbits,rbits] [-fog] [-pcol] [-mip pixel|tri]`).
- `../work/r3d/`: its pictures and statistics. MAME's pictures of the same frames are there too; `fog/` and `nofog/`,
  `pcol/`, `mip_pixel/`, `mip_tri/`; `fixed.txt` (the width sweep); `fogregs.py` prints a frame's fog registers and
  fog modes.
- `../work/awprof/shape-run/dump_run2.sh`: captures frames into another directory, and with `INTERP=1` uses the
  interpreter, which Animal Basket needs.

# The AICA for the 2D core

Written 2026-11-23. The AICA is the sound chip: an ARM7 that runs the game's sound driver, 64 voices (PCM and ADPCM
from sound RAM, envelopes, pitch and amplitude LFOs, a low-pass filter per voice), a 128-step effects DSP, timers and
the interrupt controller that drives the ARM's FIQ. What the games use of the voices and the DSP is in `workload.md`
("AICA sound"); what the SH-4 does with the chip, in `system.md`.

## The ARM: `rtl/aica_arm.sv`

The ten 2D games run one sound driver, a plain ARMv3 program (`system.md`, "The sound CPU"). So the ARM is an
ARMv3 core without Thumb, halfword transfers or long multiplies, an instruction at a time:

- **Registers** in one RAM of 32 words (r0–r14 of every mode, with the banked ones), read one a clock, so a mode
  switch changes only which words r8–r14 name; no copying. CPSR, five SPSRs, FIQ before any instruction while F is
  clear. One barrel shifter and one adder serve every instruction.
- **Clocks per instruction** with a memory that answers at once: data processing 5–7, branch 3, load and store 7–8,
  multiply 7, LDM/STM 7 + 3 a register; 5.4 on average in the driver. At 81 MHz that is 15 million instructions a
  second against the driver's million of work; ce slows the core to the ARM7's pace in the system.
- **Memory:** one bus of 24-bit byte addresses for fetches and data; reads return the aligned word, and the core
  picks the byte or rotates an unaligned word, as the ARM7 does.

**Checked** (`sim/aica/tb_arm.cpp`, `run_arm.sh`) against Flycast's ARM interpreter, instruction by instruction, on
traces of the games' real driver (`../work/awprof/tool`, `AWPROF_ARM_TRACE`). The bench starts the core from the trace's
first state (every register of every mode, CPSR, SPSRs, sound RAM), answers each load with the value the interpreter
read (the SH-4 changes sound RAM meanwhile, and the AICA's registers are not modelled yet), checks every store, and
compares all registers and CPSR before every instruction. It raises FIQ where the interpreter took one.

| Trace | Instructions | FIQs | Differ |
|---|---|---|---|
| Metal Slug 6, from the ARM's first instruction | 2,000,000 | 662 | 0 |
| Metal Slug 6, in play | 2,000,000 | 689 | 0 |
| Samurai Shodown VI, from the first instruction | 2,000,000 | 664 | 0 |
| KOF XI, in play | 2,000,000 | 693 | 0 |
| KOF NeoWave, in play | 2,000,000 | 689 | 0 |
| Guilty Gear Isuka, in play (the driver's variant) | 2,000,000 | 695 | 0 |
| Sushi Bar, in play (the variant) | 2,000,000 | 688 | 0 |

They cover every kind of instruction the driver uses: data processing (with and without flags, immediate and shifted
operands, shift by register), MUL and MLA, LDR/STR word and byte with every addressing form, LDM/STM, the FIQ
handler's return (LDM with ^ and r15), B and BL, and the start-up code's MRS and MSR.

**Size and clock**, alone in the device (`sim/aica/ooc/`): 1,265 ALMs, 1 kbit of block RAM, 2 DSP blocks; 83.7 MHz
at the slow corner, so it runs on the 2D core's 81 MHz clock. A first version with the registers in flip-flops and a
shifter per use was 4,328 ALMs and 60 MHz; the same traces checked the rewrite.

## What the driver does with the chip

The same traces show every access the ARM makes to the AICA's registers (`../work/awprof/aicaregs.py`, output in
`../work/awprof/aicaregs.txt`), about 19–25 per thousand instructions:

- **The FIQ is timer A, and only timer A.** Each FIQ reads L (the interrupt level), reloads TIMA, and clears the
  interrupt with SCIRE and M: about 16 times a vblank, a millisecond apart.
- **It watches its voices.** About 8 times per thousand instructions it selects a slot (MSLC at 0x280C) and reads
  that slot's envelope level, envelope state and loop flag (EG, SGC, LP at 0x2810), and often its play position (CA
  at 0x2814). So the voice engine must make those four values readable for any slot at any time, not only compute
  them inside its pipeline.
- **Voices are set at key-on:** each channel's 18 registers are written when a sound starts (a few to a few hundred
  times in 2 million instructions), and the key-on bit read back.
- **The DSP is loaded at start-up** (program, coefficients, addresses, output levels) in the games that use it.

## Timers and interrupts: `rtl/aica_intc.sv`

All of the chip's timer and interrupt logic, though the driver needs only timer A: three 8-bit timers stepping every
2^n samples; the ARM's enable, pending and clear registers with a 3-bit level per source; the FIQ latched with its
level (read at L) until the driver accepts it at M, raised again at once if a source is still pending; and the
SH-4's enable, pending and clear registers with its interrupt line. It judges the FIQ at the same events as Flycast
does (a sample, a DMA end, a write to the enable, pending or clear register), so that the level it latches is the
one Flycast latches.

**Checked** (`sim/aica/tb_intc.cpp`, `run_intc.sh`) against a direct port of Flycast's code (`aica.cpp`, the timer
class in `aica.h`, L and M in `arm_mem.cpp`) on random sequences of sample ticks, register writes, DMA ends and
accepts, comparing the FIQ, the SH-4's interrupt and a register read after every clock: 11 million clocks over four
seeds, 0 differ. Alone in the device (`sim/aica/ooc/`): 181 ALMs, 3.4 ns to spare at 81 MHz.

## The voices: first a model, `sim/aica/voice.h`

The 64 voices are the largest part left. As with the list builder (`sim/aw2d/lbmodel.h`), the RTL gets a bit-exact
C++ model first. It is written from a line-by-line reading of Flycast's voice code (`core/hw/aica/sgc_if.cpp`;
the notes are in `../work/aica/voice_spec.md`): per sample and voice, linear interpolation with a 10-bit fraction,
the low-pass filter with its error feedback, the attenuation table, pan and DSP sends, then the amplitude envelope
(the attack as a division per sample), the filter envelope, the address step with loops, PCM and ADPCM decoding
(every skipped nibble decoded), and the LFOs.

**Checked** (`sim/aica/vreplay.cpp`, `run_vreplay.sh`) against Flycast itself on AICA traces (`../work/awprof/tool`,
`AWPROF_AICA_TRACE`): the trace starts at the chip's reset, with every voice silent, and holds every register write
and every write into sound RAM (by the SH-4, the ARM and G2 DMA) at the sample it happened in, and the voices' output
for every sample: the direct mix left and right and the DSP's 16 inputs. The model replays the writes and must give
the same 18 numbers at every sample. Six games, the first 34 seconds from power-on each (`../work/aica/vtraces.sh`):

| Game | Samples with a voice playing | Formats and features exercised | Differ |
|---|---|---|---|
| Metal Slug 6 | 599,004 | 16-bit PCM, ADPCM, loops, DSP sends | 0 |
| KOF XI | 515,044 | 16-bit PCM, ADPCM, loops, DSP sends | 0 |
| Samurai Shodown VI | 367,509 | 8-bit PCM, long-stream ADPCM, loops | 0 |
| Sushi Bar | 1,165,813 | 16-bit PCM, ADPCM, long-stream ADPCM, the filter, DSP sends | 0 |
| Faster Than Speed (3D) | 343,339 | ADPCM, the filter, attacks, loops, DSP sends | 0 |
| Maximum Speed (3D) | 335,033 | ADPCM, the filter, DSP sends | 0 |
| Maximum Speed (3D), 90 seconds | 2,756,289 | ADPCM, the filter (5.3 million voice-samples), the pitch LFO (514,000) | 0 |
| The Rumble Fish (3D), 90 seconds | 3,502,101 | 16-bit PCM, ADPCM, the pitch LFO (532,000), attacks (400,000) | 0 |

1.5 million samples each for the first six (`../work/aica/vtraces.sh`), 4 million for the last two
(`../work/aica/vlong.sh`): 17 million samples in all. Not exercised: the amplitude LFO and the noise generator, which
no game uses.

### The first RTL block: a voice's arithmetic, `rtl/aica_vdp.sv`

Everything a voice computes in a sample except its address step, its sample fetch and its LFO: the interpolation,
the filter, the three outputs through the attenuation table, the amplitude envelope's step (the attack's division
by a radix-4 divider running beside the rest, 13 clocks) and the filter envelope's step. One shared multiplier
(34 × 21 bits) serves the interpolation, the filter and the outputs in turn; each product is registered before it is
added. A voice takes 18 clocks with the filter, fewer without: inside the 28 a voice has.

Its tables (attenuation, envelope rates, pitch LFO steps) are generated from the model's own (Flycast's generation
code, `sim/aica/gentables.cpp` → `rtl/aica_tables.svh`), so the two cannot disagree.

- **Checked** (`sim/aica/tb_vdp.cpp`, `run_vdp.sh`) against `voice.h` on random voices: samples and fraction,
  filter on or off with random history, every envelope state with rates drawn from the real tables, random levels
  and attenuations. Every output and every piece of new state must agree: 5 million voices over five seeds on the
  final version (half through the filter, a quarter in attack), 0 differ.
- **Size and clock**, alone in the device (`sim/aica/ooc/`): 1,180 ALMs, 5 DSP blocks, 86.1 MHz at the slow
  corner. A first version was 53.5 MHz: the filter's division by 4096 and its products went into adders in the same
  clock; two more clocks fixed it.

### The second block: the address step and the decoder, `rtl/aica_vstep.sv`

The step from the pitch (and the pitch LFO), each whole sample stepped over with the loop and end rules (LPCTL,
LPSLNK, a loop start beyond the loop end, mode 3's aligned end), and the two samples the next output interpolates
between, from wave memory through a request/acknowledge port: 16-bit or 8-bit PCM at the last position only, ADPCM
decoded at every position in both modes (the predictor saved at the loop start, and restored there in mode 2, also
for the look-ahead sample), or the noise generator. A step without a fetch takes a clock or two; a fetch waits for
the memory.

- **Checked** (`sim/aica/tb_vstep.cpp`, `run_vstep.sh`) against `voice.h`'s `streamStep` on random voices of all
  five formats, with positions near the loop end, loop starts past the end, LPSLNK, the pitch LFO and octaves
  from −8 to +7, and a memory that answers after a random delay with junk in the unused byte: 2 million voices
  over four seeds on the final version, 14.6 million samples stepped, 0 differ.
- **Size and clock**, alone in the device: 539 ALMs, 5 DSP blocks, 88.8 MHz. Three fixes on the way from 55 MHz: the
  noise generator's two steps (no game uses it) in two clocks, the look-ahead predictor chosen a clock before its
  decode, and the aligned loop end and the look-ahead address registered.
  In the whole core a fourth (2026-12-04: one placement of `20261204c` missed the system clock by 0.28 ns there): an
  ADPCM decode's new step size (the nibble's scale select, the multiply, the clamp) is taken the clock after the read
  that brought the nibble, from the nibble registered, not from the wave memory's data; nothing reads it in between.
  `tb_vstep` (2 million voices) and `tb_voices -hw` (five games' traces, a million samples each): 0 differ.
  A fifth (2026-12-05: one placement of `20261205q` missed the system clock by 0.40 ns from the wave memory's data
  through the sample's decode, 295 of its 300 worst system paths): the sample is decoded in that clock too, from the
  whole nibble registered, and two sums of the step's terms are made ahead from the step (a clock after it is set), so
  the nibble chooses among sums and one add is left before the predictor's. No clock is added. `tb_vstep` (2 million
  voices) and `tb_voices -hw` (the five traces, a million samples each): 0 differ, the same clocks a sample.

### The third block: what the registers mean, and the LFO, `rtl/aica_vregs.sv`

Flycast recomputes a voice's start address, loop, pitch step, envelope rates (with key rate scaling, from the
tables), filter switch and coefficient, attenuations and DSP send whenever a register is written. All of it is a
function of the registers alone, so this block computes it from a voice's 18 registers whenever the voice comes up,
and nothing of it needs storing. The one piece with state is the LFO: reloaded when its register is written (and
reset with LFORE), stepped once a sample while the voice plays, giving the amplitude offset and the pitch step
(saw, square, triangle, noise).

- **Checked** (`sim/aica/tb_vregs.cpp`, `run_vregs.sh`) against `voice.h`'s update functions and LFO on random
  registers (the filter on in half, key scaling on and off) and random LFO states with a reload, a step or neither:
  4 million voices over four seeds, 0 differ.
- **Size and clock**, alone in the device: 567 ALMs, 2 DSP blocks and 22.5 kbit of block RAM (Quartus put the
  pitch LFO's table there, the outputs being registered), 88.1 MHz.

### The engine: `rtl/aica_voices.sv`

The voice registers with their side effects, each voice's state, and a sequencer that takes the 64 voices through
the three blocks once a sample, summing the direct mix and the DSP's 16 inputs. Register writes come between
samples; their side effects wait in flags until the voice next comes up, applied in the order they happened:
KYONEX keys every voice on or off by its KYONB (any run of on and off events folds into one of five sequences,
which is all that can be told apart), and a write to the LFO register reloads it. A key-on resets the voice and
decodes its first sample through the decoder's key-on path. KYONB is cleared when a voice's envelope reaches
release by itself. The monitor registers the driver polls read the voice MSLC selects: its envelope level (EG,
saturating above 0x3BF as Flycast has it), state (SGC), loop flag (LP, cleared when read) and play position (CA,
held below LEA − 3). One difference in timing remains: a key-on takes effect when its voice next comes up, at most a
sample (23 µs) after the write, where Flycast resets the voice at once; a monitor read in between sees the voice as
it was.

**Two rules as the chip has them** (2026-12-04, from caique-rtl's hardware measurements, github.com/skmp/caique-rtl
`model/NOTES.md`; Flycast differs, and the voice engine was Flycast's until then):
- ADPCM's step: each term shifted on its own, `step>>3 + (b0 ? step>>2) + (b1 ? step>>1) + (b2 ? step)`, where
  Flycast floors `(2n+1) * step >> 3`, up to 3 more a nibble (measured: nibble 6 at step 127 gives 205, not 206); the
  predictor adds the differences up, so a long ADPCM sample or stream wandered.
- Key rate scaling (all 320 combinations measured): a rate of 0 holds; k = KRS + OCT adds 2 * min(k, 15) + FNS[9] when
  k is 0 or more and nothing below; Flycast added FNS[9] for any k, never capped k, and scaled a rate of 0 too, so a
  held envelope decayed (to its end in about 15 s at k = 7).
The model has both behind `Chip::hwRules` (off: exactly Flycast's, which the earlier checks hold). `tb_voices -hw`
compares the engine with the model under the chip's rules: 1 million samples of each of five games' traces, 0 differ
(against Flycast The Rumble Fish's first 400,000 samples now differ in 75,520, its ADPCM voices); `tb_vstep`,
`tb_vregs`, `tb_vdp` and `tb_aicawave` take the model the same way.

**LP read and cleared as one** (2026-12-04). The register read takes LP in one clock and clears it the next, and a
voice's flag is loaded when its pass starts and written back at its end (about 30 of a sample's 1,836 clocks). Before,
a read landing inside that pass had its clear undone by the write-back, so the driver saw the same loop end again at
its next poll; and a loop end the voice stored in the read's own clock was wiped by the clear, unseen. Fist of the
North Star plays every song as a long-stream ADPCM voice looping an 8 KB ring that the SH-4 refills by halves (G2 DMA
every 0.37 s), and its sound driver reads all 64 voices' monitors about 375 times a second: on the owner's Aero City
MiSTercade the rankings song stuck 3 times in 4 (the audio build: the same 0.74 s 30 times over; the rings' refills,
`../work/board6/fsrun2.py`, stopped 3 s into the song), on the MMS2 never; memory timing differs between the boards,
and with it where in a pass the reads land. Now a voice in flight when the clear comes writes back only a loop end of
its own step in this sample, and the clear leaves a loop end stored in the read's clock. Found comparing with
caique-rtl's hardware notes (github.com/skmp/caique-rtl, its `model/NOTES.md`: a read clears LP). `tb_voices -lpread`
reads LP at random clocks of the pass, aimed at playing voices, and counts the reads that see 1 against the model's
loop ends (never more, and none lost where loop ends are 32 samples or more apart; a key-on clears an unread one in
both): The Rumble Fish's first 27 s, 7.1 million reads, before the fix 9 loop ends of 360 read twice, now each of 362
read once; Fist of the North Star's first 38 s, 4.6 million reads, its 17 loop ends each read once.

**G2 DMA done no sooner than the G2 bus allows** (2026-12-04, `holly_g2dma.sv`). Fist of the North Star's songs still
stopped for good on the Aero City, about half the runs, each at a fixed spot (the title song 129.5 s after the load,
the rankings song 3 s in). The SH-4's register log on the Aero City (a debug build) and the game's code read from
its main RAM showed why: the stop came after a refill whose start the vertical-blank interrupt followed at once. Its
handler, with interrupts masked, goes through the G2 DMA library's polling path, which finds the 4 KB transfer over
(it took a few microseconds at DDR3 speed) and runs the completion callback on the spot, before the sound driver has
done its own bookkeeping for that start (two sound RAM accesses that normally come first). After that the driver
never started another refill. On the real machine the transfer takes some 80 us, still running when that handler
looks. Now the transfer still goes at DDR3 speed, but its done (SB_ADST 0, ISTNRM bit 15) waits for Flycast's 4 SH-4
clocks a byte as well (52 system clocks a 32 bytes). `sim/holly/tb_dma.cpp` checks every copy's done comes after
that time and not long after it.

**Checked** (`sim/aica/tb_voices.cpp`, `run_voices.sh`) the way the model was: the AICA traces replayed into it,
register writes through its port and sound RAM writes into the bench's memory, and at every sample its 18 numbers
against Flycast's (`../work/aica/voices_all.sh`, results in `voices_all.txt`):

| Trace | Samples | Voice register writes | Differ | Most clocks in a sample |
|---|---|---|---|---|
| Metal Slug 6, from power-on | 1,500,000 | 2,789 | 0 | 570 |
| KOF XI | 1,500,000 | 1,142 | 0 | 575 |
| Samurai Shodown VI | 1,500,000 | 419 | 0 | 443 |
| Sushi Bar | 1,500,000 | 18,553 | 0 | 1,004 |
| Faster Than Speed (3D) | 1,500,000 | 2,066 | 0 | 688 |
| Maximum Speed (3D), 90 s | 4,000,000 | 21,827 | 0 | 779 |
| The Rumble Fish (3D), 90 s | 4,000,000 | 42,589 | 0 | 1,464 |

15.5 million samples, every one of them equal to Flycast's in all 18 numbers. The clocks count a memory that
answers at once. The monitor registers are checked in the same runs against the C++ model running beside the
engine: after every sample, the monitor of a voice (a playing one, three times in four) must read as the model's
state says: 15.5 million checks, 7.3 million of them of a playing voice, 0 differ.

Voices go one after another. A silent voice with nothing pending is passed over in a clock; a playing one takes
about 30 (its registers in one clock from one wide word, its arithmetic, its fetch). The first version read the
registers one a clock and visited every voice: a busy sample of Faster Than Speed took 1,733 clocks; this one, 688,
against the 1,836 of a sample at 81 MHz. Fifty-four voices at once (The Rumble Fish's most) would still take about
1,650 plus the wave memory's delays, so one voice's fetch will run beside the next one's arithmetic. The registers
and the voices' state are still flip-flops here (cleared in a loop at reset); they become block RAM next, and only
then is a size worth measuring.

### The voice engine in hardware: the plan

- **Time:** at 81 MHz a sample lasts 1,836 clocks, 28 a voice. One voice at a time through one datapath, the
  registers and the voice's state read at the start and written back at the end.
- **What is recomputed:** everything Flycast derives on a register write (the start address, the pitch step, the
  envelope rates from the tables, the attenuations, the filter's coefficient and on/off) is a function of the
  registers, so the hardware works it out from the registers for each voice every sample. Only three register
  writes have effects of their own: key-on (KYONEX, for all 64 voices at once), the LFO's counter reload (any
  write to its register), and the envelope clearing KYONB at release.
- **State per voice:** about 300 bits (address and fraction, two samples, ADPCM predictor and loop copies, both
  envelopes, the filter's two taps and its error term, the LFO, flags): 64 such words, eight M10K blocks side by
  side, or fewer read over two clocks.
- **Arithmetic:** the attack's division (a 42-bit dividend by a table rate, once a sample for each attacking
  voice: a bit-serial divider takes 26 of the 28 clocks, or a reciprocal table and a correction step), the filter's
  three products (up to 32 × 20 bits), the three output products, the interpolation. Two or three DSP blocks used
  in turn.
- **Wave memory:** each voice needs its current and next sample each output sample, and ADPCM decodes every
  nibble it steps over (34 at most in a sample over all voices, in the busiest of the 28 games, `workload.md`).
  Sound RAM sits in
  SDRAM or DDR3, so the fetches for voice k+1 go out while voice k is computed, and a small per-voice buffer holds
  the words around the play position.
- **Size:** the budget's 5,200 ALMs for voices, DSP and timers stands until the RTL measures it; so far the timers
  and interrupts took 181, a voice's arithmetic 1,180, its address step and decoder 539, the register decoding and
  LFO 567: 2,467 so far, with the state memories, the sequencer and the DSP to come.
- **Done:** the engine (`aica_voices.sv`) with its register side effects and sequencer, exact on 15.5 million
  samples, and the monitor registers the driver polls. **Next:** one voice's fetch beside the next one's
  arithmetic; the registers and state in block RAM; the wave memory on SDRAM or DDR3 with its delays; then the DSP,
  and the chip around it all with the ARM and the timers.

## What is left of the AICA

- **The voices:** 64 slots a sample, each reading 16- or 8-bit PCM or 4-bit ADPCM (the Yamaha one, both modes) from
  sound RAM at its pitch, with the envelope generator, the two LFOs and the filter. One voice slot at a time through
  one datapath: 64 slots × 44.1 kHz is 2.8 million slots a second, 29 clocks a slot at 81 MHz.
- **The DSP:** 128 steps a sample, its coefficient and address memories, the delay line in sound RAM. Built as an
  option, `AW_DSP` (`rtl/aica_dsp.sv`, after skmp's caique; its model `sim/aica/dsp_model.h`, bench `run_dsp.sh`), on
  in the releases since 20261224 (the owner listened: "Sounds OK", 2026-12-23). The voices' 16 sends go through a small memory read after the voices'
  pass, the DSP runs its steps with the delay line in sound RAM (it goes ahead of the ARM in the memory engine), and its
  16 outputs are mixed with EFSDL and EFPAN into the next sample. `run_aicawave.sh` with `DSP=1` and `-dsp n` checks the
  mixer against Flycast's: with the sound RAM in SDRAM (`SD=1`) 0 wrong and no run late in 20,000 samples
  (2026-12-20); in DDR3 its reads fall behind (most runs late, a sample in six behind), so it needs `AW_SND_SDRAM`.
- **The chip's register file around them:** the ARM's and the SH-4's (through G2) access to the voice, common and
  DSP registers, the slot monitor, and the AICA's own DMA.
- **Sound RAM:** 2 MB on the Atomiswave (the ARM traces' snapshot is 2,097,152 bytes, as MAME's driver says), in
  SDRAM or DDR3, shared by the ARM, the voices, the DSP and G2 DMA.

Each piece can be checked the way the ARM was: the profiler can record what Flycast's model of it does (the register
writes going in, the samples coming out) for a bench to replay.

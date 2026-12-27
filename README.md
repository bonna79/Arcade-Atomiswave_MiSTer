# Sammy Atomiswave for MiSTer

> **Work in progress.** This is an early release of a core that is still being developed: 28 games play, nine of them
> with known faults (below). Four unreleased prototypes play too, built by a converter
> from their Dreamcast ports and your own sets (below). **Only direct video (DV1) and the analogue output
> to a 15 kHz CRT are supported at this point**: the core puts out 480i or 240p at 15 kHz and has no HDMI scaler. An
> HDMI build is planned for later. **An SDRAM module is needed** since release 20261213 (any size).

**Requires an SDRAM module** (any of MiSTer's sizes), since release 20261213: the sound chip's memory is in it. The
earlier releases needed none.

**This is an FPGA-only core.** The whole Atomiswave board (CPU, graphics, sound) runs in the DE10-Nano's FPGA logic.
Nothing is emulated in software: the DE10-Nano's ARM processor does only what it does for every MiSTer core (the menu,
loading the ROMs, the controllers), and no external GPU or add-on processor board is used (no Pinedra GPU).

Sammy's Atomiswave (2003-2009), the arcade board derived from Sega's Dreamcast (a Hitachi SH-4 CPU at 200 MHz, NEC /
VideoLogic PowerVR2 graphics, Yamaha's AICA sound chip with its ARM7 and 64 voices, the games on ROM cartridges), for the
MiSTer FPGA platform. The core runs the SH-4 at 73.6 MHz, or overclocked up to 115.7 MHz per game (the CPU clock page), and
draws the PowerVR2's pictures with a lean renderer of its own; the AICA's ARM7, its voices and its effect DSP are
in. The board's memories are in the DE10-Nano's DDR3, but for the sound chip's 2 MB: that is in the SDRAM module
since release 20261213, to make room on the FPGA, so **an SDRAM module is needed** (any of MiSTer's sizes; the core is not
expected to work without one).

The SH-4 is built on [HS3](https://github.com/ika-musume/HS3) (ika-musume's SH-3 core for this FPGA), the renderer, the AICA
and the rest of the machine are this core's own, checked against MAME 0.289 and Flycast. No ROMs are in this repository (the
pictures below are the core's own frame buffer on a MiSTer); you supply your own MAME romset.

| Game | Sets | State |
|---|---|---|
| Animal Basket | `anmlbskt`, `anmlbskta` (19 Jan 2005) | Works |
| Block Pong-Pong | `blokpong` | Works |
| Demolish Fist | `demofist` | Works, slow gameplay |
| Dirty Pigskin Football | `dirtypig` | Works, slow gameplay |
| Dolphin Blue | `dolphin` | Works, slowdowns in heavy 3D scenes |
| Extreme Hunting | `xtrmhunt` | Works |
| Extreme Hunting 2 | `xtrmhnt2` | Works, slowdowns in heavy 3D scenes |
| Faster Than Speed | `ftspeed` | Works, slow gameplay |
| Fist Of The North Star | `fotns` | Works |
| Guilty Gear Isuka | `ggisuka` | Works |
| Guilty Gear X ver. 1.5 | `ggx15` | Works, small slowdowns in matches |
| Knights of Valour - The Seven Spirits | `kov7sprt` | Works |
| Maximum Speed | `maxspeed` | Works |
| Metal Slug 6 | `mslug6` | Works |
| NeoGeo Battle Coliseum | `ngbc`, `ngbcj` (Japan) | Works |
| Ranger Mission | `rangrmsn` | Works, slow gameplay |
| Salaryman Kintaro | `salmankt` | Works |
| Samurai Shodown VI | `samsptk` | Works |
| Sega Bass Fishing Challenge | `basschal` (Version A), `basschalo` (the first version) | Works, slow gameplay |
| Sega Clay Challenge | `claychal` | Works |
| Sports Shooting USA | `sprtshot` | Works |
| Sushi Bar | `sushibar` | Works |
| The King of Fighters NeoWave | `kofnw`, `kofnwj` (Japan) | Works |
| The King of Fighters XI | `kofxi` | Works |
| The Rumble Fish | `rumblef`, `rumblefp` (prototype) | Works |
| The Rumble Fish 2 | `rumblef2`, `rumblf2p` (prototype) | Works |
| Victory Furlong | `vfurlong` | Works, slow gameplay |
| WaiWai Drive | `waidrive` | Works |

Release 20261213 brought the controllers of the gun, paddle and driving games, for a normal pad, a mouse or a light gun
that acts as a stick: two guns for the five gun games, a wheel and pedals for the two driving games, paddles for Block
Pong-Pong (Controls, below). They were first tried on a MiSTer in that release, and most had faults; all eight are in
the main folder now, and Victory Furlong too. Six since the owner's tests on 2026-12-16: Block Pong-Pong
(it played with its paddles but for marks on its logo in 240p, now fixed), Maximum Speed (its buttons and its 240p
intro fixed; set the wheel up once, Controls below), Extreme Hunting (its aim fixed; it needs its new MRA, which
tells the core which gun table the game uses), Ranger Mission (its aim fixed), Victory Furlong (it runs; it is
played on a touch screen, which the core does not have) and Sports Shooting USA (both players' shots land where they
aim with no calibration; it needs its new MRA, which fills in the game's empty calibration). Three more since the owner's
tests on 2026-12-18: Extreme Hunting 2 (past its network-board check by patches in its MRA; slowdowns in heavy 3D
scenes) Sega Clay Challenge (its shots land where it aims, with its own default calibration, which its new MRA tells
the core) and Faster Than Speed (its race seen right and its wheel working; it runs at about two-thirds of its speed
in a race, 20 pictures a second where the arcade board makes 30). Sega Bass Fishing Challenge (both versions) since the
owner's test on 2026-12-24 (build 20261223a): its two trackballs (the cabinet's "reel", new in release 20261224) and
its buttons work (Controls, below); its gameplay is below full speed.

The pictures are the core's own frame buffer on a MiSTer (480i): each game's title and a moment of its attract demo.

| Game | Title | Gameplay |
|---|---|---|
| Animal Basket | ![Animal Basket title screen](docs/title_anmlbskt.png) | ![Animal Basket gameplay](docs/play_anmlbskt.png) |
| Block Pong-Pong | ![Block Pong-Pong title screen](docs/title_blokpong.png) | ![Block Pong-Pong gameplay](docs/play_blokpong.png) |
| Demolish Fist | ![Demolish Fist title screen](docs/title_demofist.png) | ![Demolish Fist gameplay](docs/play_demofist.png) |
| Dirty Pigskin Football | ![Dirty Pigskin Football title screen](docs/title_dirtypig.png) | ![Dirty Pigskin Football gameplay](docs/play_dirtypig.png) |
| Dolphin Blue | ![Dolphin Blue title screen](docs/title_dolphin.png) | ![Dolphin Blue gameplay](docs/play_dolphin.png) |
| Extreme Hunting | ![Extreme Hunting title screen](docs/title_xtrmhunt.png) | ![Extreme Hunting gameplay](docs/play_xtrmhunt.png) |
| Extreme Hunting 2 | ![Extreme Hunting 2 title screen](docs/title_xtrmhnt2.png) | ![Extreme Hunting 2 gameplay](docs/play_xtrmhnt2.png) |
| Faster Than Speed | ![Faster Than Speed title screen](docs/title_ftspeed.png) | ![Faster Than Speed gameplay](docs/play_ftspeed.png) |
| Fist Of The North Star | ![Fist Of The North Star title screen](docs/title_fotns.png) | ![Fist Of The North Star gameplay](docs/play_fotns.png) |
| Guilty Gear Isuka | ![Guilty Gear Isuka title screen](docs/title_ggisuka.png) | ![Guilty Gear Isuka gameplay](docs/play_ggisuka.png) |
| Guilty Gear X ver. 1.5 | ![Guilty Gear X ver. 1.5 title screen](docs/title_ggx15.png) | ![Guilty Gear X ver. 1.5 gameplay](docs/play_ggx15.png) |
| Knights of Valour - The Seven Spirits | ![Knights of Valour - The Seven Spirits title screen](docs/title_kov7sprt.png) | ![Knights of Valour - The Seven Spirits gameplay](docs/play_kov7sprt.png) |
| Maximum Speed | ![Maximum Speed title screen](docs/title_maxspeed.png) | ![Maximum Speed gameplay](docs/play_maxspeed.png) |
| Metal Slug 6 | ![Metal Slug 6 title screen](docs/title_mslug6.png) | ![Metal Slug 6 gameplay](docs/play_mslug6.png) |
| NeoGeo Battle Coliseum | ![NeoGeo Battle Coliseum title screen](docs/title_ngbc.png) | ![NeoGeo Battle Coliseum gameplay](docs/play_ngbc.png) |
| Ranger Mission | ![Ranger Mission title screen](docs/title_rangrmsn.png) | ![Ranger Mission gameplay](docs/play_rangrmsn.png) |
| Salaryman Kintaro | ![Salaryman Kintaro title screen](docs/title_salmankt.png) | ![Salaryman Kintaro gameplay](docs/play_salmankt.png) |
| Samurai Shodown VI | ![Samurai Shodown VI title screen](docs/title_samsptk.png) | ![Samurai Shodown VI gameplay](docs/play_samsptk.png) |
| Sega Bass Fishing Challenge | ![Sega Bass Fishing Challenge title screen](docs/title_basschal.png) | ![Sega Bass Fishing Challenge gameplay](docs/play_basschal.png) |
| Sega Clay Challenge | ![Sega Clay Challenge title screen](docs/title_claychal.png) | ![Sega Clay Challenge gameplay](docs/play_claychal.png) |
| Sports Shooting USA | ![Sports Shooting USA title screen](docs/title_sprtshot.png) | ![Sports Shooting USA gameplay](docs/play_sprtshot.png) |
| Sushi Bar | ![Sushi Bar title screen](docs/title_sushibar.png) | ![Sushi Bar gameplay](docs/play_sushibar.png) |
| The King of Fighters NeoWave | ![The King of Fighters NeoWave title screen](docs/title_kofnw.png) | ![The King of Fighters NeoWave gameplay](docs/play_kofnw.png) |
| The King of Fighters XI | ![The King of Fighters XI title screen](docs/title_kofxi.png) | ![The King of Fighters XI gameplay](docs/play_kofxi.png) |
| The Rumble Fish | ![The Rumble Fish title screen](docs/title_rumblef.png) | ![The Rumble Fish gameplay](docs/play_rumblef.png) |
| The Rumble Fish 2 | ![The Rumble Fish 2 title screen](docs/title_rumblef2.png) | ![The Rumble Fish 2 gameplay](docs/play_rumblef2.png) |
| Victory Furlong | ![Victory Furlong title screen](docs/title_vfurlong.png) | ![Victory Furlong gameplay](docs/play_vfurlong.png) |
| WaiWai Drive | ![WaiWai Drive title screen](docs/title_waidrive.png) | ![WaiWai Drive gameplay](docs/play_waidrive.png) |

## Unreleased prototypes not in MAME (you build them)

Four Atomiswave games were never released. They survive as Dreamcast ports, and MAME has no sets for them. The
converter `awproto.py` rebuilds each game's Atomiswave cartridge from its Dreamcast port's disc image and your own MAME
sets, and writes the MRA for it. Nothing of these games is in this repository or in the release: you provide the disc
images and the sets.

| Game | Maker | Set the converter makes | State |
|---|---|---|---|
| Force Five | Anchor | `ffivep` | Works, slow gameplay |
| Kenju | Sammy | `kenjup` | Works, slow gameplay |
| Miracle Stadium | Sammy | `mirstadp` | Works |
| Premier Eleven | Dimps | `premierp` | Works |

Each port's program is the cartridge's program with the porter's changes for the Dreamcast. The cartridge's data ROM is
on the disc unchanged. The converter puts every changed place back as it was on the cartridge:

* the original code, from the same library code in your released games: `salmankt.zip` and `demofist.zip`, and
  for Force Five also one of `fotns.zip`, `ggisuka.zip` or `ggx15.zip` (if one is missing, the converter names the
  other released games that can stand in);
* the rest: a few addresses and bit masks, written in the converter as numbers.

The disc's program, every piece it copies and the rebuilt program are checked by CRC. A different disc or set is refused
rather than made into a broken game.

To build them, on a PC with Python 3.5 or later (under a minute a game):

```text
python awproto.py <your MAME 0.289 ROM folder> <disc> [<disc> ...] -o Atomiswave_prototypes.zip
```

* `awproto.py` comes with the release, beside the core's zip, and is in this repository as `tools/aw_rom/awproto.py`.
* A disc is a GD-ROM image: its `.gdi` file with the track files beside it, or a folder that holds one. A disc in a CHD
  can be turned into a `.gdi` with MAME's `chdman extractcd`.
* Unzip `Atomiswave_prototypes.zip` over the root of the SD card. It holds:
  * `games/mame/<set>.zip`, the cartridge (128 MB, encrypted like a real one);
  * `_Arcade/_Atomiswave/_DV1/<game> (prototype).mra`, in the main folder with the other games.
* Each game also needs `awbios.zip` in `games/mame/`, as every Atomiswave game does.
* Premier Eleven's first start sets up its tournament data (about 100 seconds), then says that no modem was found and
  plays.
* Miracle Stadium is made for an upright monitor, for two players face to face: turn the display, and use Flip screen
  for the direction.

| Game | Title | Gameplay |
|---|---|---|
| Force Five | ![Force Five title screen](docs/title_ffivep.png) | ![Force Five gameplay](docs/play_ffivep.png) |
| Kenju | ![Kenju title screen](docs/title_kenjup.png) | ![Kenju gameplay](docs/play_kenjup.png) |
| Miracle Stadium | ![Miracle Stadium title screen](docs/title_mirstadp.png) | ![Miracle Stadium gameplay](docs/play_mirstadp.png) |
| Premier Eleven | ![Premier Eleven title screen](docs/title_premierp.png) | ![Premier Eleven gameplay](docs/play_premierp.png) |

## Status

**Tested on a real MiSTer** by the repository owner (a MiSTer Multisystem 2, a 15 kHz CRT): the games' states above are
from those tests, in 480i and (on a MiSTercade) 240p, at the 115.7 MHz CPU clock. **Works** means works perfectly as far as tested; otherwise
the state names what is wrong:

| Game | What is wrong |
|---|---|
| Demolish Fist | Gameplay below full speed in its heavy scenes |
| Dirty Pigskin Football | Gameplay below full speed |
| Dolphin Blue | Slowdowns in heavy 3D scenes |
| Extreme Hunting 2 | Slowdowns in heavy 3D scenes |
| Faster Than Speed | Gameplay below full speed (its race about 20 pictures a second where the arcade board makes 30; the race's clock runs at about two-thirds of real time) |
| Guilty Gear X ver. 1.5 | Small slowdowns in matches (its demo fight about 55 pictures a second at the 115.7 MHz CPU clock, 27 at its slowest; slower at the default 73.6 MHz) |
| Ranger Mission | Gameplay below full speed (its 3D attract about 49 pictures a second, 30 at its slowest) |
| Sega Bass Fishing Challenge | Gameplay below full speed |
| Victory Furlong | Gameplay below full speed (its race about 15 pictures a second where the arcade board makes 60, measured on the board on 2026-12-19); it is played on a touch screen (its title asks you to touch it): the touch panel is in the core since release 20261224 (a pointer moved by the mouse, the stick or the d-pad; button 1 or the mouse's left button touches). Its .mra (since release 20261224) turns its network play off: it asked for an AW card before a game and its test menu hung without the network cartridge |

Known in every game for now:

* The renderer does not draw the PowerVR2's shadows (modifier volumes) yet. Faster Than Speed shows it most: its cars
  have no shadows. Shadows are also used by Dolphin Blue, Extreme Hunting 1 and 2, Maximum Speed, Sega Bass Fishing
  Challenge and Sports Shooting USA. Its fog is drawn since release 20261224 (fog by the table, the kind the games use: Faster Than Speed's haze, Sega
  Bass Fishing Challenge's lake, Knights of Valour's distant hills, Dolphin Blue and others).
* MiSTer's audio filter setting does nothing in this core: the filter is left out to make room on the FPGA. The core's
  sound is 18 dB below Flycast's level, so the games' loudest scenes (the fighting games' hits) do not clip.
* Animal Basket, Block Pong-Pong and WaiWai Drive are made for an upright monitor, as on the original hardware: turn the
  display, and use Flip screen for the direction.
* Starting a game takes a while: Main_MiSTer unpacks up to 320 MB of ROM, then the BIOS shows its own screens.

Every release is first run at 115.7 MHz on the owner's MiSTer in all 28 games (each watched for two and a half minutes or
more), and all 28 games' MRAs load byte for byte what MAME's driver loads (`tools/aw_rom/mkmra.py --check`), but for
the BIOS's one patched branch that keeps the settings and high scores (the BIOS otherwise wipes its backup memory at every
start) and the cartridge patches in six games' MRAs: Extreme Hunting 2 (its network-board check), Sports Shooting USA (its
calibration), Victory Furlong (network play off), and Dolphin Blue, Fist of the North Star and Knights of Valour (some of
their routines rewritten to run faster on the core's CPU).

## Install

0. An **SDRAM module** on the MiSTer (any size): required since release 20261213.
1. Unzip `Atomiswave_MiSTer_<date>.zip` (from the GitHub release) over the root of the SD card: it puts the core in
   `_Arcade/cores/AtomiswaveDV1_<date>.rbf` and the MRAs in `_Arcade/_Atomiswave/_DV1/` (with `_alternatives/`).
   From the repository instead: `releases/AtomiswaveDV1_<date>.rbf` to `/media/fat/_Arcade/cores/`, the
   folder `mra/_DV1/` to a folder of `/media/fat/_Arcade/` whose name starts with `_`. Keep the RBF's `AtomiswaveDV1_` name
   and date: MiSTer finds the core by the MRA's `<rbf>` name plus the date. Use the MRAs of the same release as the RBF, and
   delete older `AtomiswaveDV1_*.rbf` files.
2. Your MAME 0.289 romsets in `/media/fat/games/mame/`: `awbios.zip` and the games' zips (merged or split sets).
3. Connect the MiSTer by direct video (`direct_video=1` in `MiSTer.ini`, to a 15 kHz-capable display or a scaler such as a
   RetroTINK) or by the analogue output of an I/O board to a 15 kHz CRT.
4. Start a game from the Arcade menu.

## Controls

An 8-way joystick per player (players 1 and 2), up to five buttons, Start, Coin, and the board's Test and Service buttons.
Each MRA names the buttons its game uses and maps only those, with a default place on a pad (fighting games: punches on Y
and X, kicks on B and A, the fifth button on R). Test and Service have no default place: map them in the OSD's input
mapping if you want the games' test menus (or use the OSD's **Service menu** line). Animal Basket, Sushi Bar and WaiWai
Drive keep the core's own A to E (no reliable description of their controls was found). Guilty Gear Isuka's players 3 and
4 and WaiWai Drive's trackballs are not connected yet.

The gun, paddle and driving games' controllers (new in 20261213):

* **Light guns** (Extreme Hunting 1 and 2, Ranger Mission, Sega Clay Challenge, Sports Shooting USA), two players: the
  d-pad moves the aim, the left stick moves it or sets it (a Sinden or GUN4IR gun that acts as a stick), and so can the
  mouse. Button 1 is the trigger, button 2 the pump or reload (the mouse's left and right buttons). The OSD shows a
  crosshair if asked. Sports Shooting USA needs no calibration: both players aim right with its MRA (in its test menu the
  calibration works for player 1, but player 2's cursor runs off the bottom of the screen).
* **Paddles** (Block Pong-Pong): the left stick's position, the d-pad or the mouse.
* **Touch panel** (Victory Furlong, new in release 20261224): player 1's crosshair is the pointer, moved as a gun's aim (the
  mouse, the left stick or the d-pad); button 1 or the mouse's left button touches the screen where it points.
* **Trackballs** (Sega Bass Fishing Challenge, new in release 20261224): the mouse (for the player the **Mouse aims** line gives
  it; its left and right buttons are Rotate Left and Right), the left stick (the further it is pushed, the faster the
  ball rolls) or the d-pad / a digital stick (faster the longer it is held). The ball moves the menus' cursor and casts
  (up and down); across, it picks the lure. As on the game's cabinet, which has no stick, the directions go to the
  ball only: buttons 1 and 2 rotate the angler, buttons 3 and 4 change the spot (any of them makes a menu's choice).
* **Wheel and pedals** (Faster Than Speed, Maximum Speed): the left stick or the d-pad steers; buttons are the
  accelerator and the brake. On its first start (no saved memory yet) the game opens its controller setting screen,
  which records how far the wheel and the pedals go: hold the stick or the d-pad all the way left, then all the way
  right, press the accelerator, then the brake, and press Start. Open the MiSTer menu once afterwards so the setting is
  saved. A saved memory from an earlier release may hold no ranges at all, and then the wheel and the pedals do nothing:
  delete the game's file in `config/nvram/` (`Faster Than Speed.nvm`, `Maximum Speed.nvm`) and set them up again.

These games need the MRAs of this release: the MRA tells the core which controller its game has.

## Service menu (game settings)

The **Service menu** line in the OSD holds the board's Test button for a quarter of a second: the BIOS opens its test
menu (game settings, coin settings, input and screen tests, bookkeeping). The menu moves with Test and enters with Service
(as its screen says), so map both in the OSD's input mapping to use it: the MRAs give them no default place. Some games
(The King of Fighters XI) also take the stick and the buttons there; others (Samurai Shodown VI) take only Test and
Service.

## OSD

* **Video**: 480i (the default) or 240p; **480i fields** (normal or swapped) and **480i flicker filter** (the games' own
  vertical filter), greyed out in 240p.
* **CPU clock (overclock)**, a page of its own: **Clock** 73.6 MHz (No OC, safe: the default), 90 MHz (Min OC), 101 MHz
  (Avg OC) or 115.7 MHz (Max OC), kept per game; **Reset to apply**. Above 73.6 MHz the CPU runs faster than the FPGA
  design is verified for: games may hang, restart or show glitches, and then the clock is lowered for that game.
  Overclocking only raises the clock (no voltage) and should not harm the MiSTer, but it is at your own risk. **If a game
  hangs or restarts at a raised clock, switch the MiSTer off and on** before playing on: a failure at 115.7 MHz can leave
  the FPGA's way into memory stuck, and every core then stops at the BIOS's "MAIN MEMORY ERROR" until a power cycle.
* **Autosave NVRAM**, **Save NVRAM**: the backup memory (settings, high scores, bookkeeping) to the SD card, as
  `config/nvram/<game>.nvm`; with Autosave on it is saved when the OSD is opened.
* **Service menu**, **Reset**.
* **Flip screen**: the picture turned 180 degrees (the upright games, by how the display is turned).
* **Elastic vblank** (Auto, On or Off, kept per game): on, the vertical
  blank interrupt waits while the game is still sending its scene, so a game whose scene takes a little longer than a
  field draws more pictures a second. Auto has it on in every game but Metal Slug 6, Dirty Pigskin Football and NeoGeo
  Battle Coliseum, which run slower or stutter with it, and Extreme Hunting, whose gun does not work with it (their
  MRAs say so); On and Off try a game the other way.
* In the gun games: **Crosshair** (off, P1, P2 or both: a red and a green cross where the guns aim). In the gun games
  and Block Pong-Pong: **P1 stick** and **P2 stick** (Auto, Aim: the stick's position is the place on the screen, or
  D-pad: the stick moves the aim) and **Mouse aims** (P1, P2 or off).

## Timing

The SH-4 on a clock of its own: 73.6 MHz (810 MHz / 11; what timing analysis signs off), 90, 101.25 or 115.7 MHz (810 MHz /
9, 8 or 7), set while the machine is held in reset. The rest of the machine at 81 MHz. The video: 640 pixels a line at 13.5
MHz, NTSC line timing (858 samples, 15.73 kHz): 480i at 59.94 fields a second, or 240p at 60.05 Hz (each line the average of
the game's two). The Atomiswave draws 640 x 480 progressive frames for its own 31 kHz output; the core shows them as 480i or
240p.

## Build

Quartus Prime Lite 17.0.2 (MiSTer's toolchain): open `Atomiswave.qpf` or `quartus_sh --flow compile Atomiswave`. The
release is the DV1 build (`MISTER_DEBUG_NOHDMI`, set in `Atomiswave.qsf`) with the sound RAM in the SDRAM module
(`AW_SND_SDRAM`, set there too; without it the sound RAM is in DDR3, no module is needed and the core is about 1,000
ALMs larger) and the AICA's effect DSP (`AW_DSP`, reverb and echo: `rtl/aica_dsp.sv`, after skmp's caique), in the
releases since 20261224; it needs `AW_SND_SDRAM` (with the sound RAM in DDR3 its reads fall behind and it skips samples). The
core fills 92 to 95% of the FPGA's logic (the release 20261224: 93%), so the
fitter's seed matters: the release's seed is the one in the qsf (`Atomiswave.sdc` tells the fitter the clocks are a
little tighter than they are), and a new placement is first tried at 115.7 MHz on a MiSTer (`tools/board/`) before it is
released. The MRAs are written by `python tools/aw_rom/mkmra.py mra` from the set tables of `tools/aw_rom/mkgame.py`
(taken from MAME 0.289's `src/mame/sega/dc_atomiswave.cpp`).

## Simulation (Verilator 5 in WSL)

Each block has a bench of its own under `sim/`, against MAME or Flycast, and the whole machine runs from power-on in
`sim/sys/tb_aw.cpp` (the BIOS, a game's start-up and its first frames). The renderer: `sim/aw2d/regress.sh` (the tile core
and the list builder against their models, every captured game frame). The SH-4: `sim/sh4/` (Flycast's recorded
instruction traces replayed through the core). The AICA: `sim/aica/`. How each part works and what was measured is in
`docs/`: `system.md`, `sh4.md`, `renderer2d.md`, `aica.md`, `core.md` (the builds' history), and the study that started the
core, `architecture.md`, `workload.md` and `other_games.md`.

## Release

`python tools/release.py <build dir or RBF> <YYYYMMDDx>` copies a finished build into `releases/` with its fitter and
timing summaries; `python tools/package.py` writes `dist/Atomiswave_MiSTer_<date>.zip` (the SD card structure:
`_Arcade/_Atomiswave/_DV1/`, `_Arcade/cores/`; no ROMs), copies the prototype converter to `dist/awproto.py`, and prints
the checksums for `dist/RELEASE_NOTES_<date>.md`. `dist/` keeps only the latest release and is not in the repository:
attach the zip and `awproto.py` to the GitHub release.

## Credits

* **MAME** (the Atomiswave driver by Samuele Zannoli, R. Belmont, ElSemi, David Haywood, Angelo Salese, Olivier Galibert
  and MetalliC; the PowerVR2 by Olivier Galibert; the AICA by ElSemi, Deunan Knute and R. Belmont; BSD-3-Clause): the
  hardware knowledge, the ROM sets' layout and a reference for every comparison.
* **Andreas Naive**: the cartridges' decryption (MAME's `awboard.cpp`), which the core's cartridge board follows.
* **Flycast**: the reference the SH-4 (its recorded instruction traces, replayed through the core) and the AICA were
  checked against.
* **ika-musume**: [HS3](https://github.com/ika-musume/HS3), the SH-3 core the SH-4 is built on (BSD-2-Clause).
* **Stefanos Kornilios Mitsis Poiitidis (skmp)**: his model of the SH-4's FIPR and FTRV, measured on a Dreamcast
  (`sh4_fpu_approx.h`, MIT), which the core's vector unit computes bit for bit; and his AICA DSP in caique, which the
  core's effect DSP follows.
* **The MiSTer framework** (Sorgelig and contributors); the DDR3 arbiter and the scan-out's line fetching follow the
  owner's Gaelco 3D core.
* **bonna79**: the fix to the framework's f2sdram terminator (pull request #3), which finishes a write burst cut short when
  leaving the core; and, from bonna79's fork, the CPU's pairs of simple instructions in one clock with its fetching ahead,
  and the renderer's line that ends where a triangle's edge leaves it.

## Licence

GPL-3.0-or-later (`LICENSE`); the SH-4's HS3-derived files BSD-2-Clause (`rtl/sh4/LICENSE.HS3`), the FIPR / FTRV model
MIT.

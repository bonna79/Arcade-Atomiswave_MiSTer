#!/usr/bin/env python3
"""mkmra.py <out dir>: a set of .mra files for each build of the core (SETS: the DV1 build's in <out dir>/_DV1/,
its <rbf> AtomiswaveDV1), each with an .mra for the 28 games (and the six clones in
_alternatives/_<the parent's name>/; a preliminary game, none since 2026-12-24, in _preliminary/ and its clones in
_preliminary/_alternatives/), so that Main_MiSTer loads them from your MAME 0.289 zips
(games/mame/<game>.zip and awbios.zip, merged or split) with no converted image.

Main_MiSTer (support/arcade/mra_loader.cpp, get_rbf) starts the core _Arcade/cores/<rbf>.rbf or <rbf>_<anything>.rbf
(any case; of several, the alphabetically last): AtomiswaveDV1_<date>.rbf. The HDMI build, later, gets its own name
(AtomiswaveHDMI) and set (_HDMI), so both can be installed; their sets share each game's .nvm and settings file.

What Main_MiSTer does with it (support/arcade/mra_loader.cpp): each <rom> is assembled from the zips (every part's CRC
checked), written straight into DDR3 at its `address`, and freed before the next one, so no more than 32 MB is held
at a time. The layout is mkgame.py's: the BIOS at 0x24020000, the cartridge region from 0x24040000 (each part at its
offset in MAME's driver, the gaps filled as the driver fills them), each <rom> as download index 2; then the header
(0x24000000: "AWG1", the key, the region's size, the controls' flags, the name) as index 1, last: the core starts when it is in.
Before it the backup SRAM's file, <nvram index="4" size="131072"/> (Main_MiSTer's config/nvram/<name>.nvm: the core
clears the SRAM when a load begins and takes the file, if there is one, through aw_nvram.sv).

The BIOS <rom> carries one patch (BIOS_PATCH): at reset the BIOS compares the cartridge's 64 name bytes (copied to RAM
0x0C010010) with the ones it programmed into its own flash at 0x18000 for the cartridge before; on a difference it
clears the whole backup SRAM, erases that flash sector and programs the new name (0x7C4-0x8BE), else it goes on at
0x8C0. The core's BIOS flash is a read-only copy of the dump (0x18000 all FF), so every boot was a new cartridge and
the .nvm just loaded was wiped: no settings or scores kept. The `bf` at 0x7B0 made a `nop`, the BIOS always takes
the same-cartridge path, as a MAME machine does from its second boot on (MiSTer keeps an .nvm per game, so a new
game's SRAM is the core's clear, all zero, which is what the BIOS's clear leaves).

Some games' cartridges carry patches the same way (CART_PATCHES, 2026-12-16), encrypted for their place with
awcrypt.py: Extreme Hunting 2 past its network-board check (Flycast's patches), Sports Shooting USA's gun tables
when its own calibration has not been done, Victory Furlong's network play off, Fist of the North Star's
texture decompressors made faster (fotns_dec.py), Dolphin Blue's triangle-strip routines and clipper made faster
(dolphin_vtx.py, dolphin_twin.py, dolphin_clip.py) and Knights of Valour's vertex lighting, colour packing and lit
strip senders made faster (kov_light.py, kov_send.py).

mkmra.py --check <MAME ROM dir> <game> <image.aw>: loads the game's .mra as Main_MiSTer would (in Python) and compares
every byte written with an image mkgame.py made.
"""
import os
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mkgame import GAMES, BIOS, PARENT  # noqa: E402
from awcrypt import encrypt  # noqa: E402
import dolphin_vtx  # noqa: E402
import dolphin_twin  # noqa: E402
import dolphin_clip  # noqa: E402
import kov_light  # noqa: E402
import kov_send  # noqa: E402
import fotns_dec  # noqa: E402

NAMES = {
    'anmlbskt': 'Animal Basket', 'ggisuka': 'Guilty Gear Isuka', 'kofnw': 'The King of Fighters NeoWave',
    'kofxi': 'The King of Fighters XI', 'mslug6': 'Metal Slug 6', 'salmankt': 'Salaryman Kintaro',
    'samsptk': 'Samurai Shodown VI', 'sushibar': 'Sushi Bar', 'vfurlong': 'Victory Furlong',
    'waidrive': 'WaiWai Drive',
    'basschal': 'Sega Bass Fishing Challenge Version A', 'blokpong': 'Block Pong-Pong',
    'claychal': 'Sega Clay Challenge', 'demofist': 'Demolish Fist', 'dirtypig': 'Dirty Pigskin Football',
    'dolphin': 'Dolphin Blue', 'fotns': 'Fist Of The North Star', 'ftspeed': 'Faster Than Speed',
    'ggx15': 'Guilty Gear X ver. 1.5', 'kov7sprt': 'Knights of Valour - The Seven Spirits',
    'maxspeed': 'Maximum Speed', 'ngbc': 'NeoGeo Battle Coliseum', 'rangrmsn': 'Ranger Mission',
    'rumblef': 'The Rumble Fish', 'rumblef2': 'The Rumble Fish 2', 'sprtshot': 'Sports Shooting USA',
    'xtrmhnt2': 'Extreme Hunting 2', 'xtrmhunt': 'Extreme Hunting',
    # the clones, in _alternatives/_<the parent's name>/
    'kofnwj': 'The King of Fighters NeoWave (Japan)', 'ngbcj': 'NeoGeo Battle Coliseum (Japan)',
    'rumblefp': 'The Rumble Fish (prototype)', 'rumblf2p': 'The Rumble Fish 2 (prototype)',
    'anmlbskta': 'Animal Basket (19 Jan 2005)', 'basschalo': 'Sega Bass Fishing Challenge',
}
# Preliminary (in _preliminary/, their clones in _preliminary/_alternatives/_<the parent's name>/): games not tested
# for play yet, most of them made for a controller the core does not have yet (a gun, a wheel, a fishing reel); they
# boot and run their attract. Dirty Pigskin Football is in the main folder since 2026-12-06 (the owner's test: it plays,
# slowly), Block Pong-Pong since 2026-12-16 (with its paddles; its logo right in 240p since build 20261215b), Maximum
# Speed since 2026-12-16 (the owner played it, with the wheel set up on its controller setting screen), Extreme Hunting
# since 2026-12-16 (the owner's test: its aim right with the gun tables of 2026-12-14), Ranger Mission since 2026-12-16
# (the owner's test: its aim and play right, slowly), Victory Furlong since 2026-12-16 (it runs, slowly; a touch-screen
# game, and the core has no touch panel: the owner's call), Sports Shooting USA since 2026-12-16 (the owner's
# two-player game: both players' shots where aimed, with its calibration patch), Extreme Hunting 2 and Sega Clay
# Challenge since 2026-12-18 (the owner's test of build 20261217b: both work; Extreme Hunting 2 with its cartridge
# patches, slow in heavy 3D scenes; Clay Challenge with its own gun calibration), Faster Than Speed since 2026-12-18
# (the owner's test: its race and wheel right, at about two-thirds of its speed), Sega Bass Fishing Challenge since
# 2026-12-24 (the owner's test of build 20261223a: its controls and trackballs right; slow gameplay).
PRELIM = set()


# each build's set: its folder under <out dir> and its core's name (the rbf's name up to "_<date>")
SETS = {'_DV1': 'AtomiswaveDV1'}


def folder(out, game):
    """where the game's .mra goes under out: _preliminary/ for PRELIM's, a clone in _alternatives/_<parent's name>/"""
    parent = PARENT.get(game, game)
    d = os.path.join(out, '_preliminary') if parent in PRELIM else out
    return os.path.join(d, '_alternatives', '_' + NAMES[parent]) if game in PARENT else d
# Each game's buttons, cabinet button 1 to 5 (the core's A to E: Atomiswave SHOT1-3 and SHOT4-5), with a default
# place on a pad for each (MiSTer's names: A right, B bottom, X top, Y left). The MRA's <buttons> names them in the
# OSD and hides the others ("-"): only what the game uses can be mapped. MiSTer gives the defaults to the shown names
# in turn, so a "-" has no default (Maximum Speed's had one until 2026-12-14: its gas was on Y and Start on B, the
# owner's report that no button worked). From flycast's per-game input names,
# the publishers' panel pictures and manuals (docs/core.md lists the sources).
# Not listed: no reliable source (the core's A to E stay). A game with no buttons has only Start and Coin (its
# controller, a wheel, gun, trackball or touch panel, is not in the core yet).
FIGHT5 = ('Y', 'X', 'R', 'B', 'A')      # top row punches, bottom row kicks, the fifth on R
BUTTONS = {
    'demofist': (('Guard', 'Attack', 'Jump'), ('Y', 'B', 'A')),
    'dirtypig': (('Snap/Pass Red/Tackle', 'Pass Blue/Switch', 'Turbo'), ('B', 'Y', 'A')),
    'dolphin':  (('Shoot', 'Jump', 'Special'), ('Y', 'B', 'X')),
    'fotns':    (('Light Punch', 'Heavy Punch', 'Boost', 'Light Kick', 'Heavy Kick'), FIGHT5),
    'ggisuka':  (('Kick', 'Slash', 'Heavy Slash', 'Punch', 'Turn'), ('B', 'X', 'A', 'Y', 'R')),
    'ggx15':    (('Kick', 'Slash', 'Heavy Slash', 'Punch'), ('B', 'X', 'A', 'Y')),
    'kov7sprt': (('Light Attack', 'Heavy Attack', 'Jump'), ('Y', 'X', 'B')),
    'kofnw':    (('Light Punch', 'Strong Punch', 'Heat Mode', 'Light Kick', 'Strong Kick'), FIGHT5),
    'kofxi':    (('Light Punch', 'Strong Punch', 'Blow-off', 'Light Kick', 'Strong Kick'), FIGHT5),
    'mslug6':   (('Shoot', 'Jump', 'Grenade', 'Slug Attack', 'Switch Weapon'), ('Y', 'B', 'X', 'A', 'R')),
    'ngbc':     (('Light Punch', 'Strong Punch', 'Tag', 'Light Kick', 'Strong Kick'), FIGHT5),
    'rumblef':  (('Light Punch', 'Strong Punch', 'Dodge', 'Light Kick', 'Strong Kick'), FIGHT5),
    'rumblef2': (('Light Punch', 'Strong Punch', 'Dodge', 'Light Kick', 'Strong Kick'), FIGHT5),
    'samsptk':  (('Light Slash', 'Medium Slash', 'Heavy Slash', 'Kick', 'Special'), ('Y', 'X', 'A', 'B', 'R')),
    'basschal': (('Rotate Left', 'Rotate Right', 'Spot Left', 'Spot Right'), ('Y', 'A', 'L', 'R')),
    'xtrmhunt': (('Trigger', 'Pump'), ('A', 'B')), 'xtrmhnt2': (('Trigger', 'Pump'), ('A', 'B')),
    'rangrmsn': (('Trigger', 'Pump'), ('A', 'B')), 'claychal': (('Trigger', 'Pump'), ('A', 'B')),
    'sprtshot': (('Trigger', 'Pump'), ('A', 'B')), 'ftspeed': (('Boost', 'Gas', 'Brake'), ('Y', 'A', 'B')),
    'blokpong': ((), ()), 'maxspeed': (('-', 'Gas', 'Brake'), ('A', 'B')), 'salmankt': ((), ()), 'vfurlong': (('Touch',), ('A',)),
    # no reliable description of their controls: the core's own names and places, so that Test and Service have no
    # default place here either (as in every other game's MRA)
    'anmlbskt': (('A', 'B', 'C', 'D', 'E'), ('A', 'B', 'X', 'Y', 'R')),
    'sushibar': (('Rotate Left', 'Rotate Right', 'Drop'), ('A', 'B', 'X')),
    'waidrive': (('A', 'B', 'C', 'D', 'E'), ('A', 'B', 'X', 'Y', 'R')),
}


# The header's fourth word, the game's controls for the core (Atomiswave.sv's hdr_flags): bit 0 the light-gun games
# (guns on Maple buses 2 and 3, flycast's createAtomiswaveDevices; rtl/aw_guns.sv); bits 2:1 the games that read
# analogue axes from controllers on buses 2 and 3: 1 paddles (Block Pong-Pong), 2 a wheel and pedals (the driving
# games; the pedals are buttons 2 and 3), 3 two trackballs, Dreamcast mice on buses 2 and 3 (Sega Bass Fishing
# Challenge: its device table asks for them, and Flycast gives it two maple_mouse devices; rtl/aw_track.sv); bit 3 the gun games whose gun library takes its 15 kHz table in every video
# mode (rtl/holly_pvr.sv: the place the gun reports); bit 5 Sega Clay Challenge, which sets the gun tables to its own
# calibration (holly_pvr.sv: its default for the 31 kHz mode; the owner saw its shots up and right of the aim with the
# 15 kHz table, 2026-12-16); bit 4 the games that run slower with the elastic vblank
# (holly_pvr.sv), so the core keeps the vblank interrupt on time for them: they draw a picture every two interrupts,
# and an interrupt held for the scene stretches both (board, attract, 2026-12-16: Metal Slug 6's frame counter 40.5 a
# second without it, 21 to 27 with it; Dirty Pigskin 34.4 and 28.0; NeoGeo Battle Coliseum's intro stutters with it,
# the owner's test of 2026-12-18, smooth with the OSD's Off; Extreme Hunting's gun does not work with it, the owner's
# test of build 20261219a, the first with the elastic vblank allowed in the gun games); bit 6 Victory Furlong, whose
# touch panel is a serial controller on the SH-4's SCIF (rtl/aw_touch.sv; the touch is player 1's aim and button 1).
# A clone has its parent's.
GUNS = {'xtrmhunt', 'xtrmhnt2', 'rangrmsn', 'claychal', 'sprtshot'}
GUNS_15K = {'xtrmhunt', 'xtrmhnt2'}
GUNS_OWN = {'claychal'}
PADDLES = {'blokpong'}
WHEELS = {'ftspeed', 'maxspeed'}
TRACKBALLS = {'basschal'}
NO_ELASTIC = {'mslug6', 'dirtypig', 'ngbc', 'xtrmhunt'}
TOUCH = {'vfurlong'}


def flags(game):
    g = PARENT.get(game, game)
    f = (9 if g in GUNS_15K else 33 if g in GUNS_OWN else 1) if g in GUNS else 2 if g in PADDLES else 4 if g in WHEELS \
        else 6 if g in TRACKBALLS else 0
    return f | (16 if g in NO_ELASTIC else 0) | (64 if g in TOUCH else 0)


def buttons(game):
    """The MRA's <buttons> line, or None (the core's own names). A clone has its parent's."""
    game = PARENT.get(game, game)
    if game not in BUTTONS:
        return None
    names, pad = BUTTONS[game]
    shown = list(names) + ['-'] * (5 - len(names)) + ['Start', 'Coin', 'Test', 'Service']
    default = list(pad) + ['Start', 'Select', '-', '-']
    return '  <buttons names="%s" default="%s" count="%d"/>' % (','.join(shown), ','.join(default), len(names))


BASE = 0x24000000
CART = BASE + 0x40000
BIOS_PATCH = (0x7B0, bytes([0x09, 0x00]))  # the BIOS's `bf 0x7C4` (8B 08) at 0x7B0 made a `nop`: see the top
PIECE = 0x2000000                       # at most 32 MB in one <rom>
FILL_UNIT = 256                         # a filled gap: this many literal bytes, repeated


def _at(load, ram):
    """the cartridge byte offset of RAM address ram in a program the game loads from cartridge offset load to
    0x8C010000"""
    return load + ram - 0x8C010000


# Cartridge patches (2026-12-16), each (cartridge byte offset, plaintext SH-4 words): written into the .mra encrypted
# for the word's place (awcrypt.py), as <part>s that split the ROM file around them, as the BIOS patch does. The
# programs as awcrypt.py decrypts them, checked against the board's and Flycast's main RAM.
SS_DEFAULT = (427, 695, 993, 100, 300, 437)
CART_PATCHES = {
    # Extreme Hunting 2 waits for a network board ("ERROR OCCURRED, 100 NETBD NOT RESPOND"); Flycast's two patches
    # for it (core/cheats.cpp, "Fixed BOOT strapper"), made in the ROM:
    'xtrmhnt2': [
        # its boot program (cartridge 0x100, at 0x8C010000) runs a start-up state machine (0x8C033F70, the state at
        # 0x8C067B04); state 0 calls the network board's start (0x8C035790) and takes what it returns as the next
        # state: its `jsr @r1` made `mov #1,r0`, straight to state 1 (Flycast sets the state 0 to 1)
        (_at(0x100, 0x8C033FD2), [0xE001]),
        # the game (cartridge 0x300100, at 0x8C010000): state 2 of its check (0x8C09ACB0) branches to "not
        # acceptable by main board"; the `bra` made a `nop`, as Flycast does
        (_at(0x300100, 0x8C09ACC8), [0x0009]),
        # the BINary Loader (cartridge 0x80100, at 0x8CF00100) keeps a memory pool over 0x8C010000-0x8CF00000 and
        # writes a pool link over the loaded game's first word (0x8C9378C0, the board's RAM); Flycast puts the word
        # back each frame ("fix boot"). The pool's start (its literal at 0x8CF1C70C) made 0x8C010020: the link then
        # lands in the game's padding (0x8C010014-0x8C01002F, which its branch at 0x8C010010 jumps over)
        (0x80100 + 0x8CF1C70C - 0x8CF00100, [0x0020]),
    ],
    # Sports Shooting USA sets the gun library's tables (0x8C03D7D8: player, dot, line, x, y) from its settings
    # (0x8C24ACB8), which are all zero until its own calibration has been done in the test menu: every shot then
    # lands in the middle (the owner's test, 2026-12-16). Its routine for it (0x8C028F34) picks the settings by the
    # video cable (0x8C054A64: '1' a VGA cable, the core's PDTRA; '8' else, which the core never reports): the VGA
    # part rewritten in its own and the other part's place, so that a player whose table is zero gets the tables the
    # core's gun reports for the game's own calibration points, x -300, 0, 300 and y -220, 0, 150 (the 31 kHz
    # table: dot 427, 695, 993, line 100, 300, 437; the owner's calibration on the MiSTercade measured these but one
    # aim). The other cable's settings are not set any more (the library's own tables, as for the game's other
    # cables).
    'sprtshot': [
        (_at(0x100, 0x8C028F66), [0x8934]),            # cable '8': bt to the end (0x8C028FD2)
        (_at(0x100, 0x8C028F6C), [
            0x3ACC, 0x3BCC,                             # add r12,r10 (y); add r12,r11 (x)
            0x65D3, 0x7504, 0x6052, 0x6653, 0x2008,     # player 1: r5 = dot (+4); r0 = its first; r6 = r5; tst r0,r0
            0x8F04, 0x7618,                             # bf/s 1f; add #24,r6 (line)
            0xC70D, 0x6503, 0x6603, 0x760C,             # zero: mova default,r0; r5 = r0; r6 = r0 + 12
            0x2FA6, 0x67B3, 0x4E0B, 0xE400, 0x7F04,     # 1: push y; r7 = x; jsr @r14; mov #0,r4; pop
            0x65D3, 0x7510, 0x6052, 0x6653, 0x2008,     # player 2: r5 = dot (+16), as player 1's
            0x8F04, 0x7618,
            0xC705, 0x6503, 0x6603, 0x760C,
            0x2FA6, 0x67B3, 0x4E0B, 0xE401, 0x7F04,
            0xA00F, 0x0009] +                           # bra to the end (0x8C028FD2)
            [w for v in SS_DEFAULT for w in (v & 0xFFFF, v >> 16)] +    # 0x8C028FB4: the default dot, line
            [0x0009] * 3),
    ],
    # Victory Furlong's network settings (20 bytes; the first a mask, bit 0 the AW card, bit 1 the network: the test
    # menu's NETWORK PLAY) asked for an AW card before a game, and its test menu hung (the owner, 2026-12-21): with
    # the network bit its network library (0x8C316AA8) retries a transfer whose timeout never passes, as its clock
    # (0x8C301120) reads 0 without the communication cartridge's driver (0x8C44C340, never opened: "ERROR1" at
    # start). Its start (0x8C23A4F4) reads the settings and fills in the defaults (0x8C23A794) only when they are
    # blank, the mask 2: the defaults' mask made 0 (NETWORK PLAY OFF) and taken at every start, so that a save
    # with the network or the card on gets them off too. The test menu still hung with the network off (the
    # library's transfers are flushed on the way there): the clock's no-driver branch made a count that runs 100
    # microseconds a read (0x8C3C6A90, the driver's cached time, else unused), so the library's timeouts pass
    'vfurlong': [
        (_at(0x100, 0x8C23A58C), [0xE501]),            # mov #0,r5 -> mov #1,r5: the defaults whatever was read
        (_at(0x100, 0x8C23A7C0), [0xE200]),            # mov #2,r2 -> mov #0,r2: the defaults' mask
        (_at(0x100, 0x8C30112E), [
            0xD211, 0x6022, 0x7064,                     # mov.l @(8C301174),r2 (8C3C6A90); mov.l @r2,r0; add #100,r0
            0xA011, 0x2202]),                           # bra 8C30115A (r0 = it, the return); mov.l r0,@r2
    ],
    # Fist of the North Star unpacks textures for its intro with two routines (0x8C010598 16-bit, 0x8C010B98 8-bit)
    # that keep every variable in memory: 2.3 fields of CPU in one go every 11 fields or so at 115.7 MHz, so those
    # pictures took three fields or more, the intro ran 4.7 s long and its title song ended early and started again
    # (2026-12-22). Both rewritten in their own places, the same results bit for bit and 2.7 times faster in the
    # core's clocks (fotns_dec.py)
    'fotns': [(_at(0x100, at), words) for at, words in fotns_dec.patches()],
    # Dolphin Blue sends its 3D models' triangle strips with a routine (0x8C31AB58) that takes about 100 of the
    # core's clocks a triangle: pair moves after FSCHG, and a branch waiting for T after each of six depth compares.
    # Rewritten in its place, the same results bit for bit (2026-12-22, dolphin_vtx.py). Its near-plane clipper
    # (0x8C31AD7C) and second strip routine (0x8C31B2A0, no depth tests) the same way (2026-12-23, dolphin_clip.py,
    # dolphin_twin.py)
    'dolphin': [(_at(0x100, at), words)
                for at, words in dolphin_vtx.patches() + dolphin_clip.patches() + dolphin_twin.patches()],
    # Knights of Valour lights its 3D vertices (0x8C22C23C, its directional light 0x8C22BEB4) and packs their colours
    # (0x8C2B1970) in about 616 of the core's clocks a vertex: in the IGS logo two thirds of the CPU, so the logo took
    # 3 fields a step instead of 2 and its sounds and music came late. Rewritten in their places, the same results bit
    # for bit, in about 429 clocks (2026-12-22, kov_light.py). Its two lit strip senders (0x8C27EF78, 0x8C2711DC),
    # compiled without optimisation, the same way (2026-12-23, kov_send.py): the logo's second part still took a
    # little over 2 fields of work a step
    'kov7sprt': [(_at(0x100, at), words) for at, words in kov_light.patches() + kov_send.patches()],
}


def cart_patches(game):
    """the game's cartridge patches as (byte offset, the bytes as the cartridge holds them)"""
    key = GAMES[game][2]
    out = []
    for off, words in sorted(CART_PATCHES.get(game, [])):  # a clone's ROM is its own: none of its parent's
        out.append((off, b''.join(struct.pack('<H', encrypt(w, (off >> 1) + i, key)) for i, w in enumerate(words))))
    return out


def segments(game):
    """the cartridge region as (offset, length, part or None for a gap): what MAME's region holds after loading the
    parts in order. A later part at the same offset replaces an earlier one (Victory Furlong's two program ROMs); one
    that starts inside an earlier part hides the rest of it (Guilty Gear Isuka's ic10, half covered by ic11; Sega Clay
    Challenge's files of 16 MB + 256 bytes at every 16 MB, the region ending with the last one's 256), so only the
    earlier part's first bytes are read (the part's `length`)"""
    size, fill, key, parts = GAMES[game]
    at = {}
    for name, off, ln, crc in parts:
        at[off] = (name, off, ln, crc)
    offs = sorted(at)
    segs, pos = [], 0
    for i, off in enumerate(offs):
        name, off, ln, crc = at[off]
        if i + 1 < len(offs) and offs[i + 1] < off + ln:
            nxt = at[offs[i + 1]]
            assert nxt[1] + nxt[2] >= off + ln, game          # the later part covers the earlier one's tail
            ln = offs[i + 1] - off
        if off > pos:
            segs.append((pos, off - pos, None))
        segs.append((off, ln, (name, crc)))
        pos = off + ln
    if pos < size:
        segs.append((pos, size - pos, None))
    return segs


def pieces(game):
    """the segments grouped into <rom>s of at most PIECE bytes (gaps split as needed)"""
    out, cur, cur_len = [], [], 0
    for off, ln, part in segments(game):
        while ln:
            room = PIECE - cur_len
            if room == 0 or (part and ln > room):
                out.append(cur)
                cur, cur_len, room = [], 0, PIECE
            take = ln if part else min(ln, room)
            cur.append((off, take, part))
            cur_len += take
            off += take
            ln -= take
    if cur:
        out.append(cur)
    return out


def hexbytes(b):
    return ' '.join('%02X' % x for x in b)


def mra(game, core='AtomiswaveDV1'):
    size, fill, key, parts = GAMES[game]
    name = NAMES[game]
    zips = '|'.join(g + '.zip' for g in [game] + ([PARENT[game]] if game in PARENT else []))
    hdr = struct.pack('<4I', 0x31475741, key, size, flags(game)) + game.encode().ljust(32, b'\0')
    L = ['<misterromdescription>',
         '  <name>%s</name>' % name,
         '  <setname>%s</setname>' % game,
         '  <rbf>%s</rbf>' % core,
         '  <mameversion>0289</mameversion>'] + ([buttons(game)] if buttons(game) else []) + [
         '  <!-- made by tools/aw_rom/mkmra.py: the BIOS and the cartridge into DDR3, then the header, which starts the',
         '       machine; your own ROM sets in games/mame (%s and awbios.zip) -->' % zips.replace('|', ', '),
         '  <rom index="2" zip="awbios.zip|%s" md5="none" address="0x%08X">' % (zips, BASE + 0x20000),
         '    <part name="%s" crc="%08x" length="0x%X"/>' % (BIOS[0], BIOS[2], BIOS_PATCH[0]),
         '    <part>%s</part>' % hexbytes(BIOS_PATCH[1]),
         '    <part name="%s" crc="%08x" offset="0x%X"/>' % (BIOS[0], BIOS[2], BIOS_PATCH[0] + len(BIOS_PATCH[1])),
         '  </rom>']
    fill_hex = hexbytes(bytes([fill]) * FILL_UNIT)
    for pc in pieces(game):
        start = pc[0][0]
        L.append('  <rom index="2" zip="%s" md5="none" address="0x%08X">' % (zips, CART + start))
        for off, ln, part in pc:
            if part:
                full = next(p[2] for p in parts if p[0] == part[0])
                at = 0                                  # the file's bytes from here, then a patch, and on
                for po, pb in [(o - off, b) for o, b in cart_patches(game) if off <= o < off + ln]:
                    if po > at:
                        L.append('    <part name="%s" crc="%08x"%s length="0x%X"/>' % (
                            part[0], part[1], ' offset="0x%X"' % at if at else '', po - at))
                    L.append('    <part>%s</part>' % hexbytes(pb))
                    at = po + len(pb)
                if at == 0 and ln == full:
                    L.append('    <part name="%s" crc="%08x"/>' % part)
                elif at < ln:
                    L.append('    <part name="%s" crc="%08x"%s%s/>' % (
                        part[0], part[1], ' offset="0x%X"' % at if at else '',
                        ' length="0x%X"' % (ln - at) if ln < full else ''))
            else:
                L.append('    <part repeat="0x%X">%s</part>' % (ln // FILL_UNIT, fill_hex))
        L.append('  </rom>')
    L += ['  <!-- the backup SRAM (settings, scores) from and to config/nvram/<this file name>.nvm, before the header -->',
          '  <nvram index="4" size="131072"/>',
          '  <rom index="1" md5="none" address="0x%08X">' % BASE,
          '    <part>%s</part>' % hexbytes(hdr),
          '  </rom>',
          '</misterromdescription>', '']
    return '\n'.join(L)


def check(romdir, game, image):
    """the .mra loaded as Main_MiSTer would, byte for byte against mkgame.py's image"""
    zips = {}

    def zf(n):
        p = os.path.join(romdir, n)
        if n not in zips:
            zips[n] = zipfile.ZipFile(p) if os.path.exists(p) else None
        return zips[n]

    def part_data(zipnames, pname, crc):
        for zn in zipnames.split('|'):
            z = zf(zn)
            if not z:
                continue
            for i in z.infolist():
                if i.CRC == crc or os.path.basename(i.filename) == pname:
                    d = z.read(i)
                    if zlib.crc32(d) & 0xffffffff != crc:
                        sys.exit('%s: CRC mismatch' % pname)
                    return d
        sys.exit('%s not found in %s' % (pname, zipnames))

    img = bytearray(open(image, 'rb').read())           # the image has the BIOS and the cartridge as dumped
    struct.pack_into('<I', img, 12, flags(game))        # and no controls' flags
    q = 0x20000 + BIOS_PATCH[0]
    img[q:q + len(BIOS_PATCH[1])] = BIOS_PATCH[1]
    for o, b in cart_patches(game):
        img[0x40000 + o:0x40000 + o + len(b)] = b
    root = ET.fromstring(mra(game))
    written = 0
    for rom in root.findall('rom'):
        addr = int(rom.get('address'), 0)
        buf = bytearray()
        for p in rom.findall('part'):
            if p.get('name'):
                d = part_data(rom.get('zip'), p.get('name'), int(p.get('crc'), 16))
                d = d[int(p.get('offset', '0'), 0):]
                n = int(p.get('length', '-1'), 0)
                buf += d[:n] if n > 0 else d
            else:
                buf += bytes.fromhex(p.text.replace(' ', '')) * int(p.get('repeat', '1'), 0)
        o = addr - BASE
        want = bytes(img[o:o + len(buf)])
        if bytes(buf) != want:
            bad = next(i for i in range(len(buf)) if i >= len(want) or buf[i] != want[i])
            sys.exit('%s: <rom> at %08X differs from the image at byte %X' % (game, addr, bad))
        print('  <rom index="%s"> at %08X: %6.2f MB, equal' % (rom.get('index'), addr, len(buf) / 1048576))
        written += len(buf)
    hdr_len = 48
    if written != len(img) - 0x20000 + hdr_len:
        sys.exit('%s: %d bytes written, the image has %d (less its header padding)' % (game, written, len(img)))
    print('%s: every byte of the image written, equal' % game)


def main():
    if len(sys.argv) == 5 and sys.argv[1] == '--check':
        check(sys.argv[2], sys.argv[3], sys.argv[4])
        return
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = sys.argv[1]
    for sub, core in SETS.items():
        for game in sorted(GAMES):
            d = folder(os.path.join(out, sub), game)
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, NAMES[game] + '.mra')
            with open(path, 'w', newline='\n') as f:
                f.write(mra(game, core))
            print('%s: %d <rom>s' % (path, len(pieces(game)) + 2))


if __name__ == '__main__':
    main()

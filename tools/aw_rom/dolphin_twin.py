#!/usr/bin/env python3
"""dolphin_twin.py (2026-12-23): Dolphin Blue's second triangle-strip routine (the one without depth tests), rewritten
for speed, as a cartridge patch (mkmra.py CART_PATCHES['dolphin'], with dolphin_vtx.py's).

Why: in play the game spends about a twelfth of its instructions here, and on the core's SH-4 a vertex took about
47 clocks in the routine's loop, and a strip's first and last vertex about 116 more (its strips are short, about 7.6
vertices): it writes each vertex in register pairs (FSCHG before and after, which makes the next FPU instruction wait,
and a pair move is two steps), and stores w - 1.0 right after the subtraction.

The game's routine (0x8C31B2A0, cartridge program at 0x8C010000) takes r4 the strips, r5 the transformed vertices
(16 bytes each: x, y, z, w), r6 the strip count in bits 13-0 and in bits 15-14 the padding after each triangle's
record (in halfwords), r7 the store-queue address the vertices go to, fr4 the texture scale. A strip is its vertex
count n (its sign ignored) and n records of three halfwords: the vertex's index, u, v (signed; times the scale); the
padding follows the records from the third on. Every vertex is sent, 32 bytes: a parameter control word (0xE0000000,
0xF0000000 for a strip's last), x, y, z, u, v, w, w - 1.0. It adds the strips' vertex counts to the words at
0x8C3F21D0 and 0x8C3F21CC and returns r0 the next store-queue address.

The rewrite keeps the same results bit for bit: the same words sent in the same order (the same FPU operations on
the same operands: FLOAT, FMUL by the scale, FSUB of 1.0), the counts, the memory written (the stack: r10, r9, r8 as
the game saves them), r0-r15, FPUL, T and FPSCR as the game leaves them; fr0-fr11 are the caller's to save and none of
the routine's callers reads one after the call (work/exp/kov/fpscan.py). It uses single moves, works out the next
vertex's u, v and w - 1.0 while the current one's words are written (w - 1.0 last), keeps r7 at the slot's +28 (one
add a vertex), prefetches the vertices as the game does, and loads no vertex right after a store-queue send (the send
holds the bus for a few clocks). It fits in the game's routine's place, its literal pool included.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh4asm  # noqa: E402

AT, END = 0x8C31B2A0, 0x8C31B3B4        # the routine and its literal pool (0x8C31B3B4 is another routine)

# r1 the vertices, r2 the strip's vertices left, r3 the strips left, r6 the padding (bytes), r7 the slot + 28, r8 a
# vertex, r9 a halfword, r10 0xE0000000, r0 28; fr1-fr3 x, y, z, fr6/fr7 u, v, fr8/fr9 w, w - 1.0 of the vertex to
# send, fr10 the next one's u; fr11 1.0
SRC = """
    mov.l r10,@-r15
    mov.l r9,@-r15
    mov.l r8,@-r15
    mov.l @(t_3fff,pc),r1
    mov r6,r3
    and r1,r3
    mov #-14,r2
    shld r2,r6
    mov #3,r2
    and r2,r6
    shll r6
    mov #0,r1
    mov.l @(t_e0,pc),r10
    mov #28,r0
    fldi1 fr11
    add #28,r7
; a strip's first vertex A (sent here) and second B (into the loop's registers)
strip:
    mov.w @r4+,r2
    mov.w @r4+,r8
    mov.w @r4+,r9
    shll2 r8
    lds r9,fpul
    shll2 r8
    float fpul,fr6
    mov.w @r4+,r9
    add r5,r8
    lds r9,fpul
    fmov.s @r8+,fr1
    fmov.s @r8+,fr2
    fmul fr4,fr6
    fmov.s @r8+,fr3
    fmov.s @r8,fr8
    cmp/pz r2
    float fpul,fr7
    mov.w @r4+,r8
    bt s_pos
    neg r2,r2
s_pos:
    mov.w @r4+,r9
    fmov fr8,fr9
    shll2 r8
    fmul fr4,fr7
    lds r9,fpul
    shll2 r8
    mov.w @r4+,r9
    add r5,r8
    fsub fr11,fr9
    pref @r8
    add r2,r1
    fmov.s fr8,@-r7
    add #-2,r2
    fmov.s fr7,@-r7
    fmov.s fr6,@-r7
    fmov.s fr3,@-r7
    fmov.s fr2,@-r7
    float fpul,fr10
    fmov.s fr1,@-r7
    mov.l r10,@-r7
    fmov.s fr9,@(r0,r7)
    lds r9,fpul
    pref @r7
    fmul fr4,fr10
    add #60,r7
    float fpul,fr7
    fmov fr10,fr6
    fmul fr4,fr7
    fmov.s @r8+,fr1
    fmov.s @r8+,fr2
    fmov.s @r8+,fr3
    fmov.s @r8,fr8
    fmov fr8,fr9
    fsub fr11,fr9
; the triangles: the next record read, its vertex's u, v, w - 1.0 worked out, while the current vertex is sent
top:
    mov.w @r4+,r8
    mov.w @r4+,r9
    shll2 r8
    fmov.s fr8,@-r7
    lds r9,fpul
    shll2 r8
    float fpul,fr10
    mov.w @r4+,r9
    fmov.s fr7,@-r7
    add r5,r8
    pref @r8
    fmov.s fr6,@-r7
    add r6,r4
    fmov.s fr3,@-r7
    lds r9,fpul
    fmov.s fr2,@-r7
    fmul fr4,fr10
    fmov.s fr1,@-r7
    mov.l r10,@-r7
    fmov.s fr9,@(r0,r7)
    pref @r7
    float fpul,fr7
    add #60,r7
    fmov fr10,fr6
    dt r2
    fmul fr4,fr7
    fmov.s @r8+,fr1
    fmov.s @r8+,fr2
    fmov.s @r8+,fr3
    fmov.s @r8,fr8
    fmov fr8,fr9
    bf/s top
    fsub fr11,fr9
; the strip's last vertex (0xE0000000 shifted right arithmetically is 0xF0000000)
    mov r10,r9
    shar r9
    fmov.s fr8,@-r7
    fmov.s fr7,@-r7
    fmov.s fr6,@-r7
    fmov.s fr3,@-r7
    fmov.s fr2,@-r7
    fmov.s fr1,@-r7
    mov.l r9,@-r7
    fmov.s fr9,@(r0,r7)
    pref @r7
    dt r3
    bf/s strip
    add #60,r7
    add #-28,r7
    mov.l @(t_sent,pc),r2
    mov r2,r3
    add #-4,r3
    mov.l @r2,r4
    mov.l @r3,r5
    add r1,r4
    add r1,r5
    mov.l r4,@r2
    mov.l r5,@r3
    mov r7,r0
    mov.l @r15+,r8
    mov.l @r15+,r9
    rts
    mov.l @r15+,r10
    .align 4
t_3fff:
    .long 0x00003FFF
t_e0:
    .long 0xE0000000
t_sent:
    .long 0x8C3F21D0
"""


def patches():
    """[(RAM address, words)]: the routine in the game's routine's place"""
    w = sh4asm.assemble(SRC, AT)
    if AT + 2 * len(w) > END:
        raise ValueError('the routine does not fit: %d of %d bytes' % (2 * len(w), END - AT))
    return [(AT, w)]


if __name__ == '__main__':
    for at, w in patches():
        print('%08X: %d of %d bytes' % (at, 2 * len(w), END - AT))

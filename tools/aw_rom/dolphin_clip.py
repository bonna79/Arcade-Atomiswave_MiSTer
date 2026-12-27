#!/usr/bin/env python3
"""dolphin_clip.py (2026-12-23): Dolphin Blue's near-plane clipper (0x8C31AD7C, called by its triangle-strip routine,
dolphin_vtx.py) rewritten for speed, as a cartridge patch (mkmra.py CART_PATCHES['dolphin']).

Why: in play the game spends about a twelfth of its instructions here, and on the core's SH-4 a call took about 1,440
clocks: it waits for each divide and each FPU result before it stores it, turns each colour byte into a float with an
unsigned fix (a compare and a branch that never apply: a byte is never negative), and moves every word through the FPU.

The game's routine takes r4, r5, r6 a triangle's three transformed vertices A, B, C (x, y, z, w or a packed colour),
fr4/fr5, fr6/fr7, fr8/fr9 their texture coordinates, r7 the store-queue address. Unless bit 16 of the word at 0x8C3F21A0
is set (then it returns at once), it builds a 36-byte record for each on the stack (w or colour, v, u, z, y, x, the
screen x and y over z, 1 / z), walks the edges (C, A), (A, B), (B, C) and for each edge whose ends lie on two sides of
1 / z = 1 adds the point where it crosses (its x and y on the screen, z 1.0, u, v, and w or each colour byte, all
interpolated), then the edge's end if it lies in front (1 / z > 1). With the word at 0x8C36BB0C not zero, the third
and fourth points' w become C's. It sends the first, second, fourth (when there are four) and third point (the last
with control word 0xF0000000, the others 0xE0000000) as the strip routine sends a vertex, adds the points to the word
at 0x8C3F21D0 and returns r0 the next store-queue address.

The rewrite keeps the same results bit for bit: the same words sent in the same order, the count, the memory written
(every stack word, the records and the game's own spills at the stack's +0, +4 and +8 included), r0-r15, PR, T and
FPUL as the game leaves them; fr0-fr11 are the caller's to save, and its only caller (the strip routine's code at
0x8C31AD20) reads none after the call (work/exp/dolphin/vtxtest.py runs the strip routine with them spoiled). The FPU
operations are the game's on the same operands, but for the colour bytes: a byte's float minus another's is exact, so
the float of the two bytes' difference is the same number (one conversion for two conversions and a subtraction), and
the unsigned fixes are left out: the one after each conversion applies to a negative number only, the one before each
interpolated byte's conversion to an integer to 2^31 or more or NaN, and a crossing's t is in [0, 1] or NaN (the ends'
1 / z lie on two sides of 1), so an interpolated byte is in [0, 255] or NaN, whose integer is 0x80000000 either way.
It starts each divide as soon as the divider is free, works out the words while the FPU computes, moves words that are
only copied with integer moves, and decides which vertices are in front once.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh4asm  # noqa: E402

AT, END = 0x8C31AD7C, 0x8C31B2A0        # the routine and its literal pools (0x8C31B2A0 is the second strip routine)

# The records: A at the stack's +156, B +192, C +228 (r13, r11, r12 while they are built). The points at the stack's +12
# (r8), 36 bytes apart (r9 the next). In the edge loop: r11 the edge's first end P, r12 its second Q, r1 and r2 whether
# they are in front, r10 the others' (bit 0 the next Q's, a 1 above them), r13 1 for colours, r14 the points so far.
SRC = """
    mov.l r14,@-r15
    mov.l r13,@-r15
    mov.l r12,@-r15
    mov.l r11,@-r15
    mov.l r10,@-r15
    mov.l r9,@-r15
    mov.l r8,@-r15
    fmov.s fr15,@-r15
    fmov.s fr14,@-r15
    mov.w @(w_frame,pc),r0
    fmov.s fr13,@-r15
    fmov.s fr12,@-r15
    add r0,r15
    mov.l @(l_flag,pc),r1
    mov.l @(l_bit,pc),r3
    mov.l @r1,r2
    tst r3,r2
    bt go
    bra exit
    nop
; the records: the divider takes 1 / A.z, 1 / (g0 * s1), 1 / (g0 * s2), 1 / B.z, 1 / C.z in turn
go:
    mov #8,r0
    fmov.s @(r0,r4),fr3
    fldi1 fr2
    mov.l @(l_g,pc),r14
    fdiv fr3,fr2
    mov.l @(l_s1,pc),r3
    fmov.s @r14,fr10
    mov.l @(l_s2,pc),r2
    fmov.s @r3,fr1
    fmov fr10,fr15
    fmov.s @r2,fr0
    fmul fr1,fr15
    mov.w @(w_rec,pc),r13
    fmov fr10,fr13
    add r15,r13
    mov r13,r11
    add #36,r11
    fmul fr0,fr13
    mov r11,r12
    add #36,r12
    mov #12,r0
    fmov.s @(r0,r14),fr14
    mov #16,r0
    fmov.s @(r0,r14),fr12
    mov #8,r0
    fmov.s fr4,@(r0,r13)
    fmov.s @r4,fr1
    fmov.s fr6,@(r0,r11)
    fmov.s fr8,@(r0,r12)
    mov #4,r0
    fsub fr14,fr1
    fmov.s fr5,@(r0,r13)
    fldi1 fr10
    fmov.s fr7,@(r0,r11)
    fdiv fr15,fr10
    fmov.s fr9,@(r0,r12)
    fmov.s @(r0,r4),fr3
    mov.l @(12,r4),r1
    mov.l @(8,r4),r2
    fsub fr12,fr3
    mov.l r1,@(0,r13)
    mov.l @(4,r4),r1
    mov.l r2,@(12,r13)
    mov.l @r4,r2
    fmov.s @r5,fr4
    mov.l r1,@(16,r13)
    mov.l r2,@(20,r13)
    fsub fr14,fr4
    mov.l @(12,r5),r1
    mov.l @(8,r5),r2
    mov.l r1,@(0,r11)
    fmov.s @(r0,r5),fr5
    mov.l @(4,r5),r1
    mov.l r2,@(12,r11)
    fsub fr12,fr5
    mov.l @r5,r2
    mov.l r1,@(16,r11)
    fldi1 fr11
    mov.l r2,@(20,r11)
    fdiv fr13,fr11
    fmov.s @r6,fr6
    mov.l @(12,r6),r1
    mov.l @(8,r6),r2
    fsub fr14,fr6
    mov.l r1,@(0,r12)
    mov.l @(4,r6),r1
    mov.l r2,@(12,r12)
    fmov.s @(r0,r6),fr7
    mov.l @r6,r2
    mov.l r1,@(16,r12)
    fsub fr12,fr7
    mov.l r2,@(20,r12)
    mov #32,r0
    fmov.s fr2,@(r0,r13)
    fmul fr2,fr1
    mov #8,r0
    fmov.s @(r0,r5),fr0
    fldi1 fr8
    mov.l @(l_mode,pc),r3
    fmul fr2,fr3
    mov.l @r3,r3
    mov r15,r8
    add #12,r8
    fmul fr10,fr1
    mov r8,r9
    mov #0,r14
    fdiv fr0,fr8
    fmov.s @(r0,r6),fr0
    fmul fr11,fr3
    fldi1 fr9
    mov #24,r0
    fmov.s fr1,@(r0,r13)
    mov #28,r0
    fmov.s fr3,@(r0,r13)
    fdiv fr0,fr9
    fmul fr8,fr4
    mov #32,r0
    fmov.s fr8,@(r0,r11)
    fmul fr8,fr5
    fldi1 fr0
    fcmp/gt fr0,fr2
    movt r1
    fmul fr10,fr4
    fcmp/gt fr0,fr8
    movt r2
    fmul fr11,fr5
    mov #2,r10
    mov r3,r0
    cmp/eq #35,r0
    fmul fr9,fr6
    movt r3
    mov #32,r0
    fmov.s fr9,@(r0,r12)
    fmul fr9,fr7
    fcmp/gt fr0,fr9
    mov #24,r0
    fmov.s fr4,@(r0,r11)
    movt r6
    or r6,r10
    shll r10
    fmul fr10,fr6
    or r2,r10
    shll r10
    or r1,r10
    fmul fr11,fr7
    mov r6,r1
    mov #28,r0
    fmov.s fr5,@(r0,r11)
    mov #24,r0
    fmov.s fr6,@(r0,r12)
    mov #28,r0
    fmov.s fr7,@(r0,r12)
    mov r12,r11
    mov r13,r12
    mov r3,r13
; the edges (C, A), (A, B), (B, C)
edge:
    shlr r10
    movt r2
    cmp/eq r1,r2
    bf cross
e_in:
    tst r2,r2
    bf copy
e_next:
    mov r2,r1
    mov r12,r11
    mov r10,r0
    cmp/eq #1,r0
    bf/s edge
    add #36,r12
    bra out
    nop
copy:
    mov.l @r12,r3
    mov.l @(4,r12),r4
    mov.l @(8,r12),r5
    mov.l r3,@r9
    mov.l @(12,r12),r3
    mov.l r4,@(4,r9)
    mov.l @(16,r12),r4
    mov.l r5,@(8,r9)
    mov.l @(20,r12),r5
    mov.l r3,@(12,r9)
    mov.l r4,@(16,r9)
    mov.l r5,@(20,r9)
    add #1,r14
    bra e_next
    add #36,r9
w_frame:
    .word 0xFEF8
w_rec:
    .word 156
    .align 4
l_flag:
    .long 0x8C3F21A0
l_bit:
    .long 0x00010000
l_g:
    .long 0x8C3F2158
l_s1:
    .long 0x8C3F218C
l_s2:
    .long 0x8C3F2190
l_mode:
    .long 0x8C3F2E88
; the crossing: t = (1 - P.iz) / (Q.iz - P.iz), then each word P + t * (Q - P)
cross:
    mov #32,r0
    fmov.s @(r0,r11),fr4
    fmov.s @(r0,r12),fr1
    fmov fr4,fr0
    fldi1 fr3
    fneg fr0
    fsub fr4,fr1
    mov #24,r0
    fmov.s @(r0,r11),fr5
    fmov.s @(r0,r12),fr6
    mov #28,r0
    fadd fr3,fr0
    fmov.s @(r0,r11),fr7
    fmov.s @(r0,r12),fr8
    mov #8,r0
    fmov.s @(r0,r11),fr9
    fmov.s @(r0,r12),fr10
    fdiv fr1,fr0
    fsub fr5,fr6
    mov #4,r0
    fmov.s @(r0,r11),fr11
    fmov.s @(r0,r12),fr1
    mov.l @r11,r3
    fsub fr7,fr8
    mov.l @r12,r4
    mov r3,r5
    shlr16 r5
    fsub fr9,fr10
    tst r13,r13
    bf/s colour
    fsub fr11,fr1
; w
    fmac fr0,fr6,fr5
    fmov.s @r11,fr2
    fmov.s @r12,fr3
    fmac fr0,fr8,fr7
    mov.l r11,@(4,r15)
    fmac fr0,fr10,fr9
    fsub fr2,fr3
    fmac fr0,fr1,fr11
    fmov fr14,fr4
    fmov fr12,fr6
    fmac fr0,fr3,fr2
    fmov fr15,fr0
    mov #8,r0
    fmac fr0,fr5,fr4
    fmov fr13,fr0
    fmov.s fr9,@(r0,r9)
    fmac fr0,fr7,fr6
    mov #4,r0
    fmov.s fr11,@(r0,r9)
    fldi1 fr1
    mov #12,r0
    fmov.s fr1,@(r0,r9)
    fmov.s fr2,@r9
    mov #20,r0
    fmov.s fr4,@(r0,r9)
    mov #16,r0
    fmov.s fr6,@(r0,r9)
    add #1,r14
    bra e_in
    add #36,r9
; the colour bytes: each P's byte and Q's minus P's as floats
colour:
    fmac fr0,fr6,fr5
    mov r4,r6
    shlr16 r6
    shlr8 r5
    fmac fr0,fr8,fr7
    shlr8 r6
    lds r5,fpul
    sub r5,r6
    fmac fr0,fr10,fr9
    mov r3,r5
    shlr16 r5
    fmac fr0,fr1,fr11
    extu.b r5,r5
    float fpul,fr1
    lds r6,fpul
    mov r4,r6
    shlr16 r6
    float fpul,fr4
    extu.b r6,r6
    lds r5,fpul
    sub r5,r6
    float fpul,fr6
    mov r3,r5
    shlr8 r5
    lds r6,fpul
    extu.b r5,r5
    float fpul,fr8
    mov r4,r6
    shlr8 r6
    lds r5,fpul
    extu.b r6,r6
    float fpul,fr10
    sub r5,r6
    mov #8,r0
    fmov.s fr9,@(r0,r9)
    lds r6,fpul
    mov #4,r0
    float fpul,fr9
    fmov.s fr11,@(r0,r9)
    extu.b r3,r5
    extu.b r4,r0
    lds r5,fpul
    mov r0,r6
    float fpul,fr11
    sub r5,r6
    lds r6,fpul
    float fpul,fr2
    lds r0,fpul
    float fpul,fr3
    fmac fr0,fr4,fr1
    fmov.s fr3,@r15
    mov #8,r0
    fmac fr0,fr8,fr6
    fmov.s fr3,@(r0,r15)
    fmov fr14,fr8
    fmac fr0,fr9,fr10
    fmov fr12,fr9
    fmac fr0,fr2,fr11
    fmov fr15,fr0
    ftrc fr1,fpul
    fmac fr0,fr5,fr8
    fmov fr13,fr0
    sts fpul,r3
    ftrc fr6,fpul
    shll16 r3
    fmac fr0,fr7,fr9
    shll8 r3
    sts fpul,r5
    ftrc fr10,fpul
    shll16 r5
    or r5,r3
    sts fpul,r5
    ftrc fr11,fpul
    shll8 r5
    or r5,r3
    fldi1 fr2
    mov #12,r0
    fmov.s fr2,@(r0,r9)
    sts fpul,r5
    mov #20,r0
    fmov.s fr8,@(r0,r9)
    or r5,r3
    mov #16,r0
    fmov.s fr9,@(r0,r9)
    mov.l r3,@r9
    add #1,r14
    bra e_in
    add #36,r9
; the points out: the first, the second, the fourth when there are four, the third; r11 C's record
out:
    mov.l @(l_c3w,pc),r3
    mov.l @r3,r2
    tst r2,r2
    bt send
    mov.l @r11,r3
    mov #72,r0
    mov.l r3,@(r0,r8)
    mov #108,r0
    mov.l r3,@(r0,r8)
send:
    fmov.s @r8,fr4
    fldi1 fr5
    fneg fr5
    mov.l @(l_e0,pc),r5
    fmov fr4,fr3
    fadd fr5,fr3
    mov.l @(4,r8),r1
    mov.l @(8,r8),r2
    mov.l r1,@(20,r7)
    mov.l @(12,r8),r1
    mov.l r2,@(16,r7)
    mov.l @(16,r8),r2
    mov.l r1,@(12,r7)
    mov.l @(20,r8),r1
    mov.l r2,@(8,r7)
    mov #36,r0
    fmov.s @(r0,r8),fr6
    mov.l r1,@(4,r7)
    mov r7,r6
    add #32,r6
    fmov fr6,fr7
    fmov.s fr3,@-r6
    fadd fr5,fr7
    fmov.s fr4,@-r6
    mov.l r5,@r7
    pref @r7
    mov r8,r4
    add #36,r4
    add #32,r7
    mov.l @(4,r4),r1
    mov.l @(8,r4),r2
    mov.l r1,@(20,r7)
    mov.l @(12,r4),r1
    mov.l r2,@(16,r7)
    mov.l @(16,r4),r2
    mov.l r1,@(12,r7)
    mov.l @(20,r4),r1
    mov.l r2,@(8,r7)
    mov #72,r0
    fmov.s @(r0,r8),fr8
    mov.l r1,@(4,r7)
    mov r7,r6
    add #32,r6
    fmov fr8,fr9
    fmov.s fr7,@-r6
    fadd fr5,fr9
    fmov.s fr6,@-r6
    mov.l r5,@r7
    pref @r7
    mov r14,r0
    cmp/eq #3,r0
    bt/s third
    add #32,r7
    mov #108,r0
    fmov.s @(r0,r8),fr10
    mov r8,r4
    add #108,r4
    fmov fr10,fr11
    fadd fr5,fr11
    mov.l @(4,r4),r1
    mov.l @(8,r4),r2
    mov.l r1,@(20,r7)
    mov.l @(12,r4),r1
    mov.l r2,@(16,r7)
    mov.l @(16,r4),r2
    mov.l r1,@(12,r7)
    mov.l @(20,r4),r1
    mov.l r2,@(8,r7)
    mov.l r1,@(4,r7)
    mov r7,r6
    add #32,r6
    fmov.s fr11,@-r6
    fmov.s fr10,@-r6
    mov.l r5,@r7
    pref @r7
    add #32,r7
third:
    mov r8,r4
    add #72,r4
    mov.l @(4,r4),r1
    mov.l @(8,r4),r2
    mov.l r1,@(20,r7)
    mov.l @(12,r4),r1
    mov.l r2,@(16,r7)
    mov.l @(16,r4),r2
    mov.l r1,@(12,r7)
    mov.l @(20,r4),r1
    mov.l r2,@(8,r7)
    mov.l r1,@(4,r7)
    mov.l @(l_f0,pc),r3
    mov r7,r6
    add #32,r6
    fmov.s fr9,@-r6
    fmov.s fr8,@-r6
    mov.l r3,@r7
    pref @r7
    mov.l @(l_sent,pc),r4
    add #32,r7
    mov.l @r4,r2
    mov r11,r6
    add r14,r2
    mov.l r2,@r4
exit:
    mov.w @(w_back,pc),r1
    mov r7,r0
    add r1,r15
    fmov.s @r15+,fr12
    fmov.s @r15+,fr13
    fmov.s @r15+,fr14
    fmov.s @r15+,fr15
    mov.l @r15+,r8
    mov.l @r15+,r9
    mov.l @r15+,r10
    mov.l @r15+,r11
    mov.l @r15+,r12
    mov.l @r15+,r13
    rts
    mov.l @r15+,r14
w_back:
    .word 0x0108
    .align 4
l_c3w:
    .long 0x8C36BB0C
l_e0:
    .long 0xE0000000
l_f0:
    .long 0xF0000000
l_sent:
    .long 0x8C3F21D0
"""


def labels():
    return sh4asm.labels_of(SRC, AT)


def patches():
    """[(RAM address, words)]: the routine in the game's routine's place"""
    w = sh4asm.assemble(SRC, AT)
    if AT + 2 * len(w) > END:
        raise ValueError('the routine does not fit: %d of %d bytes' % (2 * len(w), END - AT))
    return [(AT, w)]


if __name__ == '__main__':
    for at, w in patches():
        print('%08X: %d of %d bytes' % (at, 2 * len(w), END - AT))

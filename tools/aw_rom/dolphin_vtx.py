#!/usr/bin/env python3
"""dolphin_vtx.py (2026-12-22): Dolphin Blue's triangle-strip vertex routine, rewritten for speed, as a cartridge
patch (mkmra.py CART_PATCHES['dolphin']).

Why: the game spends about a fifth of its instructions in this routine and the clipper it calls, and on the core's
SH-4 the routine takes about 100 clocks a triangle: it moves the vertex words in register pairs (FSCHG, which makes the
next FPU instruction wait, and pair moves are two steps each) and tests the six depths of every triangle with a
compare-and-branch each, the branch waiting for T.

The game's routine (0x8C31AB58, cartridge program at 0x8C010000) takes r4 the strips, r5 the transformed vertices
(16 bytes each: x, y, z, a fourth word w; floats), r6 the strip count in bits 13-0 and in bits 15-14 the padding
after each triangle's record (in halfwords), r7 the store-queue address the vertices go to, fr4 the texture scale.
A strip is its vertex count n (its sign ignored) and n records of three halfwords: the vertex's index, u, v (signed;
times the scale). Each vertex sent is 32 bytes: a parameter control word (0xE0000000, or 0xF0000000 for a strip's
last), x, y, z, u, v, w, w - 1.0. A triangle is sent when all three depths are in (0, 1]; a run of such triangles
goes as one strip, its first triangle sending all three vertices, the next ones one each, and the run's last vertex
the end word. A triangle that is not in, but has a vertex with a depth strictly in (0, 1), goes to the game's clipper
(0x8C31AD7C), from the game's own code at 0x8C31AD20, which this patch leaves as it is but for its branch back. It
adds the vertices it sent to the word at 0x8C3F21D0 and the strip vertices it read to 0x8C3F21CC, and returns r0 the
next store-queue address.

The rewrite keeps the same results bit for bit: the same vertices in the same order, the same counts, r0, and at the
clipper's call every register and the stack as the game has them (fr0 0, fr1 the last w - 1 sent). It keeps single
moves, tests only C's depth while a run is open (A and B are in), writes B's words while C's compares settle and the
control word last, and spreads the FPU work (the core's FPU does one operation at a time: FLOAT and FMUL about 3
clocks, FSUB 5, FCMP 2). The registers it leaves for its caller (C code) are the same but fr0, fr4, fr6 and fr8,
which the calling convention leaves to the routine. It fits in the game's routine's place.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh4asm  # noqa: E402

AT, END = 0x8C31AB58, 0x8C31AD20        # the routine, up to the game's clipper call
CLIP, CLIP_BACK = 0x8C31AD20, 0x8C31AD5C  # the game's clipper call and its branch back (bra; mov r0,r7 in the slot)
KNOWN = {                               # the game's literal pool after the clipper call
    'l3fff': 0x8C31AD60, 'le0': 0x8C31AD64, 'lf0': 0x8C31AD68, 'lsent': 0x8C31AD6C, 'lread': 0x8C31AD70,
    'clip': CLIP,
}

# r1 vertices sent, r2 strip vertices read, r3 strips left, r6 the padding (bytes), r8/r9 the two control words,
# r10 triangles left in the strip, r11-r13 the vertices A, B, C (their 16 bytes), r14 the open run's vertices sent
# but its last (0: none open); fr5/fr7/fr9 the depths of A, B, C, fr10-fr15 their u and v; fr0 0, fr2 1.0, fr3 the
# scale. A vertex sent: r0 its 16 bytes, r7 the slot, the words written down from +24 and +28 last but the control
# word.
ENTRY = """
    mov.l @(l3fff,pc),r1
    fmov.s fr15,@-r15
    fmov.s fr14,@-r15
    fmov.s fr13,@-r15
    fmov.s fr12,@-r15
    mov.l r14,@-r15
    mov.l r13,@-r15
    mov.l r12,@-r15
    mov.l r11,@-r15
    mov.l r10,@-r15
    mov.l r9,@-r15
    mov.l r8,@-r15
    sts.l pr,@-r15
    mov r6,r3
    and r1,r3
    mov #-14,r2
    shld r2,r6
    mov #3,r2
    and r2,r6
    shll r6
    mov #0,r1
    mov #0,r2
    mov.l @(le0,pc),r8
    mov.l @(lf0,pc),r9
    fmov fr4,fr3
    fldi1 fr2
strip:
    mov.w @r4+,r10
    mov.w @r4+,r11
    mov.w @r4+,r0
    shll2 r11
    lds r0,fpul
    shll2 r11
    mov.w @r4+,r0
    float fpul,fr10
    add r5,r11
    lds r0,fpul
    cmp/pz r10
    bt s_pos
    neg r10,r10
s_pos:
    fmul fr3,fr10
    add r10,r2
    mov #8,r0
    fmov.s @(r0,r11),fr5
    float fpul,fr11
    mov.w @r4+,r12
    add #-2,r10
    mov.w @r4+,r0
    shll2 r12
    fmul fr3,fr11
    lds r0,fpul
    shll2 r12
    mov.w @r4+,r0
    float fpul,fr12
    add r5,r12
    lds r0,fpul
    mov #8,r0
    fmul fr3,fr12
    fmov.s @(r0,r12),fr7
    mov #0,r14
    float fpul,fr13
    fmul fr3,fr13
    .align 4
"""
# C read; then with a run open B is sent (its words while C's compares settle), its control word by C's depth
LOOP = """
top:
    mov.w @r4+,r13
    mov.w @r4+,r0
    shll2 r13
    lds r0,fpul
    mov.w @r4+,r0
    float fpul,fr14
    shll2 r13
    lds r0,fpul
    add r5,r13
    mov #8,r0
    fmov.s @(r0,r13),fr9
    fmul fr3,fr14
    tst r14,r14
    bt slow
send_b:
    mov r12,r0
    fmov.s @r0+,fr4
    float fpul,fr15
    fmov.s @r0+,fr6
    add #4,r0
    fmov.s @r0,fr8
    fmov.s @r0,fr1
    add #28,r7
    fmul fr3,fr15
    fmov.s fr8,@-r7
    fmov.s fr13,@-r7
    fcmp/gt fr0,fr9
    fmov.s fr12,@-r7
    fsub fr2,fr1
    fmov.s fr7,@-r7
    bf out_a
    fmov.s fr6,@-r7
    fmov.s fr4,@-r7
    fcmp/gt fr2,fr9
    mov #24,r0
    fmov.s fr1,@(r0,r7)
    bt out_b
    mov.l r8,@-r7
    pref @r7
    add #32,r7
    add #1,r14
shift:
    add r6,r4
    fmov fr12,fr10
    mov r4,r0
    mov r12,r11
    add #6,r0
    mov r13,r12
    pref @r0
    fmov fr13,fr11
    fmov fr14,fr12
    fmov fr15,fr13
    fmov fr7,fr5
    dt r10
    bf/s top
    fmov fr9,fr7
    tst r14,r14
    bt next
    mov r13,r0
    fmov.s @r0+,fr4
    fmov.s @r0+,fr6
    add #4,r0
    fmov.s @r0,fr8
    fmov.s @r0,fr1
    add #28,r7
    fsub fr2,fr1
    fmov.s fr8,@-r7
    fmov.s fr15,@-r7
    fmov.s fr14,@-r7
    fmov.s fr9,@-r7
    fmov.s fr6,@-r7
    fmov.s fr4,@-r7
    mov #24,r0
    fmov.s fr1,@(r0,r7)
    mov.l r9,@-r7
    add r14,r1
    pref @r7
    add #1,r1
    add #32,r7
next:
    dt r3
    bf strip
    mov.l @(lsent,pc),r3
    mov.l @(lread,pc),r4
    mov.l @r3,r5
    mov.l @r4,r6
    add r1,r5
    add r2,r6
    mov.l r5,@r3
    mov.l r6,@r4
    mov r7,r0
    lds.l @r15+,pr
    mov.l @r15+,r8
    mov.l @r15+,r9
    mov.l @r15+,r10
    mov.l @r15+,r11
    mov.l @r15+,r12
    mov.l @r15+,r13
    mov.l @r15+,r14
    fmov.s @r15+,fr12
    fmov.s @r15+,fr13
    fmov.s @r15+,fr14
    rts
    fmov.s @r15+,fr15
"""
# C not in: B ends the run (from out_a its words from +8 still to write, from out_b only the control word); then a
# vertex strictly inside (0, 1) sends the triangle to the clipper: this is the routine's end, the game's call next
OUT = """
out_a:
    fmov.s fr6,@-r7
    fmov.s fr4,@-r7
    mov #24,r0
    fmov.s fr1,@(r0,r7)
out_b:
    mov.l r9,@-r7
    pref @r7
    add #32,r7
    add r14,r1
    add #1,r1
    mov #0,r14
partial:
    fcmp/gt fr0,fr5
    bf p_b
    fcmp/gt fr5,fr2
    bt clip
p_b:
    fcmp/gt fr0,fr7
    bf p_c
    fcmp/gt fr7,fr2
    bt clip
p_c:
    fcmp/gt fr0,fr9
    bf shift
    fcmp/gt fr9,fr2
    bf shift
"""
# no run open (fr0 made 0 again: the clipper uses it): all three in sends A, then B as above (C's test passes
# again); A.z <= 0, the usual way out, skips A in the clip test
SLOW = """
slow:
    fldi0 fr0
    fcmp/gt fr0,fr5
    bf s_out_a
    fcmp/gt fr0,fr7
    bf s_out
    fcmp/gt fr0,fr9
    bf s_out
    fcmp/gt fr2,fr5
    bt s_out
    fcmp/gt fr2,fr7
    bt s_out
    fcmp/gt fr2,fr9
    bt s_out
    mov r11,r0
    fmov.s @r0+,fr4
    fmov.s @r0+,fr6
    add #4,r0
    fmov.s @r0,fr8
    fmov.s @r0,fr1
    add #28,r7
    fsub fr2,fr1
    fmov.s fr8,@-r7
    fmov.s fr11,@-r7
    fmov.s fr10,@-r7
    fmov.s fr5,@-r7
    fmov.s fr6,@-r7
    fmov.s fr4,@-r7
    mov #24,r0
    fmov.s fr1,@(r0,r7)
    mov.l r8,@-r7
    pref @r7
    add #32,r7
    bra send_b
    mov #1,r14
s_out:
    float fpul,fr15
    bra partial
    fmul fr3,fr15
s_out_a:
    float fpul,fr15
    bra p_b
    fmul fr3,fr15
"""
SRC = ENTRY + LOOP + SLOW + '\n    .org 0x%X\n' % (END - 2 * sum(1 for k, _ in sh4asm._lines(OUT) if k == 'ins')) + OUT


def patches():
    """[(RAM address, words)]: the routine in the game's routine's place, and the clipper call's branch back"""
    w, labels = sh4asm.assemble_labels(SRC, AT, KNOWN)
    if AT + 2 * len(w) != END:
        raise ValueError('the routine does not end at the clipper call: %d of %d bytes' % (2 * len(w), END - AT))
    d = (labels['shift'] - (CLIP_BACK + 4)) // 2
    if not -2048 <= d < 2048:
        raise ValueError('branch back too far')
    return [(AT, w), (CLIP_BACK, [0xA000 | (d & 0xFFF)])]


def _labels():
    """the source's labels and their addresses"""
    return sh4asm.assemble_labels(SRC, AT, KNOWN)[1]


if __name__ == '__main__':
    for at, w in patches():
        print('%08X: %d bytes' % (at, 2 * len(w)))

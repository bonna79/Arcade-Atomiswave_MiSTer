#!/usr/bin/env python3
"""kov_send.py (2026-12-23): Knights of Valour's two lit triangle-strip senders, rewritten for speed, as a cartridge
patch (mkmra.py CART_PATCHES['kov7sprt'], with kov_light.py).

Why: after kov_light.py the IGS logo's second part still took a little over 2 fields of CPU work a step (about 2.04),
so it took 3 fields a step and ran at 20 pictures a second for about 7 seconds, and its sounds came late. The two
senders were about 470 clocks of the core's CPU a vertex (277 the first, 188 the second): compiled without
optimisation, they keep the store-queue pointer and the strip pointer on the stack and go there for every word.

The game's routines (cartridge program at 0x8C010000), called from a mesh's table of routines (0x8C231F84, JSR @R2,
only r0 read after):
  0x8C27EF78 send_uv(r4 strips, r5 vertices, r6 the strip count | the padding << 14, r7 the store queue, fr4 the
    texture scale) -> r0 the store queue: for each strip (a count, negative for the other winding, then for each
    vertex its index and u, v as half-words, then 0-3 half-words of padding after each record from the third), the
    facing of each triangle (the cross product of the screen x, y at +4, +8 of the 64-byte vertices, times +-1.0,
    the sign changing each triangle), each vertex lit (lightvtx(sp+60, vertex+16, vertex+36, facing) and pack twice,
    or by its word at +32: 1 its colours at +48, +52; other values lit and then 0x8C2B1A72 adds +48, +52 in) and
    sent through the store queue: 0xE0000000 (0xF0000000 the strip's last), x, y, z, u, v scaled, the two colours;
    then adds the vertices to the words at 0x8C475BB4 and 0x8C475BB0.
  0x8C2711DC send_env(the same but fr4): the same with the strips' records just indices and u, v from the normal:
    0.5 nx + 0.5, 0.5 ny + 0.5 (FMAC); the facing kept in r9 and the sign in fr12.

The rewrite keeps the same results bit for bit: the same FPU operations on the same operands in the same roles; the
same frame, with every local's last value (the caller's caller reads old stack words); at every call of lightvtx the
same r8-r14 and fr12-fr15 as the game had (lightvtx pushes r8-r11 and its return address onto the stack, and a light
handler could push others), and after each the game's return address put where lightvtx saved its own (sp - 4); the
same store-queue words. The work: the pointers and counts read once a vertex (with displacements), the store queue
written with pre-decrement stores, the FPU's work spread between the loads, no branches but the loop's on the common
path. The scratch registers (r1-r7, fr0-fr11, T, FPUL) end differently: the caller is compiled code calling through a
table (it keeps nothing in them), and it reads none of fr0-fr11 before writing it (work/exp/kov/fpscan.py from
0x8C231F88). Strips of fewer than 3 vertices hang the game (its loop counts down from count - 2); here as well.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh4asm  # noqa: E402

A_AT, A_END = 0x8C27EF78, 0x8C27F418        # send_uv and its pools (0x8C27F418 is the next routine)
B_AT, B_END = 0x8C2711DC, 0x8C271520        # send_env and its pools
KNOWN = {'lv': 0x8C22C23C, 'pk': 0x8C2B1970, 'add': 0x8C2B1A72}

PUSH = """
    mov.l r14,@-r15
    mov.l r13,@-r15
    mov.l r12,@-r15
    mov.l r11,@-r15
    mov.l r10,@-r15
    mov.l r9,@-r15
    mov.l r8,@-r15
    fmov.s fr15,@-r15
    fmov.s fr14,@-r15
    fmov.s fr13,@-r15
    fmov.s fr12,@-r15
    sts.l pr,@-r15
"""
POP = """
    lds.l @r15+,pr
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
"""

# send_uv. The frame (sp+): 0 the store queue, 4 the strip pointer, 8 sp+76, 12 the facing, 16 the scale, 20 the
# vertices, 24/28 u, v of the vertex to send (scaled), 32 the sign, 36/40 v, u of the newest, 44 the strips left,
# 48 the padding (bytes), 52 +48's address (a first vertex of colour mode 2-), 56 the first vertex's y, 60-91 the
# light's colours. In the loop: r8 the strip's vertices sent, r9 the vertices of the strips before, r10 of all the
# strips so far, r11 the newest vertex, r12 the triangles left, r13 the vertex to send, r14 the one before it (its
# first colour once the first is sent); fr12 the first vertex's x, fr13-fr15 the vertex's y, x, z (the first's u, v,
# z when it is sent).
A_SRC = """
a_entry:
""" + PUSH + """
    add #-92,r15
    mov #16,r0
    mov.l r4,@(4,r15)
    mov.l r5,@(20,r15)
    mov.l r6,@(44,r15)
    mov.l r7,@r15
    fmov.s fr4,@(r0,r15)
    mov r4,r3
    add #6,r3
    pref @r3
    mov r6,r0
    mov #-14,r3
    shld r3,r0
    mov #3,r4
    and r0,r4
    shll r4
    mov.l @(a_3fff,pc),r2
    and r6,r2
    mov #0,r9
    mov.l r2,@(44,r15)
    mov r9,r10
    mov r15,r5
    add #76,r5
    mov.l r5,@(8,r15)
    mov.l r4,@(48,r15)
a_strip:                        ; a strip: the count, the first two vertices
    mov.l @(4,r15),r1
    mov.l @(20,r15),r2
    mov.w @r1+,r12              ; the count
    mov.w @r1+,r14              ; the first vertex
    fldi1 fr3
    shll2 r14
    shll2 r14
    shll2 r14
    add r2,r14
    pref @r14
    cmp/pz r12
    bt/s a_pos
    mov #32,r0
    fneg fr3
    neg r12,r12
a_pos:
    fmov.s fr3,@(r0,r15)        ; the sign
    mov.w @r1+,r3               ; u
    add r12,r10
    mov.w @r1+,r5               ; v
    lds r3,fpul
    mov.w @r1+,r13              ; the second vertex
    mov #16,r0
    fmov.s @(r0,r15),fr4        ; the scale
    float fpul,fr13
    lds r5,fpul
    mov.w @r1+,r3
    float fpul,fr14
    mov.w @r1+,r5
    lds r3,fpul
    shll2 r13
    fmul fr4,fr13               ; the first's u, v scaled
    shll2 r13
    float fpul,fr3
    shll2 r13
    lds r5,fpul
    add r2,r13
    fmul fr4,fr14
    pref @r13
    float fpul,fr2
    fmul fr4,fr3                ; the second's
    mov #24,r0
    fmul fr4,fr2
    mov.l r1,@(4,r15)
    add #-2,r12
    fmov.s fr3,@(r0,r15)
    mov #28,r0
    fmov.s fr2,@(r0,r15)
    mov #0,r8
a_loop:                         ; the newest vertex: its record, the triangle's facing
    mov.l @(4,r15),r1
    mov.l @(20,r15),r2
    mov.w @r1+,r11
    mov.w @r1+,r3               ; u
    shll2 r11
    mov.w @r1+,r5               ; v
    shll2 r11
    lds r3,fpul
    shll2 r11
    mov.l @(48,r15),r0          ; the padding
    add r2,r11
    pref @r11
    add r0,r1
    mov #16,r0
    fmov.s @(r0,r15),fr2        ; the scale
    float fpul,fr3
    mov #4,r0
    lds r5,fpul
    fmov.s @(r0,r13),fr5        ; x1
    fmov.s @(r0,r14),fr6        ; x0
    float fpul,fr1
    mov.l r1,@(4,r15)
    fmov.s @(r0,r11),fr10       ; x2
    mov #8,r0
    fmov fr5,fr8
    fmov.s @(r0,r11),fr7        ; y2
    fsub fr6,fr8                ; x1 - x0
    fmov.s @(r0,r13),fr4        ; y1
    fmov.s @(r0,r14),fr9        ; y0
    fsub fr4,fr7                ; y2 - y1
    add #6,r1
    fmov fr4,fr11
    pref @r1
    fsub fr9,fr11               ; y1 - y0
    mov #32,r0
    fsub fr5,fr10               ; x2 - x1
    fmov.s @(r0,r15),fr6        ; the sign
    fmul fr7,fr8
    fmul fr10,fr11
    fmul fr2,fr3                ; u, v scaled
    fmul fr2,fr1
    fsub fr11,fr8               ; the cross product
    mov #40,r0
    fmul fr6,fr8                ; times the sign
    fmov.s fr3,@(r0,r15)
    fneg fr6
    mov #36,r0
    fldi0 fr9
    fmov.s fr1,@(r0,r15)
    mov #32,r0
    fcmp/gt fr8,fr9
    fmov.s fr6,@(r0,r15)        ; the next triangle's sign
    mov #-1,r2
    negc r2,r7                  ; the facing: 1 unless 0 > the product
    tst r8,r8
    bt/s a_first
    mov.l r7,@(12,r15)
a_mid:                          ; the vertex to send (r13)
    mov r13,r3
    add #32,r3
    mov r13,r4
    pref @r3
    add #4,r4
    mov.l @(32,r13),r3          ; its colour mode
    fmov.s @r4+,fr14
    tst r3,r3
    fmov.s @r4+,fr13
    bf/s a_mid_rare
    fmov.s @r4,fr15
    mov.l @(a_lv,pc),r3
    mov r13,r5
    mov r13,r6
    add #16,r5
    add #36,r6
    mov r15,r4
    jsr @r3
    add #60,r4
    mov.l @(a_rm0,pc),r2        ; the game's return address where lightvtx saved its own
    mov r15,r1
    mov.l r2,@-r1
    mov.l @(a_pk,pc),r2
    mov r15,r4
    jsr @r2
    add #60,r4
    mov.l @(a_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(8,r15),r4
a_mid_send:                     ; r14, r0 the colours
    mov.l @r15,r1
    mov r15,r2
    add #32,r1
    add #24,r2
    mov.l r0,@-r1
    fmov.s @r2+,fr4             ; u, v
    mov.l r14,@-r1
    fmov.s @r2,fr5
    mov #36,r0
    fmov.s fr5,@-r1
    fmov.s @(r0,r15),fr6        ; the newest's v, u: the next to send
    fmov.s fr4,@-r1
    mov #40,r0
    fmov.s fr15,@-r1
    fmov.s @(r0,r15),fr7
    fmov.s fr13,@-r1
    mov.l @(a_e0,pc),r3
    fmov.s fr14,@-r1
    mov.l r3,@-r1
    pref @r1
    add #32,r1
    mov.l r1,@r15
    fmov.s fr6,@r2
    add #1,r8
    fmov.s fr7,@-r2
    mov r13,r14
    dt r12
    bf/s a_loop
    mov r11,r13
    bra a_last
    nop
a_first:                        ; the strip's first vertex (r14)
    mov r14,r2
    add #32,r2
    mov r14,r5
    pref @r2
    add #4,r5
    fmov.s @r5+,fr12
    mov #56,r0
    fmov.s @r5+,fr3
    mov.l @(32,r14),r3
    fmov.s fr3,@(r0,r15)        ; its y
    tst r3,r3
    bf/s a_first_rare
    fmov.s @r5,fr15
    mov.l @(a_lv,pc),r3
    mov r14,r6
    mov r14,r5
    add #36,r6
    mov r15,r4
    add #16,r5
    jsr @r3
    add #60,r4
    mov.l @(a_rf0,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov.l @(a_pk,pc),r2
    mov r15,r4
    jsr @r2
    add #60,r4
    mov.l @(a_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(8,r15),r4
a_first_send:
    mov.l @r15,r1
    add #32,r1
    mov.l r0,@-r1
    mov #56,r0
    mov.l r14,@-r1
    fmov.s @(r0,r15),fr3
    fmov.s fr14,@-r1
    fmov.s fr13,@-r1
    fmov.s fr15,@-r1
    fmov.s fr3,@-r1
    mov.l @(a_e0,pc),r2
    fmov.s fr12,@-r1
    mov.l r2,@-r1
    pref @r1
    add #32,r1
    mov.l r1,@r15
    mov.l @(12,r15),r7          ; the facing again
    bra a_mid
    mov #1,r8
a_mid_rare:                     ; r3 the mode: 1 the vertex's colours, others lit and added to
    mov r3,r0
    cmp/eq #1,r0
    bf a_mid_add
    mov.l @(48,r13),r14
    bra a_mid_send
    mov.l @(52,r13),r0
a_mid_add:
    mov.l @(a_lv,pc),r3
    mov r13,r5
    mov r13,r6
    add #16,r5
    add #36,r6
    mov r15,r4
    jsr @r3
    add #60,r4
    mov.l @(a_rm2,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov r13,r14
    add #48,r14
    mov.l @(4,r14),r5
    mov r15,r6
    mov.l @(a_add,pc),r2
    add #60,r6
    jsr @r2
    mov.l @r14,r4
    mov.l @(a_pk,pc),r3
    mov r15,r4
    jsr @r3
    add #60,r4
    mov.l @(a_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(8,r15),r4
    bra a_mid_send
    nop
a_first_rare:
    mov r3,r0
    cmp/eq #1,r0
    bf a_first_add
    mov.l @(52,r14),r0
    bra a_first_send
    mov.l @(48,r14),r14
a_first_add:
    mov.l @(a_lv,pc),r3
    mov r14,r6
    mov r14,r5
    add #36,r6
    mov r15,r4
    add #16,r5
    jsr @r3
    add #60,r4
    mov.l @(a_rf2,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov r14,r5
    add #48,r5
    mov.l r5,@(52,r15)
    mov r15,r6
    mov.l @r5,r4
    mov.l @(4,r5),r5
    mov.l @(a_add,pc),r2
    jsr @r2
    add #60,r6
    mov.l @(a_pk,pc),r3
    mov r15,r4
    jsr @r3
    add #60,r4
    mov.l @(a_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(8,r15),r4
    bra a_first_send
    nop
a_last:                         ; the strip's last vertex (r11 = r13)
    mov r11,r3
    add #32,r3
    mov r11,r4
    pref @r3
    add #4,r4
    mov.l @(12,r15),r7          ; the facing
    mov.l @(32,r11),r3
    fmov.s @r4+,fr13
    tst r3,r3
    fmov.s @r4+,fr14
    bf/s a_last_rare
    fmov.s @r4,fr15
    mov.l @(a_lv,pc),r3
    mov r11,r6
    mov r11,r5
    add #36,r6
    mov r15,r4
    add #16,r5
    jsr @r3
    add #60,r4
    mov.l @(a_rl0,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov.l @(a_pk,pc),r2
    mov r15,r4
    jsr @r2
    add #60,r4
    mov.l @(a_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(8,r15),r4
a_last_send:
    mov.l @r15,r1
    mov r15,r2
    add #32,r1
    add #36,r2
    mov.l r0,@-r1
    fmov.s @r2+,fr5             ; v, u
    mov.l r14,@-r1
    fmov.s @r2,fr4
    fmov.s fr5,@-r1
    fmov.s fr4,@-r1
    fmov.s fr15,@-r1
    fmov.s fr14,@-r1
    mov.l @(a_f0,pc),r3
    fmov.s fr13,@-r1
    mov.l r3,@-r1
    pref @r1
    add #32,r1
    mov.l r1,@r15
    add #1,r8
    mov.l @(44,r15),r3
    add r8,r9
    dt r3
    bt/s a_done
    mov.l r3,@(44,r15)
    bra a_strip
    nop
a_done:
    mov.l @(a_ga,pc),r4
    mov.l @r4,r3
    add r9,r3
    mov.l r3,@r4
    mov.l @(a_gb,pc),r4
    mov.l @r4,r2
    add r10,r2
    mov.l r2,@r4
    mov.l @r15,r0
    add #92,r15
""" + POP + """
a_last_rare:
    mov r3,r0
    cmp/eq #1,r0
    bf a_last_add
    mov.l @(48,r11),r14
    bra a_last_send
    mov.l @(52,r11),r0
a_last_add:
    mov.l @(a_lv,pc),r3
    mov r11,r6
    mov r11,r5
    add #36,r6
    mov r15,r4
    add #16,r5
    jsr @r3
    add #60,r4
    mov.l @(a_rl2,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov r11,r14
    add #48,r14
    mov.l @(4,r14),r5
    mov r15,r6
    mov.l @(a_add,pc),r2
    add #60,r6
    jsr @r2
    mov.l @r14,r4
    mov.l @(a_pk,pc),r3
    mov r15,r4
    jsr @r3
    add #60,r4
    mov.l @(a_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(8,r15),r4
    bra a_last_send
    nop
    .align 4
a_3fff:
    .long 0x3FFF
a_lv:
    .long lv
a_pk:
    .long pk
a_add:
    .long add
a_e0:
    .long 0xE0000000
a_f0:
    .long 0xF0000000
a_ga:
    .long 0x8C475BB4
a_gb:
    .long 0x8C475BB0
a_rf0:
    .long 0x8C27F118            ; the game's returns from lightvtx: the first vertex, lit
a_rf2:
    .long 0x8C27F14A            ; lit and added to
a_rm0:
    .long 0x8C27F1EE            ; the others
a_rm2:
    .long 0x8C27F220
a_rl0:
    .long 0x8C27F302            ; the last
a_rl2:
    .long 0x8C27F346
"""

# send_env. The frame (sp+): 0 the store queue, 4 the strip pointer, 8 the strip's vertices sent, 12 sp+48, 16 the
# vertices, 20 the strips left, 24 the padding (bytes), 28 the vertices of the strips before, 32-63 the light's
# colours. In the loop: r8 the newest vertex, r9 the facing, r10 the vertices of all the strips so far, r11 the
# triangles left, r12 the vertex to send, r13 the strip's first vertex's first colour, r14 the vertex before r12;
# fr12 the sign, fr13-fr15 the vertex's y, x, z (the first's x, y, z).
B_SRC = """
b_entry:
""" + PUSH + """
    add #-64,r15
    mov.l r4,@(4,r15)
    mov.l r5,@(16,r15)
    mov.l r7,@r15
    mov r4,r3
    add #6,r3
    pref @r3
    mov r6,r0
    mov #-14,r3
    shld r3,r0
    mov #3,r4
    and r0,r4
    shll r4
    mov.l @(b_3fff,pc),r2
    and r6,r2
    mov.l r2,@(20,r15)
    mov #0,r1
    mov r1,r10
    mov.l r1,@(28,r15)
    mov r15,r1
    add #48,r1
    mov.l r1,@(12,r15)
    mov.l r4,@(24,r15)
b_strip:
    mov.l @(4,r15),r1
    mov.l @(16,r15),r2
    mov.w @r1+,r11              ; the count
    mov.w @r1+,r14              ; the first vertex
    fldi1 fr12
    shll2 r14
    shll2 r14
    shll2 r14
    add r2,r14
    pref @r14
    cmp/pz r11
    bt b_pos
    fneg fr12
    neg r11,r11
b_pos:
    mov.w @r1+,r12              ; the second
    mov #0,r3
    mov.l r3,@(8,r15)
    add r11,r10
    shll2 r12
    add #-2,r11
    shll2 r12
    mov.l r1,@(4,r15)
    shll2 r12
    add r2,r12
    pref @r12
b_loop:
    mov.l @(4,r15),r1
    mov.l @(16,r15),r2
    mov.w @r1+,r8
    mov #4,r0
    fmov.s @(r0,r12),fr4        ; x1
    shll2 r8
    fmov.s @(r0,r14),fr3        ; x0
    shll2 r8
    fmov fr4,fr2
    shll2 r8
    fsub fr3,fr2                ; x1 - x0
    add r2,r8
    pref @r8
    mov #8,r0
    fmov.s @(r0,r8),fr6         ; y2
    fmov.s @(r0,r12),fr5        ; y1
    fmov.s @(r0,r14),fr3        ; y0
    fsub fr5,fr6                ; y2 - y1
    mov #4,r0
    fmov fr5,fr1
    fmov.s @(r0,r8),fr7         ; x2
    fsub fr3,fr1                ; y1 - y0
    mov.l @(24,r15),r0          ; the padding
    fsub fr4,fr7                ; x2 - x1
    add r0,r1
    fmul fr6,fr2
    mov.l r1,@(4,r15)
    fmul fr7,fr1
    add #6,r1
    fldi0 fr3
    pref @r1
    fsub fr1,fr2
    mov.l @(8,r15),r3
    fmov fr2,fr4
    mov #-1,r1
    fmul fr12,fr4               ; times the sign
    fcmp/gt fr4,fr3
    negc r1,r9                  ; the facing: 1 unless 0 > the product
    tst r3,r3
    bt b_first
b_mid:                          ; the vertex to send (r12)
    mov r12,r3
    add #32,r3
    mov r12,r4
    pref @r3
    add #4,r4
    mov r12,r5
    fmov.s @r4+,fr14
    mov r12,r6
    mov.l @(b_lv,pc),r3
    add #16,r5
    fmov.s @r4+,fr13
    add #36,r6
    mov r9,r7
    fmov.s @r4,fr15
    mov r15,r4
    jsr @r3
    add #32,r4
    mov.l @(b_rm,pc),r2         ; the game's return address where lightvtx saved its own
    mov r15,r1
    mov.l r2,@-r1
    mov.l @(b_pk,pc),r2
    mov r15,r4
    jsr @r2
    add #32,r4
    mov.l @(b_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(12,r15),r4
    mov r0,r4
    mova @(b_half,pc),r0
    mov r12,r1
    fmov.s @r0,fr4
    add #36,r1
    fmov.s @r1+,fr3             ; nx
    fmov fr4,fr0
    fmov.s @r1,fr2              ; ny
    fmac fr0,fr3,fr4            ; u = 0.5 nx + 0.5
    fmov fr0,fr3
    mov.l @r15,r1
    fmac fr0,fr2,fr3            ; v
    add #32,r1
    mov.l r4,@-r1
    mov.l r14,@-r1
    mov.l @(8,r15),r2
    mov.l @(b_e0,pc),r0
    add #-8,r1
    add #1,r2
    mov.l r2,@(8,r15)
    fmov.s fr15,@-r1
    fmov.s fr13,@-r1
    fmov.s fr14,@-r1
    mov.l r0,@-r1
    mov #16,r0
    fmov.s fr4,@(r0,r1)
    mov #20,r0
    fmov.s fr3,@(r0,r1)
    pref @r1
    add #32,r1
    mov.l r1,@r15
    dt r11
    mov r12,r14
    fneg fr12
    bf/s b_loop
    mov r8,r12
    bra b_last
    nop
b_first:                        ; the strip's first vertex (r14)
    mov r14,r3
    add #32,r3
    mov r14,r4
    pref @r3
    add #4,r4
    mov r14,r5
    fmov.s @r4+,fr13
    mov r14,r6
    mov.l @(b_lv,pc),r3
    add #16,r5
    fmov.s @r4+,fr14
    add #36,r6
    mov r9,r7
    fmov.s @r4,fr15
    mov r15,r4
    jsr @r3
    add #32,r4
    mov.l @(b_rf,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov.l @(b_pk,pc),r2
    mov r15,r4
    jsr @r2
    add #32,r4
    mov.l @(b_pk,pc),r3
    mov r0,r13
    jsr @r3
    mov.l @(12,r15),r4
    mov r0,r4
    mova @(b_half,pc),r0
    mov r14,r1
    fmov.s @r0,fr5
    add #36,r1
    fmov.s @r1+,fr3
    fmov fr5,fr0
    fmov.s @r1,fr2
    fmac fr0,fr3,fr5            ; u
    fmov fr0,fr3
    mov.l @r15,r1
    fmac fr0,fr2,fr3            ; v
    add #32,r1
    mov.l r4,@-r1
    mov.l r13,@-r1
    mov.l @(b_e0,pc),r0
    add #-8,r1
    fmov.s fr15,@-r1
    fmov.s fr14,@-r1
    fmov.s fr13,@-r1
    mov.l r0,@-r1
    mov #16,r0
    fmov.s fr5,@(r0,r1)
    mov #20,r0
    fmov.s fr3,@(r0,r1)
    pref @r1
    add #32,r1
    mov.l r1,@r15
    mov #1,r3
    bra b_mid
    mov.l r3,@(8,r15)
b_last:                         ; the strip's last vertex (r8 = r12)
    mov r8,r3
    add #32,r3
    mov r8,r4
    pref @r3
    add #4,r4
    mov r8,r5
    fmov.s @r4+,fr14
    mov r8,r6
    mov.l @(b_lv,pc),r3
    add #16,r5
    fmov.s @r4+,fr13
    add #36,r6
    mov r9,r7
    fmov.s @r4,fr15
    mov r15,r4
    jsr @r3
    add #32,r4
    mov.l @(b_rl,pc),r2
    mov r15,r1
    mov.l r2,@-r1
    mov.l @(b_pk,pc),r2
    mov r15,r4
    jsr @r2
    add #32,r4
    mov.l @(b_pk,pc),r3
    mov r0,r14
    jsr @r3
    mov.l @(12,r15),r4
    mov r0,r4
    mova @(b_half,pc),r0
    mov r8,r1
    fmov.s @r0,fr5
    add #36,r1
    fmov.s @r1+,fr3
    fmov fr5,fr0
    fmov.s @r1,fr2
    fmac fr0,fr3,fr5            ; u
    fmov fr0,fr3
    mov.l @r15,r1
    fmac fr0,fr2,fr3            ; v
    add #32,r1
    mov.l r4,@-r1
    mov.l r14,@-r1
    mov.l @(b_f0,pc),r0
    add #-8,r1
    fmov.s fr15,@-r1
    fmov.s fr13,@-r1
    fmov.s fr14,@-r1
    mov.l r0,@-r1
    mov #16,r0
    fmov.s fr5,@(r0,r1)
    mov #20,r0
    fmov.s fr3,@(r0,r1)
    pref @r1
    add #32,r1
    mov.l r1,@r15
    mov.l @(8,r15),r3
    mov.l @(28,r15),r1
    add #1,r3
    add r3,r1
    mov.l r1,@(28,r15)
    mov.l @(20,r15),r3
    dt r3
    bf/s b_strip_far
    mov.l r3,@(20,r15)
    mov.l @(b_ga,pc),r4
    mov.l @(28,r15),r3
    mov.l @r4,r2
    add r3,r2
    mov.l r2,@r4
    mov.l @(b_gb,pc),r4
    mov.l @r4,r3
    add r10,r3
    mov.l r3,@r4
    mov.l @r15,r0
    add #64,r15
""" + POP + """
b_strip_far:
    bra b_strip
    nop
    .align 4
b_3fff:
    .long 0x3FFF
b_half:
    .long 0x3F000000
b_lv:
    .long lv
b_pk:
    .long pk
b_e0:
    .long 0xE0000000
b_f0:
    .long 0xF0000000
b_ga:
    .long 0x8C475BB4
b_gb:
    .long 0x8C475BB0
b_rf:
    .long 0x8C2712E4            ; the game's returns from lightvtx: the first vertex
b_rm:
    .long 0x8C271384            ; the others
b_rl:
    .long 0x8C271444            ; the last
"""

SOURCES = ((A_SRC, A_AT, A_END, 'a_entry', 'send_uv'), (B_SRC, B_AT, B_END, 'b_entry', 'send_env'))


def _place(src, at, end, entry, name):
    w, labels = sh4asm.assemble_labels(src, at, KNOWN)
    if at + 2 * len(w) > end:
        raise ValueError('%s: %d bytes, %d room' % (name, 2 * len(w), end - at))
    if labels[entry] != at:
        raise ValueError('%s starts at %08X, not %08X' % (name, labels[entry], at))
    return w, labels


def patches():
    """[(RAM address, words)]: the two senders, each over its whole place (the rest nops)"""
    out = []
    for src, at, end, entry, name in SOURCES:
        w, _ = _place(src, at, end, entry, name)
        w += [0x0009] * ((end - at) // 2 - len(w))
        out.append((at, w))
    return out


def labels():
    """every source's labels and their addresses"""
    d = {}
    for src, at, end, entry, name in SOURCES:
        d.update({k: v for k, v in sh4asm.assemble_labels(src, at, KNOWN)[1].items() if k not in KNOWN})
    return d


if __name__ == '__main__':
    for src, at, end, entry, name in SOURCES:
        w, _ = _place(src, at, end, entry, name)
        print('%s %08X: %d of %d bytes' % (name, at, 2 * len(w), end - at))

#!/usr/bin/env python3
"""kov_light.py (2026-12-22): Knights of Valour's vertex lighting and colour packing, rewritten for speed, as a
cartridge patch (mkmra.py CART_PATCHES['kov7sprt']).

Why: in the IGS logo the game lights about 2,150 vertices a field, and on the core's SH-4 that took about 616 clocks a
vertex, two thirds of the CPU time: the logo steps every 2 fields when it can, so it took 3 fields a step and ran at
two thirds of its speed (the sounds and the music come late); the rewrite takes about 429 (the core's CPU model run on
a Flycast trace of 3,618 of the logo's vertices: 180 the light, 143 lightvtx, 106 pack). The time went on the FPU
waiting: a FIPR's result read at once, compares and their branches back to back, stores right after the arithmetic, a
call to the power routine, a loop that calls a handler for each light, and pack's eight compares and branches, one
after another.

The game's routines (cartridge program at 0x8C010000):
  0x8C22C23C lightvtx(r4 out, r5 position, r6 normal, r7 flip): out is 8 floats (0-3: the colour, a r g b; 4-7: the
    highlight colour); it sets the globals 0x8C4670CC/D0/D4 (out, position, normal), clears out[5-7], puts the
    ambient colour (0x8C4671DC) or zeros in out[1-3] and 0 in out[0], negates the normal onto its stack if r7 says
    so, then for each light i from [0x8C4B2F80] - 1 down to 0 whose word at 0x8C467158 + 4i is zero calls the
    handler at 0x8C2D8F70 + 4i (r4 the light from 0x8C4670D8 + 4i, r3 its address, r6 0, r7 the handler's address,
    r5 the position), then adds [0x8C4B2E30] to out[0] and, if [0x8C475BE8] is set, fades out[0] with the depth.
    The loop was its own routine at 0x8C22C1DC (it kept r8-r11 and its return address on the stack), called only
    from here; this patch puts it inside.
  0x8C22BEB4 the directional light's handler: d = -(normal . the light's direction at +0x9C) (FIPR); if d > 0:
    out[1-3] += d times the colour at +0x108 (FMAC), and unless [0x8C2D8F68] is set, p = (d d) to the power coded
    by the word at +0x88 (the routine at 0x8C22BE44; code 11 is ((x^8 x^8) x^8)), and out[0], out[5-7] += p times
    the colour at +0x114.
  0x8C2B1970 pack(r4 4 floats) -> r0: each float clamped to [0, 1] (compares: NaN and -0 are kept), times 255.0 (the
    word at 0x8C2B1B70), truncated, a << 24 | r << 16 | g << 8 | b.

The rewrite keeps the same results bit for bit: the same FPU operations on the same operands in the same roles (FIPR's
vectors, FMAC's multiplier, the multiplication orders), the same memory written (the stack below too, word for word:
the caller reads old stack words, the highlight colour's a, out[4], is never written), the same handler calls with
the same registers. The loop does the directional light in line: the light table's entry 0x8C22BEB4 is set only by
the lights' setup (0x8C22C618) and the table read only by this loop, so the place keeps just an empty routine there
and the light's code (code 11 in line, the power routine called for the others). Pack multiplies and truncates first
and keeps that when all four bytes come out 0-255 (then the clamps would change nothing: the truncation of 255.0 times
a float above 1.0 is 255, of one below 0 is 0), and else clamps all four as the game does. The registers: lightvtx
uses r0-r3, r6, r7 and fr0-fr9 as the game's (with its handler and the power routine), and fr10, fr11 too: the
caller's to save, and none of its 298 calls reads one after the call before writing it (work/exp/kov/fpscan.py); pack
uses r0, r4-r7, fr2, fr4-fr9 and fpul (the game's: r0, r4-r7, fr2-fr9, fpul). They fit in the game's routines' places
(the dead stubs at 0x8C22BEB0, 0x8C22BF64, 0x8C22C238 and 0x8C22C334 used as well).
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh4asm  # noqa: E402

H_AT, H_ENTRY, H_END = 0x8C22BEAE, 0x8C22BEB4, 0x8C22BF68      # the handler's place (0x8C22BF68 is another's)
L_AT, L_ENTRY, L_END = 0x8C22C1DC, 0x8C22C23C, 0x8C22C338      # the light loop's and lightvtx's
P_AT, P_END = 0x8C2B1970, 0x8C2B19F2                            # pack's
KNOWN = {'pow': 0x8C22BE44, 'pk_s': 0x8C2B1B70}

# The directional light, in line in lightvtx's loop (the handler table's entry 0x8C22BEB4, which the loop recognises;
# only the loop calls the table's entries): r4 the light; the loop's r8 = i and r9-r11 its tables, r5 kept. The FIPR
# takes fr4-fr6 the normal and fr8-fr10 the direction (fr7, fr11 zero; d in fr11); while it runs, the colour (fr1-fr3)
# and the exponent are fetched; then out[1-3] in fr4-fr6, d in fr0, its squares in fr11 between the FMACs (x = d d
# kept in fpul for the power routine, so code 11's power is worked out before the code is tested); the highlight
# colour in fr7-fr10, out[0] and out[5-7] in fr1-fr4; out in r7.
H_SRC = """
h_next:                         ; a dark light, or no highlights: the next
    bra l_top
    nop
    nop
    .org 0x8C22BEB4
h_stub:
    rts                         ; the table's entry: an empty routine, in case anything else ever calls it (nothing
    nop                         ; does)
l_h:
    mov.l @(h_g,pc),r1
    mov.w @(h_9c,pc),r2
    mov.l @(8,r1),r3            ; the normal
    add r4,r2                   ; the direction (+0x9C)
    fldi0 fr7
    fmov.s @r2+,fr8
    fldi0 fr11
    fmov.s @r3+,fr4
    fmov.s @r2+,fr9
    fmov.s @r3+,fr5
    fmov.s @r2,fr10
    fmov.s @r3,fr6
    mov.l @r1,r7                ; out
    add #100,r2                 ; the colour (+0x108)
    fipr fv4,fv8                ; fr11 = normal . direction
    mov.w @(h_88,pc),r0
    fmov.s @r2+,fr1
    mov.l @(r0,r4),r0           ; the exponent's code
    fmov.s @r2+,fr2
    mov.l @(h_flag,pc),r3
    fmov.s @r2+,fr3
    add #4,r7
    mov.l @r3,r3                ; no highlights?
    fcmp/gt fr11,fr7            ; 0 > the product: d > 0 (the same T, for zeros and NaNs too)
    fneg fr11                   ; d
    fmov.s @r7+,fr4             ; out[1-3]
    fmov.s @r7+,fr5
    bf/s h_next
    fmov.s @r7+,fr6
    fmov fr11,fr0
    fmac fr0,fr3,fr6            ; out[3] += d c3
    fmov.s @r2+,fr7             ; the highlight colour (+0x114)
    fmov.s @r2+,fr8
    tst r3,r3
    fmul fr11,fr11              ; x = d d
    fmov.s @r2+,fr9
    fmac fr0,fr2,fr5            ; out[2] += d c2
    fmov.s fr6,@-r7
    fmov.s @r2,fr10
    flds fr11,fpul              ; x, for the power routine
    fmul fr11,fr11              ; x^2
    fmac fr0,fr1,fr4            ; out[1] += d c1
    mov.l @(h_pr,pc),r2         ; (an FP store waits while the FPU works: other work first)
    mov r7,r6
    add #8,r6                   ; out + 20 (r7 = out + 12)
    fmov.s fr5,@-r7
    fmul fr11,fr11              ; x^4
    fmul fr11,fr11              ; x^8
    bf/s h_next
    fmov.s fr4,@-r7             ; (r7 = out + 4)
    fmov fr11,fr0
    mov.l r2,@-r15              ; as the game's handler: its return address and the light under the stack
    fmul fr11,fr0               ; x^8 x^8
    fmul fr11,fr0               ; the power, for code 11
    mov.l r4,@-r15
    fmov.s @r6+,fr2             ; out[5-7]
    cmp/eq #11,r0
    fmov.s @r6+,fr3
    add #-4,r7                  ; out
    fmov.s @r6,fr4
    bf/s h_slow
    fmov.s @r7,fr1              ; out[0]
h_join:                         ; fr0 the power; r7 out, r6 out + 28
    fmac fr0,fr10,fr4           ; out[7] += p s3
    fmac fr0,fr9,fr3
    fmov.s fr4,@r6
    fmac fr0,fr8,fr2
    fmov.s fr3,@-r6
    fmac fr0,fr7,fr1            ; out[0] += p s0
    add #8,r15
    fmov.s fr2,@-r6
    bra l_top
    fmov.s fr1,@r7
h_slow:                         ; another power: the game's routine (r4 the code, fr4 x; it spoils r0, r1, r4, fr0, fr4)
    mov r0,r4
    bsr pow
    fsts fpul,fr4
    bra h_join
    fmov.s @r6,fr4              ; out[7] again
    .align 4
h_g:
    .long 0x8C4670CC
h_flag:
    .long 0x8C2D8F68
h_pr:
    .long 0x8C22C214
h_9c:
    .word 0x009C
h_88:
    .word 0x0088
"""

# lightvtx and its light loop. Before the entry: the end (the caller's r8-r11 back, out[0] += the constant, the
# fog's switch), the loop with the call of the other handlers where the game's was; after it the start (and the
# stack words of the game's loop: the caller's r8-r11 and the loop's return address) and the fog.
L_SRC = """
l_done:                         ; the lights done: out[0] += the constant, the caller's r8-r11 back, the fog
    mov.l @(l_g,pc),r1
    mov.l @(l_k,pc),r3
    mov.l @r1,r2                ; out
    fmov.s @r3,fr1
    mov.l @(l_fogb,pc),r3
    fmov.s @r2,fr2
    mov.l @r15+,r11
    fadd fr2,fr1
    mov.l @r15+,r10
    mov.l @(16,r3),r0           ; the fog's switch
    mov.l @r15+,r9
    add #4,r15                  ; (the game's loop's return address)
    mov.l @r15+,r8
    tst r0,r0
    bf/s l_fog
    fmov.s fr1,@r2
l_epi:
    add #12,r15
    lds.l @r15+,pr
    rts
    nop
    .org 0x8C22C208
l_gen:                          ; another handler: r0 = 4i, r2 the handler, r6 0, as the game's loop calls it
    mov r9,r3
    add r0,r3
    mov r11,r7
    add r0,r7
    jsr @r2                     ; at 0x8C22C210 as the game's: the handlers return to 0x8C22C214
    mov.l @r3,r4                ; the light
l_top:                          ; r8 = i + 1 (as the game's: a handler may keep it on its stack); r9-r11 the
    tst r8,r8                   ; pointers', off words' and handlers' tables
    bt l_done
    add #-1,r8
    mov r8,r0
    shll2 r0
    mov.l @(r0,r10),r6          ; the light's off word
    mov.l @(r0,r11),r2          ; the handler
    mov.l @(l_hh,pc),r1
    tst r6,r6
    bf l_top
    cmp/eq r1,r2
    bf l_gen
    bra l_h                     ; the directional light: in line
    mov.l @(r0,r9),r4
    .align 4
l_g:
    .long 0x8C4670CC
l_k:
    .long 0x8C4B2E30
l_fogb:
    .long 0x8C475BD8
    .org 0x8C22C23C
lv:
    sts.l pr,@-r15
    mov.l @(l_g2,pc),r1
    add #-12,r15
    mov.l r4,@r1                ; the globals: out, position, normal
    mov.l r5,@(4,r1)
    mov.l r6,@(8,r1)
    mov.l @(l_flags,pc),r3
    fldi0 fr1
    mov.l @(4,r3),r0            ; no ambient?
    mov r4,r2
    add #32,r2
    fmov.s fr1,@-r2             ; out[7-5]
    fmov.s fr1,@-r2
    fmov.s fr1,@-r2
    tst r0,r0
    bf/s l_noamb
    add #-4,r2
    mov.l @(l_amb,pc),r0
    fmov.s @r0+,fr2
    fmov.s @r0+,fr3
    fmov.s @r0,fr4
    fmov.s fr4,@-r2             ; out[3-1]
    fmov.s fr3,@-r2
    bra l_amb1
    fmov.s fr2,@-r2
l_noamb:
    fmov.s fr1,@-r2
    fmov.s fr1,@-r2
    fmov.s fr1,@-r2
l_amb1:
    tst r7,r7
    bt/s l_lights
    fmov.s fr1,@-r2             ; out[0]
    fmov.s @r6+,fr1             ; the normal negated, on the stack
    mov r15,r0
    fmov.s @r6+,fr2
    add #12,r0
    fmov.s @r6,fr3
    fneg fr1
    fneg fr2
    fneg fr3
    fmov.s fr3,@-r0
    fmov.s fr2,@-r0
    fmov.s fr1,@-r0
    mov.l r15,@(8,r1)
l_lights:                       ; the stack as the game's loop leaves it: r8, its return address, r9-r11
    mov.l r8,@-r15
    mov.l @(l_ret,pc),r0
    mov.l @(l_n,pc),r8
    mov.l r0,@-r15
    mov.l r9,@-r15
    mov.l @r8,r8                ; the light count
    mov.l r10,@-r15
    mov.l @(l_lp,pc),r9
    mov.l r11,@-r15
    mov.l @(l_dis,pc),r10
    bra l_top
    mov.l @(l_tab,pc),r11
l_fog:                          ; r1 the globals, r2 out, r3 the fog's near, far, slope
    mov.l @(4,r1),r0            ; the position
    fmov.s @r3+,fr2
    add #8,r0
    fmov.s @r0,fr1              ; its depth
    fmov.s @r3+,fr3
    fcmp/gt fr2,fr1             ; beyond near?
    fmov.s @r3,fr0
    bf l_epi
    fcmp/gt fr1,fr3             ; before far?
    bt/s l_fogmul
    fmov.s @r2,fr4
    bra l_fogst
    fldi0 fr4
l_fogmul:
    fsub fr2,fr1
    fldi1 fr6
    fneg fr1
    fmac fr0,fr1,fr6
    fmul fr6,fr4
l_fogst:
    bra l_epi
    fmov.s fr4,@r2
    .align 4
l_g2:
    .long 0x8C4670CC
l_flags:
    .long 0x8C2D8F68
l_amb:
    .long 0x8C4671DC
l_n:
    .long 0x8C4B2F80
l_ret:
    .long 0x8C22C2B8
l_lp:
    .long 0x8C4670D8
l_dis:
    .long 0x8C467158
l_tab:
    .long 0x8C2D8F70
l_hh:
    .long 0x8C22BEB4
"""

# pack: straight on, then the integers checked: when every float times 255.0 truncates to 0-255 the clamps change
# nothing (a float above 1.0 gives 255 like 1.0, one below 0 gives 0 like +0; a float in [-0, 1.0] is not clamped);
# else again from the start with the game's clamps, a float at a time.
P_SRC = """
pk:
    mova @(pk_s,pc),r0
    fmov.s @r4+,fr4
    fmov.s @r0,fr8              ; 255.0
    fmov.s @r4+,fr5
    fmul fr8,fr4
    fmov.s @r4+,fr6
    fmul fr8,fr5
    fmov.s @r4,fr7
    ftrc fr4,fpul
    fmul fr8,fr6
    sts fpul,r0                 ; a
    ftrc fr5,fpul
    fmul fr8,fr7
    sts fpul,r5                 ; r
    ftrc fr6,fpul
    mov r0,r6                   ; r6: all four or-ed, to check
    shll8 r0
    sts fpul,r7                 ; g
    ftrc fr7,fpul
    or r5,r6
    or r5,r0
    shll8 r0
    or r7,r6
    or r7,r0
    sts fpul,r7                 ; b
    shll8 r0
    or r7,r6
    shlr8 r6
    tst r6,r6
    bf pk_slow
    rts
    or r7,r0
pk_slow:
    mova @(pk_s,pc),r0
    add #-12,r4
    fldi0 fr9
    fmov.s @r0,fr2
    fldi1 fr8
    mov #4,r5                   ; (r6's bits are all shifted out)
pk_loop:
    fmov.s @r4+,fr4
    fcmp/gt fr4,fr9             ; 0 > x
    bf pk_hi
    fmov fr9,fr4                ; (and then x > 1 is false)
pk_hi:
    fcmp/gt fr8,fr4             ; x > 1
    bf pk_mul
    fmov fr8,fr4
pk_mul:
    fmul fr2,fr4
    shll8 r6
    ftrc fr4,fpul
    dt r5
    sts fpul,r7
    bf/s pk_loop
    or r7,r6
    rts
    mov r6,r0
"""


SOURCES = ((H_SRC, H_AT, H_END, H_ENTRY, 'h_stub', 'handler'), (L_SRC, L_AT, L_END, L_ENTRY, 'lv', 'lightvtx'),
           (P_SRC, P_AT, P_END, P_AT, 'pk', 'pack'))


def _known():
    """the game's routines' and every source's labels (the handler's light and the loop branch into each other)"""
    d = dict(KNOWN)
    for src, at, *_ in SOURCES:
        d.update(sh4asm.labels_of(src, at))
    return d


def _place(src, at, end, entry, name):
    w, labels = sh4asm.assemble_labels(src, at, _known())
    if at + 2 * len(w) > end:
        raise ValueError('%s: %d bytes, %d room' % (name, 2 * len(w), end - at))
    if entry not in labels.values():
        raise ValueError('%s: the entry is not at %08X' % (name, entry))
    return w, labels


def patches():
    """[(RAM address, words)]: the handler, lightvtx with its loop, pack"""
    out = []
    for src, at, end, entry, lab, name in SOURCES:
        w, labels = _place(src, at, end, entry, name)
        if labels[lab] != entry:
            raise ValueError('%s starts at %08X, not %08X' % (name, labels[lab], entry))
        w += [0x0009] * ((end - at) // 2 - len(w))        # the rest of the place: nops
        out.append((at, w))
    return out


def labels():
    """every source's labels and their addresses"""
    d = {}
    for src, at, *_ in SOURCES:
        d.update(sh4asm.labels_of(src, at))
    return d


if __name__ == '__main__':
    for at, w in patches():
        print('%08X: %d bytes' % (at, 2 * len(w)))
    for src, at, end, *_ in SOURCES:
        n = len(sh4asm.assemble(src, at, _known()))
        print('%08X-%08X: %d of %d bytes used' % (at, end, 2 * n, end - at))

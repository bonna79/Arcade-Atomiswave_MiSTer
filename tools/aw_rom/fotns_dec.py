#!/usr/bin/env python3
"""fotns_dec.py (2026-12-22): Fist of the North Star's two texture decompressors, rewritten for speed, as cartridge
patches (mkmra.py CART_PATCHES['fotns']).

Why: the game's intro runs at 30 pictures a second by its own choice (its vblank divider), and every 11 fields or so
it unpacks textures with these routines for 2.3 fields in one go: about one field on the arcade board's 200 MHz SH-4,
more than two on the core's 115.7 MHz one. Those pictures then take three fields or more (144 a loop), the intro runs
4.7 s long, and the title song ends before the title and, from the second attract loop on, starts again (the replay
and the thump the owner heard on the MiSTercade, 2026-12-22).

The game's routines (cartridge program at 0x8C010000) keep every variable in memory and read and write it around each
2-bit code. Both are called only through their wrappers (0x8C010B3C for A, 0x8C010DC2 for B; a texture header's bit
4 picks A), which build the state on the stack: r4 the output, r5 its end, r6 the state, 12 words: +0 the 2-bit code
stream, +4 the bits used of its word (0-30), +8 that word shifted, +12 the 4-bit stream, +16, +20 the same for it,
+24 the byte stream, +28 the word (B) or halfword (A) stream, +32 to +44 four palette values b0 to b3 (set at each
call to 0, 1, 0, 2). An item, from a 2-bit code:
  1: a 4-bit code picks b0 or b1 for each of four bytes (B) or nibbles (A);
  0: a 2-bit palette code first (0: b2 = b0, b3 = b1 and two new values; 1: the same and a new b0; 2: b0, b1 swapped
     with b2, b3; 3: as 1, a new b1; the new values bytes from the byte stream (B) or 4-bit codes (A)), then as 1;
  2: a literal from the word (B) or halfword (A) stream;
  3: a 2-bit code: 0 a byte (B) or 4-bit code (A) made four, 1 the last value again with a count byte from the byte
     stream, 2 the value before the last, 3 the last.
B writes each item as a word, a counted one count times (at least once), and stops when the output reaches its end
(it may write past it). A makes each word of two items, the low half first, writes at least one word, and spreads a
count over halves (count - 1 more; whole words of a repeat are written without an end check, as the game does). The
value before the first one is the caller's r14 (B) or r12 (A), as in the game.

The rewrite keeps the same results bit for bit: the output, the state words left behind, r0 = the output's end, the
registers the caller keeps. The 2-bit codes are taken a bit at a time into T, which is also the dispatch; the stream
words, the palette and the last value are kept in registers; a count's repeats are written four words at a time (B).
On the intro's textures it takes 2.7 times fewer of the core's clocks (its pipeline: a taken BT/BF 3, a delayed
branch 2, a load's register used by the next instruction 1 more). Checked (2026-12-22) against the game's own code in
an SH-4 interpreter, on 1,200 random stream sets covering every code and on 2,071 of the intro's textures from the
core's main RAM; in Flycast, the patched game's frames (lists, video memory) byte for byte the original's at five
points of the intro; and in the core's CPU bench (sim/sh4/tb_trace) on a Flycast trace of the patched game's decoding.
Both fit in the originals' places.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh4asm  # noqa: E402

A_AT, A_END = 0x8C010598, 0x8C010B3C        # decoder A (16-bit halves), up to its wrapper
B_AT, B_END = 0x8C010B98, 0x8C010DC2        # decoder B (bytes), up to its wrapper

# r3 the 2-bit stream's word, r7 its codes left + 1 (a `dt` reaches 0 when a new word is due); r8, r9 the same for the
# 4-bit stream (8 a word). A 2-bit code is taken a bit at a time into T (`shlr`), which is also the dispatch. The
# palette backups b2, b3 are kept as the registers keep b0, b1 (b2 made four, b2 ^ b3 made four) and made the game's
# values at the end, which is when anyone reads them.
PROLOGUE = """
    mov.l r14,@-r15
    mov.l r13,@-r15
    mov.l r12,@-r15
    mov.l r11,@-r15
    mov.l r10,@-r15
    mov.l r9,@-r15
    mov.l r8,@-r15
    mov #0,r0
    mov.l r0,@(40,r6)
    mov.l @(4,r6),r0
    neg r0,r0
    and #31,r0
    shlr r0
    add #1,r0
    mov r0,r7
    mov.l @(8,r6),r3
    mov.l @(16,r6),r0
    neg r0,r0
    and #31,r0
    shlr2 r0
    add #1,r0
    mov r0,r9
    mov.l @(20,r6),r8
"""
EPILOGUE_STATE = """
    mov.l r3,@(8,r6)
    mov r7,r0
    add #-1,r0
    shll r0
    neg r0,r0
    and #31,r0
    mov.l r0,@(4,r6)
    mov.l r8,@(20,r6)
    mov r9,r0
    add #-1,r0
    shll2 r0
    neg r0,r0
    and #31,r0
    mov.l r0,@(16,r6)
"""
POP_RTS = """
    mov r4,r0
    mov.l @r15+,r8
    mov.l @r15+,r9
    mov.l @r15+,r10
    mov.l @r15+,r11
    mov.l @r15+,r12
    mov.l @r15+,r13
    rts
    mov.l @r15+,r14
"""


def pal_out(b0, d, cut):
    """the four palette values back as the game keeps them: from b0 made four, (b0 ^ b1) made four and the backups;
    cut the instruction keeping one value of r0"""
    return """
    mov {b0},r0
    {cut}
    mov.l r0,@(32,r6)
    mov {b0},r0
    xor {d},r0
    {cut}
    mov.l r0,@(36,r6)
    mov.l @(40,r6),r1
    mov.l @(44,r6),r0
    xor r1,r0
    {cut}
    mov.l r0,@(44,r6)
    mov r1,r0
    {cut}
    mov.l r0,@(40,r6)
""".format(b0=b0, d=d, cut=cut)


def stub2(L, back):
    """a new word for the 2-bit stream, out of line: `dt r7` then `bt L` reach it, and it goes back to back"""
    return """
{L}:
    mov.l @r6,r1
    mov.l @r1+,r3
    mov.l r1,@r6
    bra {back}
    mov #16,r7
""".format(L=L, back=back)


def stub4(L, back):
    return """
{L}:
    mov.l @(12,r6),r1
    mov.l @r1+,r8
    mov.l r1,@(12,r6)
    bra {back}
    mov #8,r9
""".format(L=L, back=back)


def get4(L):
    """a 4-bit code into r0, all in line (r1 clobbered)"""
    return """
    dt r9
    bf {L}
    mov.l @(12,r6),r1
    mov.l @r1+,r8
    mov.l r1,@(12,r6)
    mov #8,r9
{L}:
    mov r8,r0
    and #15,r0
    shlr2 r8
    shlr2 r8
""".format(L=L)


def byte(r):
    """the byte stream's next byte into r (r1 clobbered)"""
    return """
    mov.l @(24,r6),r1
    mov.b @r1+,{r}
    mov.l r1,@(24,r6)
    extu.b {r},{r}
""".format(r=r)


def four8(r, t):
    """a byte in r made four (r * 0x01010101), t clobbered"""
    return """
    swap.b {r},{t}
    or {t},{r}
    swap.w {r},{t}
    or {t},{r}
""".format(r=r, t=t)


def four4(r, x):
    """the nibble in x made four into r (x * 0x1111); x clobbered"""
    return """
    mov {x},{r}
    shll2 {r}
    shll2 {r}
    or {x},{r}
    swap.b {r},{x}
    or {x},{r}
""".format(r=r, x=x)


def masks(width):
    """the 16 masks of a 4-bit code: field k all ones where bit k is set"""
    one = (1 << width) - 1
    return ''.join('    .long 0x%08X\n' % sum(one << (width * k) for k in range(4) if i >> k & 1) for i in range(16))


# ---------------------------------------------------------------------------------------------------------- decoder B
# r2 the value, r4 the output, r5 its end, r6 the state, r10 b0 made four, r11 the last value, r12 (b0 ^ b1) made four,
# r13 the mask table, r14 the word stream; @r15 the value before the last. A 1-item: b0x ^ (d & mask[code]).
DEC_B = PROLOGUE + """
    add #-4,r15
    mov.l r14,@r15
    mov.l @(b_one,pc),r12
    mov r12,r0
    add r0,r0
    mov.l r0,@(44,r6)
    mov #0,r10
    mov #0,r11
    mova @(b_mask,pc),r0
    mov r0,r13
    mov.l @(28,r6),r14
    bra b_check
    nop
b_top:
    bt b_rl2
b_b2:
    shlr r3
    bt/s b_odd
    shlr r3
    bf b_c0
    mov.l @r14+,r2
b_tail:
    mov.l r11,@r15
    mov r2,r11
    mov.l r2,@r4
    add #4,r4
b_check:
    cmp/hs r5,r4
    bf/s b_top
    dt r7
    add #1,r7
    mov.l r14,@(28,r6)
""" + EPILOGUE_STATE + pal_out('r10', 'r12', 'extu.b r0,r0') + """
    add #4,r15
""" + POP_RTS + stub2('b_rl2', 'b_b2') + """
b_odd:
    bt b_c3
b_nib:
    dt r9
    bt b_rl4
b_b4:
    mov r8,r0
    and #15,r0
    shll2 r0
    mov.l @(r0,r13),r2
    shlr2 r8
    shlr2 r8
    and r12,r2
    bra b_tail
    xor r10,r2
""" + stub4('b_rl4', 'b_b4') + """
b_c3:
    dt r7
    bt b_rl23
b_g3:
    shlr r3
    bt/s b_c3o
    shlr r3
    bt b_prev2
""" + byte('r2') + four8('r2', 'r0') + """
    bra b_tail
    nop
b_prev2:
    bra b_tail
    mov.l @r15,r2
b_c3o:
    bt/s b_tail
    mov r11,r2
""" + byte('r0') + """
    mov.l r11,@r15
    cmp/pl r0
    bt b_r1
    mov #1,r0
b_r1:
    mov r0,r1
    shlr2 r1
    and #3,r0
    tst r0,r0
    bt b_r4
b_r1l:
    mov.l r11,@r4
    dt r0
    bf/s b_r1l
    add #4,r4
b_r4:
    tst r1,r1
    bt b_rx
b_r4l:
    mov.l r11,@r4
    mov.l r11,@(4,r4)
    mov.l r11,@(8,r4)
    mov.l r11,@(12,r4)
    dt r1
    bf/s b_r4l
    add #16,r4
b_rx:
    bra b_check
    nop
""" + stub2('b_rl23', 'b_g3') + """
b_c0:
    dt r7
    bt b_rl20
b_g0:
    shlr r3
    bt/s b_c0o
    shlr r3
    bf b_p0
    mov.l @(40,r6),r0
    mov.l @(44,r6),r1
    mov.l r10,@(40,r6)
    mov.l r12,@(44,r6)
    mov r0,r10
    bra b_nib
    mov r1,r12
b_p0:
    mov.l r10,@(40,r6)
    mov.l r12,@(44,r6)
    mov.l @(24,r6),r1
    mov.b @r1+,r10
    mov.b @r1+,r12
    mov.l r1,@(24,r6)
    extu.b r10,r10
    extu.b r12,r12
    xor r10,r12
""" + four8('r10', 'r0') + four8('r12', 'r0') + """
    bra b_nib
    nop
b_c0o:
    mov.l r10,@(40,r6)
    bf/s b_p1
    mov.l r12,@(44,r6)
""" + byte('r0') + four8('r0', 'r1') + """
    xor r10,r0
    bra b_nib
    mov r0,r12
b_p1:
    mov r10,r2
    xor r12,r2
""" + byte('r0') + four8('r0', 'r1') + """
    mov r0,r10
    xor r2,r0
    bra b_nib
    mov r0,r12
""" + stub2('b_rl20', 'b_g0') + """
    .align 4
b_one:
    .long 0x01010101
b_mask:
""" + masks(8)


# ---------------------------------------------------------------------------------------------------------- decoder A
# r2 the value, r4 the output, r5 its end, r6 the state, r10 the last value, r11 the mask table, r12 the value before
# the last, r13 b0 made four, r14 (b0 ^ b1) made four. After a word's second item r12 is its first (the low half).
def a_hot(S):
    """an item's 1-code path (odd codes fall through, then 3 goes off), its value left in r2 and r10"""
    return """
    bt a_rl2{S}
a_b2{S}:
    shlr r3
    bf/s a_even{S}
    shlr r3
    bt a_c3{S}
a_nib{S}:
    dt r9
    bt a_rl4{S}
a_b4{S}:
    mov r8,r0
    and #15,r0
    shll2 r0
    mov.l @(r0,r11),r2
    shlr2 r8
    shlr2 r8
    and r14,r2
    xor r13,r2
a_tail{S}:
    mov r10,r12
    mov r2,r10
""".replace('{S}', S)


def a_near(S):
    """an item's code 2 and the new words, near its 1-code path"""
    return ("""
a_even{S}:
    bf a_c0{S}
    mov.l @(28,r6),r1
    mov.w @r1+,r2
    mov.l r1,@(28,r6)
    bra a_tail{S}
    extu.w r2,r2
""" + stub2('a_rl2{S}', 'a_b2{S}') + stub4('a_rl4{S}', 'a_b4{S}')).replace('{S}', S)


def a_c3(S, rep, far=False):
    """an item's code 3; rep its count's end (r0 the count, r10 and r12 set); far: back to the tail by `bra`"""
    if far:
        d2 = """
    bf a_fill{S}
    bra a_tail{S}
    mov r12,r2
a_fill{S}:
"""
        d3 = """
a_c3o{S}:
    bf a_cnt{S}
    bra a_tail{S}
    mov r10,r2
a_cnt{S}:
"""
    else:
        d2 = """
    bt/s a_tail{S}
    mov r12,r2
"""
        d3 = """
a_c3o{S}:
    bt/s a_tail{S}
    mov r10,r2
"""
    return ("""
a_c3{S}:
    dt r7
    bt a_rl3{S}
a_g3{S}:
    shlr r3
    bt/s a_c3o{S}
    shlr r3
""" + d2 + get4('a_f1{S}') + four4('r2', 'r0') + """
    bra a_tail{S}
    nop
""" + d3 + byte('r0') + """
    mov r10,r12
""" + rep + stub2('a_rl3{S}', 'a_g3{S}')).replace('{S}', S)


def a_c0(S):
    """an item's code 0: a palette code, then as 1"""
    return ("""
a_c0{S}:
    dt r7
    bt a_rl0{S}
a_g0{S}:
    shlr r3
    bt/s a_c0o{S}
    shlr r3
    bf a_p0{S}
    mov.l @(40,r6),r0
    mov.l @(44,r6),r1
    mov.l r13,@(40,r6)
    mov.l r14,@(44,r6)
    mov r0,r13
    bra a_nib{S}
    mov r1,r14
a_p0{S}:
    mov.l r13,@(40,r6)
    mov.l r14,@(44,r6)
""" + get4('a_f2{S}') + four4('r13', 'r0') + get4('a_f3{S}') + four4('r14', 'r0') + """
    bra a_nib{S}
    xor r13,r14
a_c0o{S}:
    mov.l r13,@(40,r6)
    bf/s a_p1{S}
    mov.l r14,@(44,r6)
""" + get4('a_f4{S}') + four4('r2', 'r0') + """
    xor r13,r2
    bra a_nib{S}
    mov r2,r14
a_p1{S}:
    mov r13,r2
    xor r14,r2
""" + get4('a_f5{S}') + four4('r13', 'r0') + """
    xor r13,r2
    bra a_nib{S}
    mov r2,r14
""" + stub2('a_rl0{S}', 'a_g0{S}')).replace('{S}', S)


# a count item, after its value (the last one) is taken and r12 set: r0 the count (halves, this one included)
A_REP_LOW = """
    mov #1,r1
    cmp/hi r1,r0
    bf a_hi
    mov r10,r2
    shll16 r2
    or r10,r2
    mov.l r2,@r4
    add #4,r4
    add #-2,r0
    cmp/hs r5,r4
    bf a_reml
    bra a_exit
    nop
a_reml:
    bra a_rem
    nop
"""                                         # one more half fills this word, which is then checked
A_REP_HIGH = """
    mov r10,r2
    shll16 r2
    or r12,r2
    mov.l r2,@r4
    add #4,r4
    add #-1,r0
    cmp/hs r5,r4
    bf a_remh
    bra a_exit
    nop
a_remh:
    bra a_rem
    nop
"""
# the rest of a count at a word's start (r0 halves, may be none or less): whole words without a check, then an odd
# half as the next word's low one, or a check
A_REM = """
a_rem:
    cmp/pl r0
    bt a_rem1
    bra a_check
    nop
a_rem1:
    mov r10,r1
    shll16 r1
    or r10,r1
    shar r0
    bt a_remodd
a_reme:
    mov.l r1,@r4
    dt r0
    bf/s a_reme
    add #4,r4
    bra a_check
    nop
a_remodd:
    tst r0,r0
    bf a_remo
    bra a_hi
    nop
a_remo:
    mov.l r1,@r4
    dt r0
    bf/s a_remo
    add #4,r4
    bra a_hi
    nop
"""

DEC_A = PROLOGUE + """
    mov #0,r13
    mov #17,r0
    mov r0,r14
    shll8 r14
    or r0,r14
    mov r14,r0
    add r0,r0
    mov.l r0,@(44,r6)
    mov #0,r10
    mova @(a_mask,pc),r0
    mov r0,r11
    bra a_top
    dt r7
""" + a_c0('l') + a_near('l') + """
a_top:
""" + a_hot('l') + """
a_hi:
    dt r7
""" + a_hot('h') + """
    shll16 r2
    or r12,r2
    mov.l r2,@r4
    add #4,r4
a_check:
    cmp/hs r5,r4
    bf/s a_top
    dt r7
    add #1,r7
a_exit:
""" + EPILOGUE_STATE + pal_out('r13', 'r14', 'and #15,r0') + POP_RTS + a_c3('l', A_REP_LOW) + a_near('h') + a_c3('h', A_REP_HIGH, far=True) + A_REM + """
    .align 4
a_mask:
""" + masks(4) + a_c0('h')


def patches():
    """[(RAM address, words)]: the two decoders in the originals' places"""
    a = sh4asm.assemble(DEC_A, A_AT)
    b = sh4asm.assemble(DEC_B, B_AT)
    if A_AT + 2 * len(a) > A_END or B_AT + 2 * len(b) > B_END:
        raise ValueError('a decoder does not fit: A %d of %d bytes, B %d of %d' % (2 * len(a), A_END - A_AT,
                                                                                    2 * len(b), B_END - B_AT))
    return [(A_AT, a), (B_AT, b)]


if __name__ == '__main__':
    for at, w in patches():
        print('%08X: %d bytes' % (at, 2 * len(w)))

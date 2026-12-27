#!/usr/bin/env python3
"""sh4dis.py <ram.bin> <base> <from> <to>: disassemble SH-4 code (little endian) from a memory dump whose first byte is
at address <base> (hex), between addresses <from> and <to> (hex); PC-relative loads show the value loaded. The common
integer and control opcodes, and the FPU's (2026-12-22; as FPSCR.SZ = 0 names them: with SZ = 1 an FMOV moves the
pair DRn / XDn, shown as "(pair)")."""
import struct
import sys

d = open(sys.argv[1], 'rb').read()
base, lo, hi = (int(x, 16) for x in sys.argv[2:5])


def rd(a, n):
    o = (a - base) & 0x1FFFFFFF if base & 0x1FFFFFFF == base else a - base
    o = (a & 0x00FFFFFF) if len(d) == 0x1000000 else a - base
    return int.from_bytes(d[o:o + n], 'little') if 0 <= o < len(d) - n + 1 else None


def dis(a, w):
    n, m, i8, d4 = (w >> 8) & 15, (w >> 4) & 15, w & 0xFF, w & 15
    s8 = i8 - 256 if i8 & 0x80 else i8
    top = w >> 12
    if w == 0x0009: return 'NOP'
    if w == 0x000B: return 'RTS'
    if w == 0x0008: return 'CLRT'
    if w == 0x0018: return 'SETT'
    if w == 0x002B: return 'RTE'
    if top == 0xE: return 'MOV #%d,R%d' % (s8, n)
    if top == 0x9:
        t = (a & ~0) + 4 + i8 * 2
        return 'MOV.W @(%X),R%d  ; %04X' % (t, n, rd(t, 2) or 0)
    if top == 0xD:
        t = (a & ~3) + 4 + i8 * 4
        return 'MOV.L @(%X),R%d  ; %08X' % (t, n, rd(t, 4) or 0)
    if top == 0x7: return 'ADD #%d,R%d' % (s8, n)
    if top == 0xA or top == 0xB:
        dd = w & 0xFFF
        dd = dd - 0x1000 if dd & 0x800 else dd
        return '%s %X' % ('BRA' if top == 0xA else 'BSR', a + 4 + dd * 2)
    if top == 0x8:
        sub = (w >> 8) & 15
        t = a + 4 + s8 * 2
        names = {0x9: 'BT', 0xB: 'BF', 0xD: 'BT/S', 0xF: 'BF/S'}
        if sub in names: return '%s %X' % (names[sub], t)
        if sub == 0x8: return 'CMP/EQ #%d,R0' % s8
        if sub == 0x0: return 'MOV.B R0,@(%d,R%d)' % (d4, m)
        if sub == 0x1: return 'MOV.W R0,@(%d,R%d)' % (d4 * 2, m)
        if sub == 0x4: return 'MOV.B @(%d,R%d),R0' % (d4, m)
        if sub == 0x5: return 'MOV.W @(%d,R%d),R0' % (d4 * 2, m)
    if top == 0xC:
        sub = (w >> 8) & 15
        names = {0x8: 'TST', 0x9: 'AND', 0xA: 'XOR', 0xB: 'OR'}
        if sub in names: return '%s #%d,R0' % (names[sub], i8)
        if sub == 0x7: return 'MOVA @(%X),R0' % ((a & ~3) + 4 + i8 * 4)
        if sub == 0x3: return 'TRAPA #%d' % i8
    if top == 0x6:
        ops = ['MOV.B @R%d,R%d', 'MOV.W @R%d,R%d', 'MOV.L @R%d,R%d', 'MOV R%d,R%d', 'MOV.B @R%d+,R%d', 'MOV.W @R%d+,R%d',
               'MOV.L @R%d+,R%d', 'NOT R%d,R%d', 'SWAP.B R%d,R%d', 'SWAP.W R%d,R%d', 'NEGC R%d,R%d', 'NEG R%d,R%d',
               'EXTU.B R%d,R%d', 'EXTU.W R%d,R%d', 'EXTS.B R%d,R%d', 'EXTS.W R%d,R%d']
        return ops[d4] % (m, n)
    if top == 0x2:
        ops = {0: 'MOV.B R%d,@R%d', 1: 'MOV.W R%d,@R%d', 2: 'MOV.L R%d,@R%d', 4: 'MOV.B R%d,@-R%d', 5: 'MOV.W R%d,@-R%d',
               6: 'MOV.L R%d,@-R%d', 8: 'TST R%d,R%d', 9: 'AND R%d,R%d', 0xA: 'XOR R%d,R%d', 0xB: 'OR R%d,R%d'}
        if d4 in ops: return ops[d4] % (m, n)
    if top == 0x3:
        ops = {0: 'CMP/EQ', 2: 'CMP/HS', 3: 'CMP/GE', 6: 'CMP/HI', 7: 'CMP/GT', 8: 'SUB', 0xC: 'ADD'}
        if d4 in ops: return '%s R%d,R%d' % (ops[d4], m, n)
    if top == 0x4:
        lo8 = w & 0xFF
        ops = {0x0B: 'JSR @R%d', 0x2B: 'JMP @R%d', 0x10: 'DT R%d', 0x15: 'CMP/PL R%d', 0x11: 'CMP/PZ R%d', 0x00: 'SHLL R%d',
               0x01: 'SHLR R%d', 0x08: 'SHLL2 R%d', 0x09: 'SHLR2 R%d', 0x18: 'SHLL8 R%d', 0x19: 'SHLR8 R%d',
               0x28: 'SHLL16 R%d', 0x29: 'SHLR16 R%d', 0x22: 'STS.L PR,@-R%d', 0x26: 'LDS.L @R%d+,PR', 0x0E: 'LDC R%d,SR',
               0x1B: 'TAS.B @R%d'}
        if lo8 in ops: return ops[lo8] % n
    if top == 0x5: return 'MOV.L @(%d,R%d),R%d' % (d4 * 4, m, n)
    if top == 0x1: return 'MOV.L R%d,@(%d,R%d)' % (m, d4 * 4, n)
    if top == 0x0:
        if d4 == 0xC: return 'MOV.B @(R0,R%d),R%d' % (m, n)
        if d4 == 0xD: return 'MOV.W @(R0,R%d),R%d' % (m, n)
        if d4 == 0xE: return 'MOV.L @(R0,R%d),R%d' % (m, n)
        if d4 == 0x4: return 'MOV.B R%d,@(R0,R%d)' % (m, n)
        if d4 == 0x6: return 'MOV.L R%d,@(R0,R%d)' % (m, n)
        if w & 0xFF == 0x29: return 'MOVT R%d' % n
        if w & 0xFF == 0x0A: return 'STS MACH,R%d' % n
        if w & 0xFF == 0x1A: return 'STS MACL,R%d' % n
        if w & 0xFF == 0x2A: return 'STS PR,R%d' % n
        if d4 == 0x7: return 'MUL.L R%d,R%d' % (m, n)
    if top == 0xF: return fpu(w, n, m, d4)
    if top == 0x0 and w & 0xFF == 0x83: return 'PREF @R%d' % n
    if top == 0x0 and w & 0xFF == 0x5A: return 'STS FPUL,R%d' % n
    if top == 0x0 and w & 0xFF == 0x6A: return 'STS FPSCR,R%d' % n
    if top == 0x4:
        lo8 = w & 0xFF
        if lo8 == 0x5A: return 'LDS R%d,FPUL' % n
        if lo8 == 0x6A: return 'LDS R%d,FPSCR' % n
        if lo8 == 0x56: return 'LDS.L @R%d+,FPUL' % n
        if lo8 == 0x52: return 'STS.L FPUL,@-R%d' % n
        if d4 == 0xC: return 'SHAD R%d,R%d' % (m, n)
        if d4 == 0xD: return 'SHLD R%d,R%d' % (m, n)
        if lo8 == 0x20: return 'SHAL R%d' % n
        if lo8 == 0x21: return 'SHAR R%d' % n
    if top == 0x3:
        ops = {4: 'DIV1', 5: 'DMULU.L', 0xA: 'SUBC', 0xB: 'SUBV', 0xD: 'DMULS.L', 0xE: 'ADDC', 0xF: 'ADDV'}
        if d4 in ops: return '%s R%d,R%d' % (ops[d4], m, n)
    if top == 0x2:
        ops = {7: 'DIV0S', 0xC: 'CMP/STR', 0xD: 'XTRCT', 0xE: 'MULU.W', 0xF: 'MULS.W'}
        if d4 in ops: return '%s R%d,R%d' % (ops[d4], m, n)
    return '.word %04X' % w


def fpu(w, n, m, d4):
    """the F group; FRn / FRm by their fields (an SZ = 1 move names a pair: the field's bit 0 then picks XD)"""
    two = {0: 'FADD', 1: 'FSUB', 2: 'FMUL', 3: 'FDIV', 4: 'FCMP/EQ', 5: 'FCMP/GT'}
    if d4 in two: return '%s FR%d,FR%d' % (two[d4], m, n)
    if d4 == 0x6: return 'FMOV.S @(R0,R%d),FR%d' % (m, n)
    if d4 == 0x7: return 'FMOV.S FR%d,@(R0,R%d)' % (m, n)
    if d4 == 0x8: return 'FMOV.S @R%d,FR%d' % (m, n)
    if d4 == 0x9: return 'FMOV.S @R%d+,FR%d' % (m, n)
    if d4 == 0xA: return 'FMOV.S FR%d,@R%d' % (m, n)
    if d4 == 0xB: return 'FMOV.S FR%d,@-R%d' % (m, n)
    if d4 == 0xC: return 'FMOV FR%d,FR%d' % (m, n)
    if d4 == 0xE: return 'FMAC FR0,FR%d,FR%d' % (m, n)
    one = {0: 'FSTS FPUL,FR%d', 1: 'FLDS FR%d,FPUL', 2: 'FLOAT FPUL,FR%d', 3: 'FTRC FR%d,FPUL', 4: 'FNEG FR%d',
           5: 'FABS FR%d', 6: 'FSQRT FR%d', 7: 'FSRRA FR%d', 8: 'FLDI0 FR%d', 9: 'FLDI1 FR%d', 0xA: 'FCNVSD FPUL,DR%d',
           0xB: 'FCNVDS DR%d,FPUL'}
    if m in one: return one[m] % n
    if m == 0xE: return 'FIPR FV%d,FV%d' % ((n & 3) * 4, (n >> 2) * 4)
    if m == 0xF:
        if w == 0xF3FD: return 'FSCHG'
        if w == 0xFBFD: return 'FRCHG'
        if n & 3 == 1: return 'FTRV XMTRX,FV%d' % ((n >> 2) * 4)
        if n & 1 == 0: return 'FSCA FPUL,DR%d' % n
    return 'FPU %04X' % w


a = lo
while a < hi:
    w = rd(a, 2)
    print('%08X: %04X  %s' % (a, w, dis(a, w)))
    a += 2

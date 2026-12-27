#!/usr/bin/env python3
"""sh4asm.py: a small SH-4 assembler for cartridge code patches (2026-12-22). The integer instructions the patches use,
and the single-precision FPU's (fr0-fr15, fv0-fv12 for fipr, fpul; FPSCR.SZ = 0 moves), little endian, two passes. A
source is lines of `label:`, an instruction, `.align 4`, `.org <address>` (nops up to it), `.word` or `.long
<number|label>`; `;` starts a comment. Registers r0-r15; immediates in C syntax (#-1, #0x1F); PC-relative operands are
labels: `mov.l @(lit,pc),r1`, `mova @(tab,pc),r0`, `bra loop`.

    words = assemble(source, origin)   # a list of 16-bit words from address origin (even)
    words = assemble(source, origin, {'name': address})   # with labels outside the source
"""
import re

R = r'r(1[0-5]|[0-9])'


def _reg(s):
    m = re.fullmatch(R, s.strip())
    if not m:
        raise ValueError('not a register: ' + s)
    return int(m.group(1))


def _imm(s, labels=None):
    s = s.strip().lstrip('#')
    if labels is not None and s in labels:
        return labels[s]
    return int(s, 0)


# two-register forms: (mnemonic, operand pattern) -> base opcode, n and m nibbles placed at 8 and 4
RR = {
    'mov': (0x6003, 'rm,rn'), 'mov.b@': (0x6000, '@rm,rn'), 'mov.w@': (0x6001, '@rm,rn'), 'mov.l@': (0x6002, '@rm,rn'),
    'mov.b@+': (0x6004, '@rm+,rn'), 'mov.w@+': (0x6005, '@rm+,rn'), 'mov.l@+': (0x6006, '@rm+,rn'),
    'mov.b>@': (0x2000, 'rm,@rn'), 'mov.w>@': (0x2001, 'rm,@rn'), 'mov.l>@': (0x2002, 'rm,@rn'),
    'mov.b>@-': (0x2004, 'rm,@-rn'), 'mov.w>@-': (0x2005, 'rm,@-rn'), 'mov.l>@-': (0x2006, 'rm,@-rn'),
    'not': (0x6007, 'rm,rn'), 'negc': (0x600A, 'rm,rn'), 'neg': (0x600B, 'rm,rn'), 'extu.b': (0x600C, 'rm,rn'),
    'extu.w': (0x600D, 'rm,rn'),
    'exts.b': (0x600E, 'rm,rn'), 'exts.w': (0x600F, 'rm,rn'), 'swap.b': (0x6008, 'rm,rn'), 'swap.w': (0x6009, 'rm,rn'),
    'tst': (0x2008, 'rm,rn'), 'and': (0x2009, 'rm,rn'), 'xor': (0x200A, 'rm,rn'), 'or': (0x200B, 'rm,rn'),
    'cmp/eq': (0x3000, 'rm,rn'), 'cmp/hs': (0x3002, 'rm,rn'), 'cmp/ge': (0x3003, 'rm,rn'), 'cmp/hi': (0x3006, 'rm,rn'),
    'cmp/gt': (0x3007, 'rm,rn'), 'sub': (0x3008, 'rm,rn'), 'add': (0x300C, 'rm,rn'),
}
ONE = {  # one-register forms, n at 8
    'shll': 0x4000, 'shlr': 0x4001, 'dt': 0x4010, 'cmp/pz': 0x4011, 'cmp/pl': 0x4015, 'shal': 0x4020, 'shar': 0x4021,
    'shll2': 0x4008, 'shlr2': 0x4009, 'shll8': 0x4018, 'shlr8': 0x4019, 'shll16': 0x4028, 'shlr16': 0x4029,
}
BR8 = {'bt': 0x8900, 'bf': 0x8B00, 'bt/s': 0x8D00, 'bf/s': 0x8F00}
IMM0 = {'tst': 0xC800, 'and': 0xC900, 'xor': 0xCA00, 'or': 0xCB00, 'cmp/eq': 0x8800}


FR = r'fr(1[0-5]|[0-9])'
FRR = {'fadd': 0xF000, 'fsub': 0xF001, 'fmul': 0xF002, 'fdiv': 0xF003, 'fcmp/eq': 0xF004, 'fcmp/gt': 0xF005}
FONE = {'fldi0': 0xF08D, 'fldi1': 0xF09D, 'fneg': 0xF04D, 'fabs': 0xF05D, 'fsqrt': 0xF06D}


def _fr(s):
    m = re.fullmatch(FR, s.strip())
    if not m:
        raise ValueError('not an FPU register: ' + s)
    return int(m.group(1))


def _fpu(op, a):
    """the FPU forms, or None"""
    if op in FRR: return FRR[op] | (_fr(a[1]) << 8) | (_fr(a[0]) << 4)
    if op in FONE: return FONE[op] | (_fr(a[0]) << 8)
    if op == 'fschg': return 0xF3FD
    if op == 'float' and a[0] == 'fpul': return 0xF02D | (_fr(a[1]) << 8)
    if op == 'ftrc' and a[1] == 'fpul': return 0xF03D | (_fr(a[0]) << 8)
    if op == 'flds' and a[1] == 'fpul': return 0xF01D | (_fr(a[0]) << 8)
    if op == 'fsts' and a[0] == 'fpul': return 0xF00D | (_fr(a[1]) << 8)
    if op == 'fmac': return 0xF00E | (_fr(a[2]) << 8) | (_fr(a[1]) << 4)
    if op == 'fipr':                    # FIPR FVm,FVn: FR(n+3) = FVm . FVn
        m, n = (re.fullmatch(r'fv(0|4|8|12)', x.strip()) for x in a)
        return 0xF0ED | (int(n.group(1)) // 4 << 10) | (int(m.group(1)) // 4 << 8)
    if op == 'lds' and a[1] == 'fpul': return 0x405A | (_reg(a[0]) << 8)
    if op == 'sts' and a[0] == 'fpul': return 0x005A | (_reg(a[1]) << 8)
    if op == 'fmov' and re.fullmatch(FR, a[0]) and re.fullmatch(FR, a[1]): return 0xF00C | (_fr(a[1]) << 8) | (_fr(a[0]) << 4)
    if op == 'fmov.s':
        m = re.fullmatch(r'@\(r0,' + R + r'\)', a[0])
        if m: return 0xF006 | (_fr(a[1]) << 8) | (int(m.group(1)) << 4)
        m = re.fullmatch(r'@\(r0,' + R + r'\)', a[1])
        if m: return 0xF007 | (int(m.group(1)) << 8) | (_fr(a[0]) << 4)
        m = re.fullmatch('@' + R + r'(\+?)', a[0])
        if m: return (0xF009 if m.group(2) else 0xF008) | (_fr(a[1]) << 8) | (int(m.group(1)) << 4)
        m = re.fullmatch('@(-?)' + R, a[1])
        if m: return (0xF00B if m.group(1) else 0xF00A) | (int(m.group(2)) << 8) | (_fr(a[0]) << 4)
    return None


def _encode(op, args, pc, labels):
    a = [x.strip() for x in re.split(r',(?![^(]*\))', args)] if args else []
    f = _fpu(op, a)
    if f is not None: return f
    if op == 'pref': return 0x0083 | (int(re.fullmatch('@' + R, a[0]).group(1)) << 8)
    if op == 'movt': return 0x0029 | (_reg(a[0]) << 8)
    if op == 'shld': return 0x400D | (_reg(a[1]) << 8) | (_reg(a[0]) << 4)
    if op == 'nop': return 0x0009
    if op == 'rts': return 0x000B
    if op in ('bra', 'bsr'):
        d = (labels[a[0]] - (pc + 4)) // 2
        if not -2048 <= d < 2048: raise ValueError('branch too far: %s at %X, %d bytes' % (a[0], pc, 2 * d))
        return (0xA000 if op == 'bra' else 0xB000) | (d & 0xFFF)
    if op in BR8:
        d = (labels[a[0]] - (pc + 4)) // 2
        if not -128 <= d < 128: raise ValueError('branch too far: %s at %X, %d bytes' % (a[0], pc, 2 * d))
        return BR8[op] | (d & 0xFF)
    if op in ONE: return ONE[op] | (_reg(a[0]) << 8)
    if op in ('jmp', 'jsr'): return (0x402B if op == 'jmp' else 0x400B) | (int(re.fullmatch('@' + R, a[0]).group(1)) << 8)
    if op == 'sts.l' and a[0] == 'pr': return 0x4022 | (int(re.fullmatch('@-' + R, a[1]).group(1)) << 8)
    if op == 'lds.l' and a[1] == 'pr': return 0x4026 | (int(re.fullmatch('@' + R + r'\+', a[0]).group(1)) << 8)
    if a and a[0].startswith('#'):
        v = _imm(a[0])
        if op == 'mov':
            if not -128 <= v < 128: raise ValueError('immediate out of range: %d' % v)
            return 0xE000 | (_reg(a[1]) << 8) | (v & 0xFF)
        if op == 'add':
            if not -128 <= v < 128: raise ValueError('immediate out of range: %d' % v)
            return 0x7000 | (_reg(a[1]) << 8) | (v & 0xFF)
        if op in IMM0 and _reg(a[1]) == 0:
            if not (-128 <= v < 128 if op == 'cmp/eq' else 0 <= v < 256): raise ValueError('immediate out of range')
            return IMM0[op] | (v & 0xFF)
    if op == 'mova':
        m = re.fullmatch(r'@\((\w+),pc\)', a[0]); t = labels[m.group(1)]
        d = (t - ((pc + 4) & ~3)) // 4
        if t & 3 or not 0 <= d < 256: raise ValueError('mova target: ' + m.group(1))
        return 0xC700 | d
    if op in ('mov.l', 'mov.w', 'mov.b'):
        sz = op[-1]
        m = re.fullmatch(r'@\((\w+),pc\)', a[0])
        if m:  # PC-relative load
            t = labels[m.group(1)]
            if sz == 'l':
                d = (t - ((pc + 4) & ~3)) // 4
                if t & 3 or not 0 <= d < 256: raise ValueError('literal: ' + m.group(1))
                return 0xD000 | (_reg(a[1]) << 8) | d
            d = (t - (pc + 4)) // 2
            if not 0 <= d < 256: raise ValueError('literal: ' + m.group(1))
            return 0x9000 | (_reg(a[1]) << 8) | d
        m = re.fullmatch(r'@\(r0,' + R + r'\)', a[0])
        if m:  # @(r0,rm),rn
            return {'b': 0x000C, 'w': 0x000D, 'l': 0x000E}[sz] | (_reg(a[1]) << 8) | (int(m.group(1)) << 4)
        m = re.fullmatch(r'@\(r0,' + R + r'\)', a[1])
        if m:  # rm,@(r0,rn)
            return {'b': 0x0004, 'w': 0x0005, 'l': 0x0006}[sz] | (int(m.group(1)) << 8) | (_reg(a[0]) << 4)
        m = re.fullmatch(r'@\((\d+),' + R + r'\)', a[0])
        if m and sz == 'l':  # @(disp,rm),rn
            d = int(m.group(1))
            if d & 3 or d > 60: raise ValueError('displacement: %d' % d)
            return 0x5000 | (_reg(a[1]) << 8) | (int(m.group(2)) << 4) | (d // 4)
        m = re.fullmatch(r'@\((\d+),' + R + r'\)', a[1])
        if m and sz == 'l':  # rm,@(disp,rn)
            d = int(m.group(1))
            if d & 3 or d > 60: raise ValueError('displacement: %d' % d)
            return 0x1000 | (int(m.group(2)) << 8) | (_reg(a[0]) << 4) | (d // 4)
        if m and sz == 'w' and _reg(a[0]) == 0:  # r0,@(disp,rn)
            d = int(m.group(1))
            if d & 1 or d > 30: raise ValueError('displacement: %d' % d)
            return 0x8100 | (int(m.group(2)) << 4) | (d // 2)
        if a[0].startswith('@'):
            key = op + ('@+' if a[0].endswith('+') else '@')
            return RR[key][0] | (_reg(a[1]) << 8) | (_reg(a[0].strip('@+')) << 4)
        key = op + ('>@-' if a[1].startswith('@-') else '>@')
        return RR[key][0] | (_reg(a[1].lstrip('@-')) << 8) | (_reg(a[0]) << 4)
    if op in RR:
        return RR[op][0] | (_reg(a[1]) << 8) | (_reg(a[0]) << 4)
    raise ValueError('cannot encode: %s %s' % (op, args))


def _lines(src):
    for raw in src.split('\n'):
        s = raw.split(';')[0].strip().lower()
        while s:
            m = re.match(r'(\w+):\s*', s)
            if m:
                yield ('label', m.group(1)); s = s[m.end():]; continue
            yield ('ins', s); s = ''


def assemble(src, origin, known=None):
    """the words of src placed from origin; known: labels outside it ({name: address})"""
    return assemble_labels(src, origin, known)[0]


def labels_of(src, origin):
    """the source's labels placed from origin, without encoding (for sources that branch into each other)"""
    return assemble_labels(src, origin, None, rounds=1)[1]


def assemble_labels(src, origin, known=None, rounds=2):
    """(the words, the labels: known's and the source's)"""
    items = list(_lines(src))
    for rnd in range(rounds):
        labels = dict(known or {}) if rnd == 0 else labels
        pc = origin; out = []
        for kind, s in items:
            if kind == 'label':
                labels[s] = pc; continue
            op, _, args = s.partition(' ')
            if op == '.org':                   # pad with nops up to an address
                n = _imm(args)
                if n < pc: raise ValueError('.org %X: already at %X' % (n, pc))
                while pc < n:
                    out.append(0x0009); pc += 2
                continue
            if op == '.align':
                n = int(args)
                while pc % n:
                    out.append(0x0009); pc += 2
                continue
            if op == '.long':
                v = 0 if rnd == 0 else _imm(args, labels)
                out += [v & 0xFFFF, (v >> 16) & 0xFFFF]; pc += 4; continue
            if op == '.word':
                out.append(_imm(args, labels) & 0xFFFF); pc += 2; continue
            out.append(0 if rnd == 0 else _encode(op, args.replace(' ', ''), pc, labels)); pc += 2
    return out, labels

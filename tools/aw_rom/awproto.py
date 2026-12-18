#!/usr/bin/env python3
"""awproto.py: four unreleased Atomiswave games for the MiSTer Atomiswave core, rebuilt from their Dreamcast ports
and your own MAME ROM sets. No game data is in this file.

    python awproto.py <your MAME ROM folder> <disc> [<disc> ...] [-o Atomiswave_prototypes.zip]

  <your MAME ROM folder>  your own MAME 0.289 Atomiswave sets. It reads salmankt.zip and demofist.zip (Salaryman
                          Kintaro, Demolish Fist), and for Force Five also fotns.zip, ggisuka.zip or ggx15.zip (Fist
                          of the North Star, Guilty Gear Isuka, Guilty Gear X 1.5); if one is missing, other released
                          games can stand in (it says which).
  <disc>                  a Dreamcast port's GD-ROM image: its .gdi file with the track files beside it (.bin or .iso),
                          or a folder holding one. Kenju, Force Five, Premier Eleven and Miracle Stadium.

It writes one zip laid out like the MiSTer's SD card: unzip it over the card's root, beside the core's release.
  games/mame/<set>.zip                         the cartridge (128 MB, encrypted as a real one)
  _Arcade/_Atomiswave/_DV1/<game> (prototype).mra

How: each port's program is its cartridge's program with the porter's changes for the Dreamcast; the cartridge's data
ROM is on the disc as it was. Every changed place is put back as the cartridge had it: the original code comes from
the same Sammy library code in your released games (their cartridges decrypted here; a few addresses in it adjusted),
the rest are addresses and bit masks. The disc's program, every copied piece and the rebuilt program are checked by
CRC, so a different disc or set is refused rather than made into a broken game. Plain Python 3.5 or later (numpy, if
present, makes it faster); under a minute a game on a PC.
"""
import io
import os
import shlex
import struct
import sys
import zipfile
import zlib

# The cartridge cipher (Andreas Naive's, as in MAME's awboard.cpp): a word's bits permuted by key >> 6, XORed with
# its address's low 16 bits permuted, through S-boxes by (key >> 4) & 3, XORed with a word by key & 15.
PERM = [
    [14, 1, 11, 15, 7, 3, 8, 13, 0, 4, 2, 12, 6, 10, 5, 9],
    [8, 10, 1, 3, 7, 4, 11, 2, 5, 15, 6, 0, 12, 13, 9, 14],
    [4, 5, 9, 6, 1, 13, 7, 11, 10, 0, 14, 12, 8, 15, 2, 3],
    [12, 7, 11, 2, 0, 5, 15, 6, 1, 8, 14, 4, 9, 13, 3, 10]]
SBOX = [
    ([11, 8, 6, 25, 2, 7, 23, 28, 5, 10, 21, 20, 1, 26, 17, 19, 14, 27, 22, 30, 15, 4, 9, 24, 31, 3, 16, 12, 0, 18, 29, 13],
     [13, 5, 9, 6, 4, 2, 11, 10, 12, 0, 8, 1, 3, 14, 15, 7], [1, 13, 11, 3, 8, 7, 9, 10, 12, 15, 4, 14, 0, 5, 6, 2],
     [3, 0, 5, 6, 2, 4, 1, 7]),
    ([9, 15, 28, 7, 13, 24, 2, 23, 21, 1, 22, 16, 18, 8, 17, 31, 27, 6, 30, 12, 4, 20, 5, 19, 0, 25, 3, 29, 10, 14, 11, 26],
     [5, 2, 13, 11, 8, 6, 12, 1, 4, 3, 0, 10, 14, 15, 7, 9], [11, 6, 10, 0, 12, 1, 8, 14, 2, 9, 13, 3, 7, 4, 15, 5],
     [1, 5, 6, 2, 4, 7, 3, 0]),
    ([17, 25, 29, 27, 5, 11, 10, 21, 2, 8, 13, 0, 30, 3, 14, 16, 22, 1, 7, 15, 31, 18, 4, 20, 9, 19, 26, 24, 23, 28, 12, 6],
     [15, 3, 2, 11, 7, 14, 6, 12, 1, 13, 0, 8, 9, 4, 10, 5], [6, 12, 5, 7, 4, 8, 2, 3, 1, 14, 13, 11, 9, 10, 0, 15],
     [5, 1, 0, 3, 4, 6, 2, 7]),
    ([7, 21, 9, 20, 10, 28, 31, 11, 16, 15, 14, 30, 27, 23, 5, 25, 0, 22, 24, 2, 6, 17, 3, 18, 4, 12, 13, 19, 26, 1, 29, 8],
     [10, 6, 5, 1, 13, 0, 9, 2, 15, 14, 7, 11, 8, 3, 12, 4], [8, 6, 15, 13, 2, 7, 1, 3, 11, 0, 14, 10, 4, 5, 12, 9],
     [6, 5, 4, 1, 0, 2, 3, 7])]
XOR = [0x0000, -1, 0x97CF, 0x4BE3, 0x2255, 0x8DD6, -1, 0xC6A2, 0xA1E8, 0xB3BF, 0x3B1A, 0x547A, -1, 0x935F, -1, -1]
ADDR_SWAP = [13, 5, 2, 14, 10, 9, 4, 15, 11, 6, 1, 12, 8, 7, 3, 0]


def bitswap16(v, vec):
    r = 0
    for i in range(16):
        r |= ((v >> vec[i]) & 1) << (15 - i)
    return r


class Cipher:
    """a key's tables: decrypt() a piece of a cartridge, encrypt() a 128 KB block of one (the address's low 16 bits
    are the word's place in its block)"""
    def __init__(self, key):
        p = PERM[key >> 6]
        vec = [p[15 - i] for i in range(16)]
        self.perm = [bitswap16(v, vec) for v in range(65536)]
        self.addr = [bitswap16(v, ADDR_SWAP) for v in range(65536)]
        s0, s1, s2, s3 = SBOX[(key >> 4) & 3]
        x = XOR[key & 15]
        self.sub = [((s3[v >> 13] << 13) | (s2[(v >> 9) & 15] << 9) | (s1[(v >> 5) & 15] << 5) | s0[v & 31]) ^ x
                    for v in range(65536)]
        self.sinv = [0] * 65536
        self.pinv = [0] * 65536
        for v in range(65536):
            self.sinv[self.sub[v]] = v
            self.pinv[self.perm[v]] = v
        try:
            import numpy
            self.np = numpy
            self.npt = [numpy.array(t, dtype=numpy.uint16) for t in (self.pinv, self.sinv, self.addr)]
        except ImportError:
            self.np = None

    def decrypt(self, cart, first, length):
        w = struct.unpack('<%dH' % (length // 2), cart[first:first + length])
        a0 = first // 2
        s, p, ad = self.sub, self.perm, self.addr
        return struct.pack('<%dH' % len(w), *[s[p[c] ^ ad[(a0 + i) & 0xFFFF]] for i, c in enumerate(w)])

    def block(self, plain):
        if self.np is not None:
            pi, si, ad = self.npt
            return pi[si[self.np.frombuffer(plain, dtype='<u2')] ^ ad].astype('<u2').tobytes()
        w = struct.unpack('<65536H', plain)
        si, pi, ad = self.sinv, self.pinv, self.addr
        return struct.pack('<65536H', *[pi[si[c] ^ ad[i]] for i, c in enumerate(w)])


class Disc:
    """a GD-ROM image (.gdi and its tracks, 2048- or 2352-byte sectors): sectors by LBA, files of its ISO 9660"""
    def __init__(self, gdi):
        base = os.path.dirname(os.path.abspath(gdi))
        self.tracks = []
        lines = open(gdi, encoding='latin1').read().splitlines()
        for line in lines[1:]:
            p = shlex.split(line)
            if len(p) >= 5:
                self.tracks.append((int(p[1]), int(p[3]), os.path.join(base, p[4])))
        self.files = {}

    def read(self, lba, n):
        out = bytearray()
        while len(out) < n:
            start, ss, fn = max((t for t in self.tracks if t[0] <= lba), key=lambda t: t[0])
            f = self.files.get(fn) or self.files.setdefault(fn, open(fn, 'rb'))
            k = min((n - len(out) + 2047) // 2048, 4096)
            f.seek((lba - start) * ss)
            raw = f.read(k * ss)
            if len(raw) < ss:
                raise EOFError('the disc image ends early (%s)' % fn)
            k = len(raw) // ss
            if ss == 2048:
                out += raw[:k * 2048]
            else:                       # a raw sector: 16 bytes of sync and header, then the 2048 data bytes
                for i in range(k):
                    out += raw[i * ss + 16:i * ss + 16 + 2048]
            lba += k
        return bytes(out[:n])

    def file(self, want):
        pvd = self.read(45016, 2048)
        if pvd[1:6] != b'CD001':
            raise ValueError('no ISO 9660 file system in the high-density area')
        lba, size = struct.unpack('<I', pvd[158:162])[0], struct.unpack('<I', pvd[166:170])[0]
        d = self.read(lba, size)
        i = 0
        while i < len(d):
            n = d[i]
            if n == 0:
                i = (i // 2048 + 1) * 2048
                continue
            name = d[i + 33:i + 33 + d[i + 32]].decode('latin1').split(';')[0]
            if name == want:
                return self.read(struct.unpack('<I', d[i + 2:i + 6])[0], struct.unpack('<I', d[i + 10:i + 14])[0])
            i += n
        raise KeyError(want)


# The released games the original code is copied from: the key and the ROM file holding the program (MAME 0.289).
SOURCES = {
    'anmlbskt': (0x45, 'vm2001f01.u3', 0x800000, 0x4FB33380),
    'basschal': (0x2A, 'vera.u3', 0x1000000, 0x8CBEC9D7),
    'blokpong': (0x45, 'u3', 0x1000000, 0xDEBAF8BD),
    'claychal': (0x2A, '608-2161.u3', 0x1000100, 0x5BB65194),
    'demofist': (0x90, 'ax0601p01.ic18', 0x800000, 0x0EFB38AD),
    'dolphin': (0x40, 'ax0401p01.ic18', 0x800000, 0x195D6328),
    'fotns': (0xC2, 'ax1901p01.ic18', 0x800000, 0xA06998B0),
    'ftspeed': (0x6B, 'ax1701p01.ic18', 0x800000, 0x480CADE7),
    'ggisuka': (0xED, 'ax1201p01.ic18', 0x800000, 0x0A78D52C),
    'ggx15': (0xC9, 'ax0801p01.ic18', 0x800000, 0xD920C6BB),
    'kofxi': (0xD3, 'ax3201p01.fmem1', 0x800000, 0x6DBDD71B),
    'kov7sprt': (0x35, 'ax1301p01.ic18', 0x800000, 0x6833A334),
    'maxspeed': (0x55, 'ax0501p01.ic18', 0x800000, 0xE1651867),
    'salmankt': (0x77, 'ax1401p01.ic18', 0x800000, 0x28D779E0),
    'sprtshot': (0x64, 'ax0101p01.ic18', 0x800000, 0xB3642B5D),
}

# Per game (by the disc's product number): the program's size, the library table's place (if the porter wrote over
# it), Force Five's header on the disc, the CRCs of the disc's program and of the rebuilt one, and every changed run:
# (program offset, bytes, its sources: (set, program offset there, CRC of the copy, address fix-ups (offset, value)))
# or the numbers themselves where no released game has the place (addresses, bit masks).
TABLE_LEN = 0x17F0
TABLE_CRC = 0x326E00A2
PROTOS = {
    'T0019M': {
        'maker': 'Sammy',
        'title': 'KENJU',
        'size': 0x1178E0,
        'table': None,
        'low': None,
        'dc_crc': 0x17A150F,
        'prog_crc': 0xD9AB1B62,
        'table_from': None,
        'runs': [
            (0x04FF40, 2, [('salmankt', 0x79BB0, 0xD32D4554, ()), ('demofist', 0x8DD54, 0xD32D4554, ()), ('anmlbskt', 0xEBF8, 0xD32D4554, ()), ('blokpong', 0x9294, 0xD32D4554, ())]),
            (0x050BE8, 2, [('salmankt', 0x7A858, 0xAF7BCF2A, ()), ('blokpong', 0x9F3C, 0xAF7BCF2A, ()), ('ftspeed', 0x6AC80, 0xAF7BCF2A, ()), ('ggisuka', 0xA1EF4, 0xAF7BCF2A, ())]),
            (0x050EA0, 12, [('salmankt', 0x7AB10, 0x1708018F, ()), ('anmlbskt', 0xFB88, 0x1708018F, ()), ('blokpong', 0xA1F4, 0x1708018F, ()), ('fotns', 0x10D884, 0x1708018F, ())]),
            (0x050EBE, 2, [('salmankt', 0x7AB2E, 0x83E78EFD, ()), ('anmlbskt', 0xFBA6, 0x83E78EFD, ()), ('blokpong', 0xA212, 0x83E78EFD, ()), ('fotns', 0x10D8A2, 0x83E78EFD, ())]),
            (0x050ECE, 12, [('salmankt', 0x7AB3E, 0x76F8C921, ()), ('anmlbskt', 0xFBB6, 0x76F8C921, ()), ('blokpong', 0xA222, 0x76F8C921, ()), ('fotns', 0x10D8B2, 0x76F8C921, ())]),
            (0x050F1E, 4, [('salmankt', 0x7AB8E, 0x6FD5D86C, ()), ('anmlbskt', 0xFC06, 0x6FD5D86C, ()), ('blokpong', 0xA272, 0x6FD5D86C, ()), ('fotns', 0x10D902, 0x6FD5D86C, ())]),
            (0x050F2C, 4, '2004068c'),
            (0x051092, 12, [('salmankt', 0x7AD02, 0x06BFBEA1, ()), ('anmlbskt', 0xFD7A, 0x06BFBEA1, ()), ('blokpong', 0xA3E6, 0x06BFBEA1, ()), ('fotns', 0x10DA76, 0x06BFBEA1, ())]),
            (0x052DF8, 2, [('salmankt', 0x7CB9C, 0x4DF8DB1E, ()), ('basschal', 0x150314, 0x4DF8DB1E, ()), ('claychal', 0xE9E2C, 0x4DF8DB1E, ()), ('kofxi', 0xE8A48, 0x4DF8DB1E, ())]),
            (0x0549B2, 2, [('salmankt', 0x8B98A, 0x4DF8DB1E, ()), ('anmlbskt', 0x1AFF2, 0x4DF8DB1E, ()), ('basschal', 0x153486, 0x4DF8DB1E, ()), ('blokpong', 0x14E12, 0x4DF8DB1E, ())]),
            (0x0549C4, 4, '000020a0'),
            (0x063228, 4, '000020a0'),
            (0x0CCF84, 2, [('salmankt', 0xC9A44, 0x42612B7B, ()), ('demofist', 0xD2844, 0x42612B7B, ()), ('anmlbskt', 0x27A84, 0x42612B7B, ()), ('blokpong', 0x1F664, 0x42612B7B, ())]),
            (0x0CE5BC, 4, [('salmankt', 0xCCBC0, 0xCDC99D7D, ()), ('demofist', 0xE7CA0, 0xCDC99D7D, ()), ('anmlbskt', 0x2A0AC, 0xCDC99D7D, ()), ('blokpong', 0x217A8, 0xCDC99D7D, ())]),
            (0x0CE624, 84, [('salmankt', 0xCCC28, 0x446D1AE9, ()), ('demofist', 0xE7D08, 0x446D1AE9, ()), ('anmlbskt', 0x2A114, 0x446D1AE9, ()), ('blokpong', 0x21810, 0x446D1AE9, ())]),
            (0x0CE6B0, 4, 'fffffdff'),
            (0x0CE6BC, 4, 'fffffeff'),
            (0x0DA0F4, 312, [('salmankt', 0xD980C, 0x8BC59C0D, ((256, 0x8C123760), (280, 0x8C17F4BC), (284, 0x8C17F4C0), (288, 0x8C17F4C8), (292, 0x8C17F4CC), (296, 0x8C065200), (300, 0x8C17F4B0), (304, 0x8C17F4A8), (308, 0x8C17F4AC))), ('anmlbskt', 0x3496C, 0x94229A51, ((256, 0x8C123760), (280, 0x8C17F4BC), (284, 0x8C17F4C0), (288, 0x8C17F4C8), (292, 0x8C17F4CC), (296, 0x8C065200), (300, 0x8C17F4B0), (304, 0x8C17F4A8), (308, 0x8C17F4AC))), ('blokpong', 0x453C8, 0xF0330ECA, ((256, 0x8C123760), (280, 0x8C17F4BC), (284, 0x8C17F4C0), (288, 0x8C17F4C8), (292, 0x8C17F4CC), (296, 0x8C065200), (300, 0x8C17F4B0), (304, 0x8C17F4A8), (308, 0x8C17F4AC))), ('fotns', 0x15BB40, 0xE8B7D239, ((256, 0x8C123760), (280, 0x8C17F4BC), (284, 0x8C17F4C0), (288, 0x8C17F4C8), (292, 0x8C17F4CC), (296, 0x8C065200), (300, 0x8C17F4B0), (304, 0x8C17F4A8), (308, 0x8C17F4AC)))]),
            (0x0DA8AA, 2, [('salmankt', 0xD9FC2, 0xD2F2EF74, ()), ('anmlbskt', 0x35122, 0xD2F2EF74, ()), ('basschal', 0x16F62, 0xD2F2EF74, ()), ('blokpong', 0x45B7E, 0xD2F2EF74, ())]),
            (0x0DA9A0, 376, [('salmankt', 0xDA0B8, 0x47A140FD, ((128, 0x8C17F4BC), (132, 0x8C17F4C0), (144, 0x8C0E6F32))), ('anmlbskt', 0x35218, 0x5313C67D, ((128, 0x8C17F4BC), (132, 0x8C17F4C0), (144, 0x8C0E6F32))), ('basschal', 0x17058, 0xA8719B37, ((128, 0x8C17F4BC), (132, 0x8C17F4C0), (144, 0x8C0E6F32))), ('blokpong', 0x45C74, 0x920D6526, ((128, 0x8C17F4BC), (132, 0x8C17F4C0), (144, 0x8C0E6F32)))]),
            (0x0DAC94, 2, [('salmankt', 0xDA3AC, 0xEE1CB326, ()), ('anmlbskt', 0x3550C, 0xEE1CB326, ()), ('basschal', 0x1734C, 0xEE1CB326, ()), ('blokpong', 0x45F68, 0xEE1CB326, ())]),
            (0x0DAE46, 8, [('salmankt', 0xDA55E, 0xE462B454, ()), ('anmlbskt', 0x356BE, 0xE462B454, ()), ('basschal', 0x174FE, 0xE462B454, ()), ('blokpong', 0x4611A, 0xE462B454, ())]),
            (0x0DAFCC, 2, [('salmankt', 0xDA6E4, 0xEE1CB326, ()), ('anmlbskt', 0x35844, 0xEE1CB326, ()), ('basschal', 0x17684, 0xEE1CB326, ()), ('blokpong', 0x462A0, 0xEE1CB326, ())]),
        ]},
    'T0020M': {
        'maker': 'Anchor INC.',
        'title': 'FORCE FIVE',
        'size': 0x960A0,
        'table': None,
        'low': 0x3896000,
        'dc_crc': 0xE292A15C,
        'prog_crc': 0x450E28DB,
        'table_from': None,
        'runs': [
            (0x0196A6, 4, '93d40b4a'),
            (0x0196B8, 4, '8ed40b4a'),
            (0x02BBCE, 2, '008d'),
            (0x02EB84, 108, [('fotns', 0x10C16C, 0xED879580, ()), ('ggisuka', 0x9F180, 0xED879580, ()), ('ggx15', 0x7F0AC, 0xED879580, ())]),
            (0x02F570, 2, [('salmankt', 0x79BB0, 0xD32D4554, ()), ('demofist', 0x8DD54, 0xD32D4554, ()), ('anmlbskt', 0xEBF8, 0xD32D4554, ()), ('blokpong', 0x9294, 0xD32D4554, ())]),
            (0x0304C4, 12, [('salmankt', 0x7AB10, 0x1708018F, ()), ('anmlbskt', 0xFB88, 0x1708018F, ()), ('blokpong', 0xA1F4, 0x1708018F, ()), ('fotns', 0x10D884, 0x1708018F, ())]),
            (0x0304E2, 2, [('salmankt', 0x7AB2E, 0x83E78EFD, ()), ('anmlbskt', 0xFBA6, 0x83E78EFD, ()), ('blokpong', 0xA212, 0x83E78EFD, ()), ('fotns', 0x10D8A2, 0x83E78EFD, ())]),
            (0x0304F2, 12, [('salmankt', 0x7AB3E, 0x76F8C921, ()), ('anmlbskt', 0xFBB6, 0x76F8C921, ()), ('blokpong', 0xA222, 0x76F8C921, ()), ('fotns', 0x10D8B2, 0x76F8C921, ())]),
            (0x030542, 4, [('salmankt', 0x7AB8E, 0x6FD5D86C, ()), ('anmlbskt', 0xFC06, 0x6FD5D86C, ()), ('blokpong', 0xA272, 0x6FD5D86C, ()), ('fotns', 0x10D902, 0x6FD5D86C, ())]),
            (0x030550, 4, '50fa038c'),
            (0x0306B6, 8, [('salmankt', 0x7AD02, 0xFD0E7A0B, ()), ('anmlbskt', 0xFD7A, 0xFD0E7A0B, ()), ('blokpong', 0xA3E6, 0xFD0E7A0B, ()), ('fotns', 0x10DA76, 0xFD0E7A0B, ())]),
            (0x033A6A, 2, '20a0'),
            (0x048EA4, 2, [('salmankt', 0xC9A44, 0x42612B7B, ()), ('demofist', 0xD2844, 0x42612B7B, ()), ('anmlbskt', 0x27A84, 0x42612B7B, ()), ('blokpong', 0x1F664, 0x42612B7B, ())]),
            (0x05E6E4, 4, [('salmankt', 0xCCBC0, 0xCDC99D7D, ()), ('demofist', 0xE7CA0, 0xCDC99D7D, ()), ('anmlbskt', 0x2A0AC, 0xCDC99D7D, ()), ('blokpong', 0x217A8, 0xCDC99D7D, ())]),
            (0x05E74C, 84, [('salmankt', 0xCCC28, 0x446D1AE9, ()), ('demofist', 0xE7D08, 0x446D1AE9, ()), ('anmlbskt', 0x2A114, 0x446D1AE9, ()), ('blokpong', 0x21810, 0x446D1AE9, ())]),
            (0x05E7D8, 4, 'fffffdff'),
            (0x05E7E4, 4, 'fffffeff'),
            (0x05FFE8, 312, [('salmankt', 0xD980C, 0x8BC59C0D, ((256, 0x8C0A2044), (280, 0x8C12A620), (284, 0x8C12A624), (288, 0x8C12A62C), (292, 0x8C12A630), (296, 0x8C043668), (300, 0x8C12A614), (304, 0x8C12A60C), (308, 0x8C12A610))), ('anmlbskt', 0x3496C, 0x94229A51, ((256, 0x8C0A2044), (280, 0x8C12A620), (284, 0x8C12A624), (288, 0x8C12A62C), (292, 0x8C12A630), (296, 0x8C043668), (300, 0x8C12A614), (304, 0x8C12A60C), (308, 0x8C12A610))), ('blokpong', 0x453C8, 0xF0330ECA, ((256, 0x8C0A2044), (280, 0x8C12A620), (284, 0x8C12A624), (288, 0x8C12A62C), (292, 0x8C12A630), (296, 0x8C043668), (300, 0x8C12A614), (304, 0x8C12A60C), (308, 0x8C12A610))), ('fotns', 0x15BB40, 0xE8B7D239, ((256, 0x8C0A2044), (280, 0x8C12A620), (284, 0x8C12A624), (288, 0x8C12A62C), (292, 0x8C12A630), (296, 0x8C043668), (300, 0x8C12A614), (304, 0x8C12A60C), (308, 0x8C12A610)))]),
            (0x06079E, 2, [('salmankt', 0xD9FC2, 0xD2F2EF74, ()), ('anmlbskt', 0x35122, 0xD2F2EF74, ()), ('basschal', 0x16F62, 0xD2F2EF74, ()), ('blokpong', 0x45B7E, 0xD2F2EF74, ())]),
            (0x060894, 376, [('salmankt', 0xDA0B8, 0x47A140FD, ((128, 0x8C12A620), (132, 0x8C12A624), (144, 0x8C05B676))), ('anmlbskt', 0x35218, 0x5313C67D, ((128, 0x8C12A620), (132, 0x8C12A624), (144, 0x8C05B676))), ('basschal', 0x17058, 0xA8719B37, ((128, 0x8C12A620), (132, 0x8C12A624), (144, 0x8C05B676))), ('blokpong', 0x45C74, 0x920D6526, ((128, 0x8C12A620), (132, 0x8C12A624), (144, 0x8C05B676)))]),
            (0x060B88, 2, [('salmankt', 0xDA3AC, 0xEE1CB326, ()), ('anmlbskt', 0x3550C, 0xEE1CB326, ()), ('basschal', 0x1734C, 0xEE1CB326, ()), ('blokpong', 0x45F68, 0xEE1CB326, ())]),
            (0x060D40, 2, [('salmankt', 0xDA564, 0xA4DEA177, ()), ('anmlbskt', 0x356C4, 0xA4DEA177, ()), ('basschal', 0x17504, 0xA4DEA177, ()), ('blokpong', 0x46120, 0xA4DEA177, ())]),
            (0x060EC0, 2, [('salmankt', 0xDA6E4, 0xEE1CB326, ()), ('anmlbskt', 0x35844, 0xEE1CB326, ()), ('basschal', 0x17684, 0xEE1CB326, ()), ('blokpong', 0x462A0, 0xEE1CB326, ())]),
        ]},
    'PE11DC': {
        'maker': 'Dimps',
        'title': 'PREMIER ELEVEN',
        'size': 0x250400,
        'table': 0x24E4DC,
        'low': None,
        'dc_crc': 0xE631FEA5,
        'prog_crc': 0x33D32885,
        'table_from': [('salmankt', 1168328), ('demofist', 1185048), ('anmlbskt', 336344), ('basschal', 1657636), ('blokpong', 441156), ('claychal', 1189884)],
        'runs': [
            (0x081004, 2, [('demofist', 0x92320, 0x72F70DF5, ()), ('ggx15', 0x83928, 0x72F70DF5, ()), ('maxspeed', 0x25D94, 0x72F70DF5, ()), ('sprtshot', 0x316AC, 0x72F70DF5, ())]),
            (0x081014, 4, '000020a0'),
            (0x081560, 4, [('salmankt', 0x79BB0, 0x6591DBFC, ()), ('demofist', 0x8DD54, 0x6591DBFC, ()), ('anmlbskt', 0xEBF8, 0x6591DBFC, ()), ('blokpong', 0x9294, 0x6591DBFC, ())]),
            (0x0823AA, 4, [('demofist', 0x8E9DA, 0x575C1C32, ()), ('dolphin', 0xD4952, 0x575C1C32, ()), ('ggx15', 0x8065E, 0x575C1C32, ()), ('maxspeed', 0x2194E, 0x575C1C32, ())]),
            (0x0823E4, 4, '90685fa0'),
            (0x085094, 6, [('salmankt', 0x7E490, 0x7BE66F6C, ()), ('demofist', 0x91570, 0x7BE66F6C, ()), ('anmlbskt', 0x13488, 0x7BE66F6C, ()), ('blokpong', 0xD180, 0x7BE66F6C, ())]),
            (0x0850CA, 4, [('salmankt', 0x7E4C6, 0xA090DA04, ()), ('demofist', 0x915A6, 0xA090DA04, ()), ('anmlbskt', 0x134BE, 0xA090DA04, ()), ('blokpong', 0xD1B6, 0xA090DA04, ())]),
            (0x09FB5E, 10, [('salmankt', 0xA0236, 0xAF98CCA4, ()), ('demofist', 0xAA616, 0xAF98CCA4, ()), ('anmlbskt', 0x22DD4, 0xAF98CCA4, ()), ('basschal', 0x18A0CC, 0xAF98CCA4, ())]),
            (0x1B0EE0, 88, [('salmankt', 0xCCC4C, 0xD064D2FE, ()), ('demofist', 0xE7D2C, 0xD064D2FE, ()), ('anmlbskt', 0x2A138, 0xD064D2FE, ()), ('blokpong', 0x21834, 0xD064D2FE, ())]),
            (0x1B27C6, 20, [('salmankt', 0xCDFAA, 0xBCCAC46A, ()), ('demofist', 0xD6166, 0xBCCAC46A, ()), ('anmlbskt', 0x2B842, 0xBCCAC46A, ()), ('blokpong', 0x22F3E, 0xBCCAC46A, ())]),
            (0x1C9900, 434, [('demofist', 0xE9D50, 0x74E01918, ((224, 0x8C257B18), (248, 0x8C369F34), (252, 0x8C369F38), (256, 0x8C369F40), (260, 0x8C369F44), (264, 0x8C095D28), (268, 0x8C369F28), (272, 0x8C369F20), (276, 0x8C369F24), (284, 0x8C369F2C), (288, 0x8C1C1EF6), (292, 0x8C1C1F06), (296, 0x8C1C1F00), (304, 0x8C256F44), (308, 0x8C095EA4))), ('dolphin', 0x2FDCD4, 0x6EF0E4FC, ((224, 0x8C257B18), (248, 0x8C369F34), (252, 0x8C369F38), (256, 0x8C369F40), (260, 0x8C369F44), (264, 0x8C095D28), (268, 0x8C369F28), (272, 0x8C369F20), (276, 0x8C369F24), (284, 0x8C369F2C), (288, 0x8C1C1EF6), (292, 0x8C1C1F06), (296, 0x8C1C1F00), (304, 0x8C256F44), (308, 0x8C095EA4))), ('ggx15', 0xD7430, 0x8FE2A41B, ((224, 0x8C257B18), (248, 0x8C369F34), (252, 0x8C369F38), (256, 0x8C369F40), (260, 0x8C369F44), (264, 0x8C095D28), (268, 0x8C369F28), (272, 0x8C369F20), (276, 0x8C369F24), (284, 0x8C369F2C), (288, 0x8C1C1EF6), (292, 0x8C1C1F06), (296, 0x8C1C1F00), (304, 0x8C256F44), (308, 0x8C095EA4))), ('kov7sprt', 0x22C690, 0xC2EA8AE4, ((224, 0x8C257B18), (248, 0x8C369F34), (252, 0x8C369F38), (256, 0x8C369F40), (260, 0x8C369F44), (264, 0x8C095D28), (268, 0x8C369F28), (272, 0x8C369F20), (276, 0x8C369F24), (284, 0x8C369F2C), (288, 0x8C1C1EF6), (292, 0x8C1C1F06), (296, 0x8C1C1F00), (304, 0x8C256F44), (308, 0x8C095EA4)))]),
            (0x1CA080, 2, [('demofist', 0xEA4D0, 0x6849B220, ()), ('dolphin', 0x2FE454, 0x6849B220, ()), ('ggx15', 0xD7BB0, 0x6849B220, ()), ('kov7sprt', 0x22CE10, 0x6849B220, ())]),
            (0x1CA15C, 2, [('demofist', 0xEA5AC, 0x6C7F2CB6, ()), ('dolphin', 0x2FE530, 0x6C7F2CB6, ()), ('ggx15', 0xD7C8C, 0x6C7F2CB6, ()), ('kov7sprt', 0x22CEEC, 0x6C7F2CB6, ())]),
            (0x1CA178, 348, [('demofist', 0xEA5C8, 0x49DD8782, ((184, 0x8C369F34), (188, 0x8C369F38), (200, 0x8C1D68CA))), ('dolphin', 0x2FE54C, 0x87D98812, ((184, 0x8C369F34), (188, 0x8C369F38), (200, 0x8C1D68CA))), ('ggx15', 0xD7CA8, 0xAACB7CBC, ((184, 0x8C369F34), (188, 0x8C369F38), (200, 0x8C1D68CA))), ('kov7sprt', 0x22CF08, 0xEF5F2D4A, ((184, 0x8C369F34), (188, 0x8C369F38), (200, 0x8C1D68CA)))]),
            (0x1CA2DE, 28, [('demofist', 0xEA72E, 0x7A3387B0, ()), ('dolphin', 0x2FE6B2, 0x7A3387B0, ()), ('ggx15', 0xD7E0E, 0x7A3387B0, ()), ('kov7sprt', 0x22D06E, 0x7A3387B0, ())]),
            (0x1CA434, 2, [('demofist', 0xEA884, 0xA4DEA177, ()), ('dolphin', 0x2FE808, 0xA4DEA177, ()), ('ggx15', 0xD7F64, 0xA4DEA177, ()), ('kov7sprt', 0x22D1C4, 0xA4DEA177, ())]),
        ]},
    'MSDC': {
        'maker': 'Sammy',
        'title': 'MIRACLE STADIUM',
        'size': 0x8BEE0,
        'table': 0x89F78,
        'low': None,
        'dc_crc': 0x11CB4FD5,
        'prog_crc': 0xA830E719,
        'table_from': [('salmankt', 1168328), ('demofist', 1185048), ('anmlbskt', 336344), ('basschal', 1657636), ('blokpong', 441156), ('claychal', 1189884)],
        'runs': [
            (0x00D51C, 4, 'ac11078c'),
            (0x00D528, 4, '1015078c'),
            (0x00D538, 4, 'd4fb068c'),
            (0x00E154, 2, [('salmankt', 0x79BB0, 0xD32D4554, ()), ('demofist', 0x8DD54, 0xD32D4554, ()), ('anmlbskt', 0xEBF8, 0xD32D4554, ()), ('blokpong', 0x9294, 0xD32D4554, ())]),
            (0x010DC4, 4, [('salmankt', 0x7E544, 0x5B32F8AB, ()), ('demofist', 0x91624, 0x5B32F8AB, ()), ('anmlbskt', 0x1353C, 0x5B32F8AB, ()), ('blokpong', 0xD234, 0x5B32F8AB, ())]),
            (0x012686, 2, '20a0'),
            (0x061A30, 88, [('salmankt', 0xCCC4C, 0xD064D2FE, ()), ('demofist', 0xE7D2C, 0xD064D2FE, ()), ('anmlbskt', 0x2A138, 0xD064D2FE, ()), ('blokpong', 0x21834, 0xD064D2FE, ())]),
            (0x067C5C, 4, 'd4fb068c'),
            (0x067C6C, 4, 'ac11078c'),
            (0x067C78, 4, [('salmankt', 0xCA8AC, 0x21B0C670, ((0, 0x8C071510),)), ('demofist', 0xD2F00, 0x584F304E, ((0, 0x8C071510),)), ('anmlbskt', 0x282EC, 0x16259535, ((0, 0x8C071510),)), ('dolphin', 0x2F409C, 0x9D26ED18, ((0, 0x8C071510),))]),
            (0x067DB0, 8, '1015078cd4fb068c'),
            (0x067E70, 8, [('salmankt', 0xCAAA4, 0xACB04443, ((0, 0x8C071510), (4, 0x8C06FBD4))), ('demofist', 0xD30F8, 0x1E3AC5A0, ((0, 0x8C071510), (4, 0x8C06FBD4))), ('anmlbskt', 0x284E4, 0x3B728127, ((0, 0x8C071510), (4, 0x8C06FBD4))), ('dolphin', 0x2F4294, 0xADFA34C0, ((0, 0x8C071510), (4, 0x8C06FBD4)))]),
            (0x06C5B2, 4, [('demofist', 0xE9D86, 0x43D93B23, ()), ('dolphin', 0x2FDD0A, 0x43D93B23, ()), ('ggx15', 0xD7466, 0x43D93B23, ()), ('kov7sprt', 0x22C6C6, 0x43D93B23, ())]),
            (0x06C5FC, 6, [('demofist', 0xE9DD0, 0xEAC9D059, ()), ('dolphin', 0x2FDD54, 0xEAC9D059, ()), ('ggx15', 0xD74B0, 0xEAC9D059, ()), ('kov7sprt', 0x22C710, 0xEAC9D059, ())]),
            (0x06C660, 4, [('salmankt', 0xD9910, 0x2A2F7802, ()), ('demofist', 0xE9E34, 0x2A2F7802, ()), ('anmlbskt', 0x34A70, 0x2A2F7802, ()), ('basschal', 0x168C0, 0x2A2F7802, ())]),
            (0x06CDF4, 36, [('demofist', 0xEA5C8, 0x5A527694, ()), ('dolphin', 0x2FE54C, 0x5A527694, ()), ('ggx15', 0xD7CA8, 0x5A527694, ()), ('kov7sprt', 0x22CF08, 0x5A527694, ())]),
            (0x06CE72, 10, [('demofist', 0xEA646, 0x3569E8A8, ()), ('dolphin', 0x2FE5CA, 0x3569E8A8, ()), ('ggx15', 0xD7D26, 0x3569E8A8, ()), ('kov7sprt', 0x22CF86, 0x3569E8A8, ())]),
            (0x06CF5A, 6, [('demofist', 0xEA72E, 0x134694AD, ()), ('dolphin', 0x2FE6B2, 0x134694AD, ()), ('ggx15', 0xD7E0E, 0x134694AD, ()), ('kov7sprt', 0x22D06E, 0x134694AD, ())]),
        ]},
}

# The games: the set name and MRA this writes, the controls, and the cartridge header's maker and title (Force Five's
# disc carries its own header).
META = {
    'T0019M': ('kenjup', 'Kenju (prototype)', 'Sammy', 'KENJU',
               'names="Light Punch,Strong Punch,-,Light Kick,Strong Kick,Start,Coin,Test,Service" default="Y,X,B,A,Start,Select,-,-" count="5"'),
    'T0020M': ('ffivep', 'Force Five (prototype)', 'Anchor INC.', 'FORCE FIVE',
               'names="Punch,Kick,-,Guard,-,Start,Coin,Test,Service" default="B,A,Y,Start,Select,-,-" count="4"'),
    'PE11DC': ('premierp', 'Premier Eleven (prototype)', 'Dimps', 'PREMIER ELEVEN',
               'names="Ground Pass/Sliding,Lob Pass/Centering,-,Shoot,-,Start,Coin,Test,Service" default="B,Y,A,Start,Select,-,-" count="4"'),
    'MSDC': ('mirstadp', 'Miracle Stadium (prototype)', 'Sammy', 'MIRACLE STADIUM',
             'names="Swing/Pitch,-,-,-,-,Start,Coin,Test,Service" default="B,Start,Select,-,-" count="1"'),
}
KEY = 0x45                  # the key the rebuilt cartridges are encrypted with (the MRA's header tells the core)
CART = 0x8000000            # 128 MB
IP_LBA = 45000              # the high-density area: IP.BIN, then the ISO 9660 file system
FS_OFF = 0x96000            # the data ROM (G1ROM FILESYSTEM) in that area: the cartridge's from 16 MB
MRA_DIR = '_Arcade/_Atomiswave/_DV1/'
BIOS = ('bios0.ic23', 0x719B2B0B)
BIOS_PATCH = (0x7B0, b'\x09\x00')     # as every MRA of the core (tools/aw_rom/mkmra.py)


def crc(b):
    return zlib.crc32(b) & 0xFFFFFFFF


class Sets:
    """your MAME sets: a released game's program (its cartridge from 0x100, decrypted) piece by piece"""
    def __init__(self, folder):
        self.folder, self.carts = folder, {}

    def piece(self, name, at, n):
        """the bytes, or None if the set is not there or not the MAME 0.289 one (said once)"""
        if name not in self.carts:
            key, part, size, pcrc = SOURCES[name]
            path = os.path.join(self.folder, name + '.zip')
            self.carts[name] = None
            if os.path.isfile(path):
                try:
                    with zipfile.ZipFile(path) as z:
                        info = next((i for i in z.infolist() if i.CRC == pcrc and i.file_size == size), None)
                        if info is None:
                            print('  %s.zip has no %s (CRC %08x): not the MAME 0.289 set, not used' % (name, part, pcrc))
                        else:
                            self.carts[name] = (Cipher(key), z.read(info))
                except (zipfile.BadZipFile, OSError) as e:
                    print('  %s.zip: %s, not used' % (name, e))
        if self.carts[name] is None:
            return None
        cipher, data = self.carts[name]
        return cipher.decrypt(data, 0x100 + at, n)


def restore(spec, prog, sets):
    """the porter's changes put back, each from the first of its sources you have"""
    missing = set()
    for off, n, src in spec['runs']:
        if isinstance(src, str):
            prog[off:off + n] = bytes.fromhex(src)
            continue
        for name, at, pcrc, fix in src:
            got = bytearray(sets.piece(name, at, n) or b'')
            if crc(got) != pcrc:
                continue
            for i, v in fix:
                got[i:i + 4] = struct.pack('<I', v)
            prog[off:off + n] = got
            break
        else:
            missing.add(' or '.join(s[0] + '.zip' for s in src))
    if spec['table'] is not None:
        for name, at in spec['table_from']:
            tab = sets.piece(name, at, TABLE_LEN)
            if tab and crc(tab) == TABLE_CRC:
                prog[spec['table']:spec['table'] + TABLE_LEN] = tab
                break
        else:
            missing.add(' or '.join(s[0] + '.zip' for s in spec['table_from']))
    if missing:
        raise LookupError('these ROM sets are needed in %s: %s' % (sets.folder, '; '.join(sorted(missing))))


def cartridge(disc, sets):
    ip = disc.read(IP_LBA, 256)
    if ip[:16] != b'SEGA SEGAKATANA ':
        raise ValueError('not a Dreamcast GD-ROM image')
    product = ip[0x40:0x4A].decode('latin1').strip()
    if product not in PROTOS:
        raise ValueError('not one of the four games (product %r)' % product)
    spec, (setname, name, maker, title, buttons) = PROTOS[product], META[product]
    size = spec['size']
    prog = bytearray(disc.file('1ST_READ.BIN')[:size])
    if len(prog) != size or crc(prog) != spec['dc_crc']:
        raise ValueError('%s: this disc\'s program is not the known one (CRC %08x)' % (name, crc(prog)))
    restore(spec, prog, sets)
    if crc(prog) != spec['prog_crc']:
        raise ValueError('%s: the rebuilt program does not check out (CRC %08x)' % (name, crc(prog)))
    # the data ROM: the G1ROM file system to its last file
    head = disc.read(IP_LBA + FS_OFF // 2048, 64)
    if head[:16] != b'G1ROM FILESYSTEM':
        raise ValueError('%s: no data ROM on the disc' % name)
    count = struct.unpack('<I', head[16:20])[0]
    ents = disc.read(IP_LBA + FS_OFF // 2048, 64 * (count + 1))
    end = max(sum(struct.unpack('<II', ents[64 * i + 8:64 * i + 16]))
              for i in range(1, count + 1) if not ents[64 * i + 7] & 0x40)
    end += end & 1
    pad = (end + 0x7FF & ~0x7FF) - end      # the cartridge's zeros after the last file, to the disc's sector
    data = disc.read(IP_LBA + FS_OFF // 2048, end + pad)
    if data[end:] == bytes(pad):
        end += pad
    data = data[:end]
    img = bytearray(CART)
    used = [(0, 0x100 + size), (0x1000000, 0x1000000 + end)]
    if spec['low'] is not None:             # the cartridge's own header and the data it reads by ROM offset
        hdr = bytearray(disc.read(IP_LBA + spec['low'] // 2048, 0x100))
        if hdr[:12] != b'SYSTEM_X_APP':
            raise ValueError('%s: no cartridge header on the disc' % name)
        start, n = struct.unpack('<II', hdr[0x74:0x7C])
        img[start:start + n] = disc.read(IP_LBA + (spec['low'] + start) // 2048, n)
        used.append((start, start + n))
    else:
        hdr = bytearray(b'\xff' * 0x100)
        hdr[0:0x10] = b'SYSTEM_X_APP    '
        hdr[0x10:0x30] = maker.encode().ljust(32)
        hdr[0x30:0x50] = title.encode().ljust(32)
        hdr[0x50:0x58] = ip[0x50:0x58]      # the date, from the disc
        hdr[0x58:0x74] = bytes.fromhex('00000001ffffffff') + struct.pack('<IIIII', 0x100, 0x8C010000, size, 0x8C010000, 0)
    img[0:0x100] = hdr
    img[0x100:0x100 + size] = prog
    img[0x1000000:0x1000000 + end] = data
    # encrypted; space no part uses is erased flash, 0xFF, as in the dumped cartridges
    cipher = Cipher(KEY)
    enc = bytearray(b'\xff' * CART)
    for b in range(0, CART, 0x20000):
        if any(lo < b + 0x20000 and b < hi for lo, hi in used):
            blk = cipher.block(bytes(img[b:b + 0x20000]))
            for lo, hi in used:
                lo, hi = max(lo, b), min(hi + (hi & 1), b + 0x20000)
                if lo < hi:
                    enc[lo:hi] = blk[lo - b:hi - b]
    return product, bytes(enc)


def mra(product, parts):
    setname, name, maker, title, buttons = META[product]
    hdr = struct.pack('<4I', 0x31475741, KEY, CART, 0) + setname.encode().ljust(32, b'\0')
    hx = lambda b: ' '.join('%02X' % v for v in b)
    L = ['<misterromdescription>', '  <name>%s</name>' % name, '  <setname>%s</setname>' % setname,
         '  <rbf>AtomiswaveDV1</rbf>', '  <mameversion>0289</mameversion>', '  <buttons %s/>' % buttons,
         '  <!-- made by awproto.py from the Dreamcast port and your own ROM sets: the BIOS (awbios.zip) and the',
         '       rebuilt cartridge (%s.zip) into DDR3, then the header, which starts the machine -->' % setname,
         '  <rom index="2" zip="awbios.zip|rumblef.zip" md5="none" address="0x24020000">',
         '    <part name="%s" crc="%08x" length="0x%X"/>' % (BIOS[0], BIOS[1], BIOS_PATCH[0]),
         '    <part>%s</part>' % hx(BIOS_PATCH[1]),
         '    <part name="%s" crc="%08x" offset="0x%X"/>' % (BIOS[0], BIOS[1], BIOS_PATCH[0] + len(BIOS_PATCH[1])),
         '  </rom>']
    for r in range(4):
        L.append('  <rom index="2" zip="%s.zip" md5="none" address="0x%08X">' % (setname, 0x24040000 + r * 0x2000000))
        for pn, pc in parts[2 * r:2 * r + 2]:
            L.append('    <part name="%s" crc="%08x"/>' % (pn, pc))
        L.append('  </rom>')
    L += ['  <!-- the backup SRAM (settings, scores) from and to config/nvram/<this file name>.nvm, before the header -->',
          '  <nvram index="4" size="131072"/>', '  <rom index="1" md5="none" address="0x24000000">',
          '    <part>%s</part>' % hx(hdr), '  </rom>', '</misterromdescription>', '']
    return '\n'.join(L)


def entry(name):
    """a zip entry with a fixed date and the usual file permissions (an unzip on Linux keeps them)"""
    zi = zipfile.ZipInfo(name, (2026, 1, 1, 0, 0, 0))
    zi.create_system = 3
    zi.external_attr = 0o644 << 16
    return zi


def discs(args):
    for a in args:
        if os.path.isdir(a):
            found = sorted(os.path.join(r, f) for r, _, fs in os.walk(a) for f in fs if f.lower().endswith('.gdi'))
            if not found:
                print('%s: no .gdi in this folder' % a)
            for f in found:
                yield f
        else:
            yield a


def main():
    args = sys.argv[1:]
    out = 'Atomiswave_prototypes.zip'
    if '-o' in args:
        i = args.index('-o')
        out = args[i + 1]
        del args[i:i + 2]
    if len(args) < 2 or args[0] in ('-h', '--help'):
        print(__doc__)
        return 1
    sets = Sets(args[0])
    made = set()
    tmp = out + '.part'
    with zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED) as outz:
        for gdi in discs(args[1:]):
            try:
                product, enc = cartridge(Disc(gdi), sets)
            except (ValueError, LookupError, KeyError, EOFError, OSError) as e:
                print('%s: %s' % (gdi, e))
                continue
            setname, name = META[product][:2]
            if product in made:
                print('%s: %s again, skipped' % (gdi, name))
                continue
            parts, buf = [], io.BytesIO()
            with zipfile.ZipFile(buf, 'w', zipfile.ZIP_DEFLATED) as z:
                for i in range(8):
                    b = enc[i * 0x1000000:(i + 1) * 0x1000000]
                    pn = '%s.u%d' % (setname, i + 1)
                    z.writestr(entry(pn), b, zipfile.ZIP_DEFLATED)
                    parts.append((pn, crc(b)))
            del enc
            outz.writestr(entry('games/mame/%s.zip' % setname), buf.getvalue(), zipfile.ZIP_STORED)
            outz.writestr(entry(MRA_DIR + name + '.mra'), mra(product, parts), zipfile.ZIP_DEFLATED)
            made.add(product)
            print('%s: %s' % (gdi, name))
    if not made:
        os.remove(tmp)
        print('nothing made')
        return 1
    os.replace(tmp, out)
    print('%s: %d game%s; unzip it over the root of the MiSTer\'s SD card' % (out, len(made), '' if len(made) == 1 else 's'))
    return 0

if __name__ == '__main__':
    sys.exit(main())

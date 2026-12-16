#!/usr/bin/env python3
"""awcrypt.py: the Atomiswave cartridge's word cipher (Andreas Naive's, MAME's awboard.cpp, Flycast's awcartridge.cpp,
the core's rtl/aw_cart.sv) and its inverse, for the cartridge patches in mkmra.py (2026-12-16).

A cartridge word w (little endian) at word address a (byte offset / 2 in the cartridge region) decrypts with the
game's key k (mkgame.py GAMES): its bits permuted by one of four tables (k >> 6), XORed with the address's low 16 bits
permuted, split 5/4/4/3 bits through one of four S-box sets ((k >> 4) & 3), and XORed with one of the XOR words
(k & 15). Every step is a bijection, so encrypt() inverts it exactly.

awcrypt.py <image.aw> <out.bin> [first byte] [length]: the decrypted cartridge words of a mkgame.py image (numpy).
"""
import struct
import sys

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
    """bit 15 - i of the result is bit vec[i] of v (MAME's bitswap)"""
    r = 0
    for i in range(16):
        r |= ((v >> vec[i]) & 1) << (15 - i)
    return r


def _text_vec(key):
    p = PERM[key >> 6]
    return [p[15 - i] for i in range(16)]


def decrypt(c, a, key):
    """the plaintext of cartridge word c at word address a"""
    s0, s1, s2, s3 = SBOX[(key >> 4) & 3]
    aux = bitswap16(c, _text_vec(key)) ^ bitswap16(a & 0xFFFF, ADDR_SWAP)
    p = (s3[aux >> 13] << 13) | (s2[(aux >> 9) & 15] << 9) | (s1[(aux >> 5) & 15] << 5) | s0[aux & 31]
    return p ^ XOR[key & 15]


def encrypt(p, a, key):
    """the cartridge word that decrypts to p at word address a"""
    s0, s1, s2, s3 = SBOX[(key >> 4) & 3]
    v = p ^ XOR[key & 15]
    aux = (s3.index(v >> 13) << 13) | (s2.index((v >> 9) & 15) << 9) | (s1.index((v >> 5) & 15) << 5) | s0.index(v & 31)
    aux ^= bitswap16(a & 0xFFFF, ADDR_SWAP)
    vec = _text_vec(key)                      # undo bitswap16(c, vec): bit vec[i] of c is bit 15 - i of aux
    c = 0
    for i in range(16):
        c |= ((aux >> (15 - i)) & 1) << vec[i]
    return c


def decrypt_region(cart, key, first=0, length=None):
    """the decrypted bytes of cart[first:first + length] (first even), with numpy if there is one"""
    length = len(cart) - first if length is None else length
    try:
        import numpy as np
    except ImportError:
        import array
        vec = _text_vec(key)
        perm = [bitswap16(v, vec) for v in range(65536)]
        addr = [bitswap16(v, ADDR_SWAP) for v in range(65536)]
        s0, s1, s2, s3 = SBOX[(key >> 4) & 3]
        x = XOR[key & 15]
        sub = [((s3[v >> 13] << 13) | (s2[(v >> 9) & 15] << 9) | (s1[(v >> 5) & 15] << 5) | s0[v & 31]) ^ x
               for v in range(65536)]
        w = array.array('H', bytes(cart[first:first + length]))
        if sys.byteorder != 'little':
            w.byteswap()
        a0 = first // 2
        out = array.array('H', (sub[perm[c] ^ addr[(a0 + i) & 0xFFFF]] for i, c in enumerate(w)))
        if sys.byteorder != 'little':
            out.byteswap()
        return out.tobytes()
    w = np.frombuffer(bytes(cart[first:first + length]), dtype='<u2')
    allv = np.arange(65536, dtype=np.uint32)
    vec = _text_vec(key)
    perm = np.zeros(65536, dtype=np.uint32)
    addr = np.zeros(65536, dtype=np.uint32)
    for i in range(16):
        perm |= ((allv >> vec[i]) & 1) << (15 - i)
        addr |= ((allv >> ADDR_SWAP[i]) & 1) << (15 - i)
    s0, s1, s2, s3 = (np.array(s, dtype=np.uint32) for s in SBOX[(key >> 4) & 3])
    sub = (s3[allv >> 13] << 13) | (s2[(allv >> 9) & 15] << 9) | (s1[(allv >> 5) & 15] << 5) | s0[allv & 31]
    sub ^= XOR[key & 15]
    a = (np.arange(len(w), dtype=np.uint32) + first // 2) & 0xFFFF
    return sub[perm[w] ^ addr[a]].astype('<u2').tobytes()


if __name__ == '__main__':
    img = open(sys.argv[1], 'rb').read()
    magic, key, size, _ = struct.unpack_from('<4I', img, 0)
    assert magic == 0x31475741
    first = int(sys.argv[3], 16) if len(sys.argv) > 3 else 0
    ln = int(sys.argv[4], 16) if len(sys.argv) > 4 else size - first
    open(sys.argv[2], 'wb').write(decrypt_region(img[0x40000:0x40000 + size], key, first, ln))

#!/usr/bin/env python3
# gen_fegtrace.py <out.aicatrace.bin> [rounds] [seed]: a synthetic AICA trace for sim/aica/tb_voices.cpp (-hw) that keys
# voices with the filter envelope on (LPOFF 0, random Q, FLV0..FLV4 all different, random FEG rates) on and then off,
# so each one's filter envelope goes to its release target FLV4 (voice.h's fegStep) while the voice is still heard.
# Format as tb_voices reads it: 'AWV1', first sample, RAM size, flags; the RAM; the register bytes (none: all clear);
# then records: a type byte, a count, that many 32-bit words ('G' register write: addr, size, data; 'V' a sample:
# 18 words, which -hw replaces with the model's own mix).
import random, struct, sys

out = sys.argv[1]
rounds = int(sys.argv[2]) if len(sys.argv) > 2 else 120
random.seed(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
RAM = 1 << 21
NV = 16
ram = bytearray(random.getrandbits(8) for _ in range(RAM))
recs = bytearray()
reg0 = [0] * NV                                                     # each voice's register 0 without KYONEX

def g(addr, data):
    recs.extend(b'G' + struct.pack('<4I', 3, addr, 2, data & 0xffff))

def samples(n):
    recs.extend((b'V' + struct.pack('<I', 18) + bytes(72)) * n)

samples(4)                  # (the engine clears its memories for 64 clocks after reset and takes no write meanwhile)
for r in range(rounds):
    for v in range(NV):
        b = 0x80 * v
        ln = 64 + random.randrange(4000)
        sa = (0x1000 + random.randrange(RAM - 0x1000 - 2 * ln - 16)) & ~7
        flv = random.sample(range(0x1ff0), 5)                       # five different levels, all below 0x1FF8
        g(b + 0x04, sa & 0xffff)
        g(b + 0x08, 0)                                              # LSA
        g(b + 0x0c, ln)                                             # LEA
        g(b + 0x10, 31)                                             # AR 31, D1R 0, D2R 0
        g(b + 0x14, (15 << 10) | random.randrange(6, 16))           # KRS off, DL 0, RR 6..15 (a release heard a while)
        g(b + 0x18, (random.choice([15, 0, 1]) << 11) | random.randrange(1024))
        g(b + 0x1c, 0)
        g(b + 0x20, 0)
        g(b + 0x24, (15 << 8) | random.randrange(32))               # DISDL 15, a random pan
        g(b + 0x28, (random.randrange(0x40) << 8) | random.randrange(32))   # TL, LPOFF 0, a random Q
        for i in range(5):
            g(b + 0x2c + 4 * i, flv[i])
        g(b + 0x40, (random.randrange(32) << 8) | random.randrange(32))     # FAR, FD1R
        g(b + 0x44, (random.randrange(32) << 8) | random.randrange(4, 32))  # FD2R, FRR
        reg0[v] = (1 << 14) | (1 << 9) | ((sa >> 16) & 0x7f)        # KYONB, LPCTL, PCM16, SA's top bits
        g(b + 0x00, reg0[v])
    g(0x00, (1 << 15) | reg0[0])                                    # KYONEX: every voice on
    samples(200 + random.randrange(1500))
    for v in range(NV):                                             # KYONB off for every voice, then KYONEX
        reg0[v] &= ~(1 << 14)
        g(0x80 * v, reg0[v])
    g(0x00, (1 << 15) | reg0[0])
    samples(2500 + random.randrange(2500))

with open(out, 'wb') as f:
    f.write(struct.pack('<4I', 0x31565741, 0, RAM, 0))
    f.write(ram)
    f.write(struct.pack('<I', 0))
    f.write(recs)

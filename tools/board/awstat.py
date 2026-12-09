#!/usr/bin/env python3
# awstat.py [n]: per field from the register log's counter records (FFFF01..FFFF0D, rtl/aw_sys.sv's debug build):
# CPU clocks, instructions, clocks an instruction, second-level tokens, line hits, line misses, single hits, single
# misses, STARTRENDERs seen, the sound chip's sample ticks and voice passes, exceptions taken and the last one's PC,
# EXPEVT and access address; builds that log them (FFFF18..FFFF1A): the clocks the CPU's bus waited for main RAM, the
# TA's area and the rest. The last n fields, then the means over all of them. Reads awlog.py's output on stdin.
import sys
COUNT = list(range(0, 10)) + [13, 14, 15]   # FFFF01..FFFF0A and FFFF0E..FFFF10 are counters (deltas a field)
prev = None; cur = {}; rend = 0; out = []; wp = None; wc = {}; wout = []
for l in sys.stdin:
    f = l.split()
    if len(f) < 4: continue
    a = int(f[2], 16); d = int(f[3], 16)
    if a == 0x5F8014 and f[1] == 'W': rend += 1
    if 0xFFFF18 <= a <= 0xFFFF1A:
        wc[a - 0xFFFF18] = d
        if a == 0xFFFF1A:
            if wp is not None and len(wc) == 3: wout.append([(wc[i] - wp[i]) & 0xFFFFFFFF for i in range(3)])
            wp = wc; wc = {}
    if 0xFFFF01 <= a <= 0xFFFF10:
        cur[a - 0xFFFF01] = d
        if a == 0xFFFF10:
            if prev is not None and len(cur) == 16 and len(prev) == 16:
                dl = [(cur[i] - prev[i]) & 0xFFFFFFFF for i in COUNT]
                out.append(dl[:10] + [rend, cur[10], cur[11], cur[12]] + dl[10:])
            prev = cur; cur = {}; rend = 0
n = int(sys.argv[1]) if len(sys.argv) > 1 else 0
print('clocks instr CPI tok lineHit lineMiss sglHit sglMiss renders sndTicks sndPasses exc lastExcPC EXPEVT addr iFill oFill wb'
      + (' wMain wTA wRest' if wout else ''))
for j, d in enumerate(out[-n:] if n else []):
    k = len(out) - min(n, len(out)) + j - (len(out) - len(wout))   # the same field's waits (they are logged after)
    w = (' %7d %7d %7d' % tuple(wout[k])) if 0 <= k < len(wout) else ''
    print('%7d %7d %5.2f %5d %6d %6d %6d %6d %3d %5d %5d %6d %08X %03X %08X %6d %6d %6d' % (
        d[0], d[1], d[0] / max(1, d[1]), d[2], d[3], d[4], d[5], d[6], d[10], d[7], d[8], d[9], d[11], d[12], d[13], d[14], d[15], d[16]) + w)
if out:
    k = len(out)
    s = [sum(d[i] for d in out) for i in range(17)]
    print('mean over %d fields: clocks %d instr %d CPI %.2f tok %d lineHit %d lineMiss %d sglHit %d sglMiss %d renders %d '
          'sound ticks %d passes %d (%.1f%%) exceptions %d instruction fills %d operand fills %d write-backs %d a field' % (
              k, s[0] // k, s[1] // k, s[0] / max(1, s[1]), s[2] // k, s[3] // k, s[4] // k, s[5] // k, s[6] // k,
              s[10], s[7], s[8], 100.0 * s[8] / max(1, s[7]), s[9] // k, s[14] // k, s[15] // k, s[16] // k))
if wout:
    k = len(wout); ws = [sum(w[i] for w in wout) // k for i in range(3)]
    print('bus waits a field (%d fields): main RAM %d, the TA %d, the rest %d clocks' % (k, ws[0], ws[1], ws[2]))

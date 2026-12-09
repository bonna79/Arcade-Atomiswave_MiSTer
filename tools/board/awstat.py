#!/usr/bin/env python3
# awstat.py [n]: per field from the register log's counter records (FFFF01..FFFF0D, rtl/aw_sys.sv's debug build):
# CPU clocks, instructions, clocks an instruction, second-level tokens, line hits, line misses, single hits, single
# misses, STARTRENDERs seen, the sound chip's sample ticks and voice passes, exceptions taken and the last one's PC,
# EXPEVT and access address. The last n fields, then the means over all of them. Reads awlog.py's output on stdin.
# -w (a wait build, AW_DBGWAIT): the three exception columns are the clocks the CPU's bus waited for main RAM, the TA's
# area and the rest, as deltas a field, with their means.
import sys
W = '-w' in sys.argv
if W: sys.argv.remove('-w')
COUNT = list(range(0, 10)) + [13, 14, 15]   # FFFF01..FFFF0A and FFFF0E..FFFF10 are counters (deltas a field)
prev = None; cur = {}; rend = 0; out = []
for l in sys.stdin:
    f = l.split()
    if len(f) < 4: continue
    a = int(f[2], 16); d = int(f[3], 16)
    if a == 0x5F8014 and f[1] == 'W': rend += 1
    if 0xFFFF01 <= a <= 0xFFFF10:
        cur[a - 0xFFFF01] = d
        if a == 0xFFFF10:
            if prev is not None and len(cur) == 16 and len(prev) == 16:
                dl = [(cur[i] - prev[i]) & 0xFFFFFFFF for i in COUNT]
                ex = [(cur[i] - prev[i]) & 0xFFFFFFFF for i in (10, 11, 12)] if W else [cur[10], cur[11], cur[12]]
                out.append(dl[:10] + [rend] + ex + dl[10:])
            prev = cur; cur = {}; rend = 0
n = int(sys.argv[1]) if len(sys.argv) > 1 else 0
print('clocks instr CPI tok lineHit lineMiss sglHit sglMiss renders sndTicks sndPasses exc ' +
      ('wMain wTA wRest' if W else 'lastExcPC EXPEVT addr') + ' iFill oFill wb')
for d in (out[-n:] if n else []):
    print(('%7d %7d %5.2f %5d %6d %6d %6d %6d %3d %5d %5d %6d ' + ('%8d %8d %8d' if W else '%08X %03X %08X') + ' %6d %6d %6d') % (
        d[0], d[1], d[0] / max(1, d[1]), d[2], d[3], d[4], d[5], d[6], d[10], d[7], d[8], d[9], d[11], d[12], d[13], d[14], d[15], d[16]))
if out:
    k = len(out)
    s = [sum(d[i] for d in out) for i in range(17)]
    print('mean over %d fields: clocks %d instr %d CPI %.2f tok %d lineHit %d lineMiss %d sglHit %d sglMiss %d renders %d '
          'sound ticks %d passes %d (%.1f%%) exceptions %d instruction fills %d operand fills %d write-backs %d a field' % (
              k, s[0] // k, s[1] // k, s[0] / max(1, s[1]), s[2] // k, s[3] // k, s[4] // k, s[5] // k, s[6] // k,
              s[10], s[7], s[8], 100.0 * s[8] / max(1, s[7]), s[9] // k, s[14] // k, s[15] // k, s[16] // k))
if out and W:
    k = len(out)
    print('bus waits a field: main RAM %d, the TA %d, the rest %d clocks' % tuple(sum(d[i] for d in out) // k for i in (11, 12, 13)))

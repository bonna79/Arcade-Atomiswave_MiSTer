// tb_voices.cpp: rtl/aica_voices.sv against Flycast on an AICA trace (../work/awprof/tool, AWPROF_AICA_TRACE; it holds the
// game's sound RAM: never commit one). Register writes into the voice area go to the engine between samples, sound
// RAM writes into the bench's memory, which answers the engine's fetches; at every sample the engine's direct mix
// and the DSP's 16 inputs must equal Flycast's.
//
// usage: Vaica_voices <trace.bin> [-n samples] [-cache words line -lat clocks [-hit clocks]]
//   -cache: the fetches go through a model of aica_top's wave cache (words 64-bit words, direct-mapped, filled `line`
//   words at a time, an entry emptied by a sound RAM write) answering a hit after -hit clocks (default 3) and a miss
//   after -lat clocks; prints the misses and how many samples took longer than a sample's 1,836 clocks at 81 MHz
#include "Vaica_voices.h"
#include "Vaica_voices___024root.h"
#include "verilated.h"
#include "voice.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static Vaica_voices *top;
// -lpread: the driver's LP reads at random clocks of the voices' pass (the register read takes the flag in one clock and
// clears it the next, as aica_top does), aimed at playing voices; every loop end must be read as 1 exactly once
static bool lpRead;
// -hw: the model takes the chip's rules where Flycast differs (voice.h, Chip::hwRules: ADPCM's step terms, key rate
// scaling), as the RTL does since 2026-12-04, and the engine's output is compared with the model's instead of the trace's
static bool hwRules;
static std::vector<uint8_t> ram;
static uint64_t clocks;
static uint64_t rs = 88172645463325252ull;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
// the wave cache model (-cache)
static int cWords, cLine, cLat, cHit = 3;
static std::vector<uint32_t> cTag;          // a line's tag (word address / line), ~0u when empty
static int cWait = -1; static bool cAcked;  // clocks left for the fetch in progress (-1: none)
static uint64_t cHits, cMisses, cLate;
static std::vector<uint64_t> cReady;        // the clock a line's data is in (a fill or prefetch in flight before it)
static int cPre;                            // -prefetch: on each access to a line, the next one fetched in the background
static uint64_t cIssue;
static FILE *dumpF;                         // -dump file: each fetch's byte address, and after each sample 0x80000000 | its clocks                     // the port issues a read every 4 clocks at most

static uint64_t qsClk[32];                 // -states: clocks spent in each of the sequencer's states
static bool qsStat;
static void tick()
{
    if (qsStat) qsClk[top->rootp->aica_voices__DOT__qs & 31]++;
    top->clk = 0; top->eval();
    top->rd_ack = 0;
    if (top->rd_req && !cWords) {
        const uint32_t a = top->rd_addr & (ram.size() - 1);
        if (dumpF) fwrite(&a, 4, 1, dumpF);
        top->rd_data = top->rd_byte ? ram[a] : (uint16_t)(ram[a & ~1u] | ram[a | 1u] << 8);
        top->rd_ack = 1;
    } else if (cWords) {
        if (top->rd_req && cWait < 0 && !cAcked) {
            const uint32_t w = (top->rd_addr & (ram.size() - 1)) >> 3, ln = w / cLine, set = ln % (cWords / cLine);
            auto fill = [&](uint32_t l) {   // a line's read issued now (or when the port is free): its data in at
                const uint32_t st = l % (cWords / cLine);
                cIssue = std::max<uint64_t>(cIssue + 4, clocks);
                cTag[st] = l; cReady[st] = cIssue + cLat;
            };
            if (cTag[set] == ln) {
                cHits++;
                const uint64_t r = cReady[set];
                if (r > clocks + cHit) { cLate++; cWait = (int)(r - clocks); } else cWait = cHit - 1;
            } else { cMisses++; fill(ln); cWait = (int)(cReady[set] - clocks) - 1; }
            if (cPre) {
                const uint32_t n = ln + 1, ns = n % (cWords / cLine);
                if (cTag[ns] != n) fill(n);
            }
        }
        cAcked = false;
        if (cWait == 0) {
            const uint32_t a = top->rd_addr & (ram.size() - 1);
            top->rd_data = top->rd_byte ? ram[a] : (uint16_t)(ram[a & ~1u] | ram[a | 1u] << 8);
            top->rd_ack = 1; cAcked = true;
        }
        if (cWait >= 0) cWait--;
    }
    top->clk = 1; top->eval();
    clocks++;
}

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    if (argc < 2) { fprintf(stderr, "usage: Vaica_voices <trace.bin> [-n samples]\n"); return 2; }
    long maxSamples = -1;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "-n")) maxSamples = atol(argv[++i]);
        else if (!strcmp(argv[i], "-cache") && i + 2 < argc) { cWords = atoi(argv[++i]); cLine = atoi(argv[++i]); }
        else if (!strcmp(argv[i], "-lat") && i + 1 < argc) cLat = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-hit") && i + 1 < argc) cHit = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-prefetch")) cPre = 1;
        else if (!strcmp(argv[i], "-states")) qsStat = true;
        else if (!strcmp(argv[i], "-dump") && i + 1 < argc) dumpF = fopen(argv[++i], "wb");
        else if (!strcmp(argv[i], "-lpread")) lpRead = true;
        else if (!strcmp(argv[i], "-hw")) hwRules = true;
    }
    if (cWords) { cTag.assign(cWords / cLine, ~0u); cReady.assign(cWords / cLine, 0); }
    long over = 0; uint64_t sumClk = 0;
    FILE *f = fopen(argv[1], "rb");
    uint32_t head[4], nreg;
    if (!f || fread(head, 4, 4, f) != 4 || head[0] != 0x31565741) { fprintf(stderr, "not an AICA trace\n"); return 2; }
    ram.resize(head[2]);
    std::vector<uint8_t> regs(0x8000);
    if (fread(ram.data(), 1, ram.size(), f) != ram.size() || fread(&nreg, 4, 1, f) != 1 || nreg > 0x8000) return 2;
    if (fread(regs.data(), 1, nreg, f) != nreg) return 2;
    for (int i = 0; i < 0x2000; i++) if (regs[i]) { fprintf(stderr, "the trace does not start from cleared voice registers\n"); return 2; }
    top = new Vaica_voices;
    top->rst = 1; top->we = 0; top->sample = 0; top->dsp_on = head[3] & 1;
    top->mslc = 0; top->lp_clr = 0;
    tick(); tick();
    top->rst = 0;
    // the C++ model beside it, for the monitor registers
    static aicav::Chip model;
    model.ram = ram;
    memcpy(model.reg, regs.data(), 0x8000);
    model.dspEnabled = head[3] & 1;
    model.hwRules = hwRules;
    model.init();
    long samples = 0, bad = 0, writes = 0, badMon = 0, monPlaying = 0;
    std::vector<uint64_t> lpReads(64, 0), lpOnes(64, 0), lpEnds0(64, 0), lpGapMin(64, ~0ull), lpLast(64, 0), lpKo(64, 0);
    long lpBad = 0;
    uint64_t maxClk = 0;
    uint32_t sample = head[1];
    for (;;) {
        int t = fgetc(f);
        uint32_t n, v[32];
        if (t == EOF || fread(&n, 4, 1, f) != 1 || n > 32 || fread(v, 4, n, f) != n) break;
        if (t == 'K') sample = v[0];
        else if (t == 'W') {
            const uint32_t a = v[0] & (ram.size() - 1);
            for (uint32_t b = 0; b < v[1]; b++) ram[(a + b) & (ram.size() - 1)] = (uint8_t)(v[2] >> (8 * b));
            for (uint32_t b = 0; b < v[1]; b++) model.ram[(a + b) & (ram.size() - 1)] = (uint8_t)(v[2] >> (8 * b));
            if (cWords) { const uint32_t ln = (a >> 3) / cLine, set = ln % (cWords / cLine); if (cTag[set] == ln) cTag[set] = ~0u; }
        } else if (t == 'G') {
            const uint32_t a = v[0];
            model.regWrite(v[0], v[1], v[2]);
            if (a < 0x2000 && (a & 3) < 2) {
                top->we = 1; top->waddr = a & ~1u;
                if (v[1] >= 2) { top->wbe = 3; top->wdata = (uint16_t)v[2]; }
                else if (a & 1) { top->wbe = 2; top->wdata = (uint16_t)(v[2] << 8); }
                else { top->wbe = 1; top->wdata = (uint16_t)(v[2] & 0xff); }
                tick();
                top->we = 0;
                writes++;
            }
        } else if (t == 'V') {
            const uint64_t c0 = clocks;
            top->sample = 1; tick(); top->sample = 0;
            bool dn = false;    // (done lasts a clock: seen also during an LP read's own clocks)
            while (!dn && !top->done && clocks - c0 < 1000000) {
                if (lpRead && rnd() % 24 == 0) {
                    int m = (int)(rnd() % 64), pl[64], np = 0;
                    for (int i = 0; i < 64; i++) if (model.v[i].enabled) pl[np++] = i;
                    if (np) m = pl[rnd() % np];
                    top->mslc = m; tick(); dn |= top->done;        // the select
                    top->clk = 0; top->eval();
                    const bool lp = top->mon_lp;    // the read's clock
                    tick(); dn |= top->done;
                    top->lp_clr = 1; tick(); top->lp_clr = 0; dn |= top->done;     // the clear, the next clock
                    lpReads[m]++; lpOnes[m] += lp;
                }
                tick();
            }
            maxClk = std::max<uint64_t>(maxClk, clocks - c0);
            if (clocks - c0 > 1836) over++;
            if (dumpF) { const uint32_t m = 0x80000000u | (uint32_t)std::min<uint64_t>(clocks - c0, 0x7fffffff); fwrite(&m, 4, 1, dumpF); }
            sumClk += clocks - c0;
            // the model's sample (its monitor registers are checked below; with -hw also its output)
            int32_t ml, mr, ms[16];
            std::vector<uint32_t> le0(64);
            for (int i = 0; i < 64; i++) le0[i] = model.v[i].loopEnds;
            model.step(ml, mr, ms);
            if (hwRules) { v[0] = (uint32_t)ml; v[1] = (uint32_t)mr; for (int i = 0; i < 16; i++) v[2 + i] = (uint32_t)ms[i]; }
            // the sends, read through the DSP's port (20 bits, a clock after the address; its bank flag a clock after
            // done; run_voices.sh builds with AW_DSP, without which there are none)
            uint32_t sends[16];
            const uint32_t mxl = top->mixl, mxr = top->mixr;
            tick();
            for (int i = 0; i < 16; i++) { top->ms_ra = i; tick(); sends[i] = top->ms_rd; }
            bool ok = mxl == v[0] && mxr == v[1];
            for (int i = 0; i < 16; i++) ok = ok && sends[i] == (v[2 + i] & 0xFFFFF);
            if (!ok) {
                if (bad < 8) {
                    printf(hwRules ? "sample %u: engine %d %d, model %d %d;" : "sample %u: engine %d %d, Flycast %d %d;", sample, (int32_t)mxl, (int32_t)mxr,
                           (int32_t)v[0], (int32_t)v[1]);
                    for (int i = 0; i < 16; i++)
                        if (sends[i] != (v[2 + i] & 0xFFFFF)) printf(" MIXS%d %05X/%05X", i, sends[i], v[2 + i] & 0xFFFFF);
                    printf("\n");
                }
                bad++;
            }
            // the monitor registers of a voice, against the model's state after the same sample
            if (lpRead)
                for (int i = 0; i < 64; i++) {
                    const uint32_t d = model.v[i].loopEnds - le0[i];
                    if (d) { if (lpLast[i]) lpGapMin[i] = std::min<uint64_t>(lpGapMin[i], samples - lpLast[i]); lpLast[i] = samples; }
                    if (model.v[i].keyOns != lpKo[i]) { lpKo[i] = model.v[i].keyOns; if (lpEnds0[i] > lpOnes[i]) lpEnds0[i] = lpOnes[i]; }
                    lpEnds0[i] += d;
                    if (lpOnes[i] > lpEnds0[i]) {   // a loop end read twice
                        if (lpBad < 5) printf("sample %u voice %d: LP read as 1 %llu times, %llu loop ends\n", sample, i,
                                              (unsigned long long)lpOnes[i], (unsigned long long)lpEnds0[i]);
                        lpBad++; lpOnes[i] = lpEnds0[i];
                    }
                }
            int m = (int)(rnd() % 64), playing[64], np = 0;  // mostly a playing voice, when there is one
            for (int i = 0; i < 64; i++) if (model.v[i].enabled) playing[np++] = i;
            if (np && rnd() % 4) m = playing[rnd() % np];
            const aicav::Voice& mv = model.v[m];
            top->mslc = m; tick();                 // the monitor answers a clock after its select
            top->clk = 0; top->eval();
            const int32_t lvl = mv.aegVal >> 16;
            const uint32_t eg = lvl > 0x3BF ? 0x1FFF : (uint32_t)lvl & 0x1fff;
            uint32_t mca = mv.CA & 0xffff;
            if (mv.LEA > mv.LSA && mv.LEA > 3) mca = std::min(mca, mv.LEA - 3);
            if (top->mon_eg != eg || top->mon_sgc != (uint32_t)mv.aegState || (!lpRead && top->mon_lp != mv.looped) || top->mon_ca != mca) {
                if (badMon < 5)
                    printf("sample %u voice %d monitor: EG %x/%x SGC %d/%d LP %d/%d CA %u/%u\n", sample, m, top->mon_eg, eg,
                           top->mon_sgc, mv.aegState, top->mon_lp, mv.looped, top->mon_ca, mca);
                badMon++;
            }
            monPlaying += mv.enabled;
            if (++samples == maxSamples) break;
        }
    }
    fclose(f);
    printf("%ld samples, %ld voice register writes; %ld differ; at most %llu clocks a sample; monitor: %ld checked "
           "(%ld of a playing voice), %ld differ\n", samples, writes, bad, (unsigned long long)maxClk, samples, monPlaying, badMon);
    if (lpRead) {
        // loop ends lost: voices whose loop ends are 32 samples or more apart and whose flag was read often enough
        uint64_t ends = 0, ones = 0, reads = 0; long lost = 0;
        for (int i = 0; i < 64; i++) {
            reads += lpReads[i];
            if (lpGapMin[i] < 32 || lpEnds0[i] < 2) continue;
            ends += lpEnds0[i]; ones += lpOnes[i];
            if (lpOnes[i] + 1 < lpEnds0[i]) { if (lost < 5) printf("voice %d: %llu loop ends (32+ samples apart), read as 1 %llu times in %llu reads\n", i,
                (unsigned long long)lpEnds0[i], (unsigned long long)lpOnes[i], (unsigned long long)lpReads[i]); lost++; }
        }
        printf("LP reads: %llu; voices with spaced loop ends: %llu ends, %llu read as 1; read twice %ld, voices losing ends %ld\n",
               (unsigned long long)reads, (unsigned long long)ends, (unsigned long long)ones, lpBad, lost);
        bad += lpBad + lost;
    }
    if (qsStat) {
        static const char *qn[] = { "IDLE", "NEXT", "RD", "LOAD", "REGS", "KEY", "KON", "LFO", "LFOW", "DP", "DPW", "STEP",
                                    "STEPW", "LSTEP", "LSTEP2", "STORE", "DONE" };
        uint64_t busy = 0;
        for (int q = 1; q < 17; q++) busy += qsClk[q];
        printf("clocks in each state (busy %llu):\n", (unsigned long long)busy);
        for (int q = 1; q < 17; q++)
            printf("  %-7s %12llu (%.1f%%)\n", qn[q], (unsigned long long)qsClk[q], 100.0 * qsClk[q] / (busy ? busy : 1));
    }
    if (cWords)
        printf("cache %d words, lines of %d%s, hit %d, miss %d clocks: %llu hits (%llu waited for a prefetch), %llu misses "
               "(%.2f a sample); %.0f clocks a sample on average; %ld samples over 1,836 clocks (%.2f%%)\n", cWords, cLine,
               cPre ? ", prefetch" : "", cHit, cLat, (unsigned long long)cHits, (unsigned long long)cLate,
               (unsigned long long)cMisses, (double)cMisses / samples, (double)sumClk / samples, over, 100.0 * over / samples);
    bad += badMon;
    delete top;
    return bad ? 1 : 0;
}

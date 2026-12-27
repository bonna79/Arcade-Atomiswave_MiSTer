// tb_dsp.cpp: rtl/aica_dsp.sv against dsp_model.h, sample by sample: EFREG after every sample, the CPUs' view of TEMP
// and MEMS now and then, and sound RAM (the RTL's and the model's copies) every 1,000 samples and at the end. Sound
// RAM answers each request after a random delay.
//  - random: random programs, coefficients, addresses, ring buffers, MIXS and buffer contents
//  - a game: an AICA trace (../work/awprof/tool, AWPROF_AICA_TRACE; it holds the game's sound RAM: never commit one):
//    its sound RAM and DSP registers at the start, every register write into the DSP's area or 0x2804 between
//    samples, its sound RAM writes, and each sample's MIXS (the 'V' records) as the voices made them in Flycast
//
// usage: Vaica_dsp [-samples n] [-seed n] [-lat min max]           (random)
//        Vaica_dsp -trace <trace.bin> [-samples n] [-lat min max]  (a game)
//        Vaica_dsp -trace <trace.bin> -levels   the model alone: the core's output peaks and clipped samples with the
//                                               DSP's outputs mixed in (aica_top's mixer), against the direct mix alone
#include "Vaica_dsp.h"
#include "verilated.h"
#include "dsp_model.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static Vaica_dsp *top;
static uint64_t rs = 88172645463325252ull;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
static std::vector<uint8_t> ramR, ramM;     // the RTL's sound RAM, the model's
static aicadsp::Dsp model;
static int32_t mixs[16];
static int latMin = 2, latMax = 40;
static uint64_t clocks, maxRun;
static bool levelsOnly;
static uint16_t wmask[4] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};   // -mask: the random program's bits kept

static void tick() {     // the voices' send memory: mixs_val is mixs_sel's send, a clock later
    top->eval();
    const uint32_t rd = (uint32_t)mixs[top->mixs_sel & 15] & 0xFFFFF;
    top->clk = 1; top->eval();
    top->mixs_val = rd;
    top->clk = 0;
    top->eval();
    clocks++;
}

static void cpuWrite(uint32_t a, uint16_t v) {
    if (levelsOnly) {}
    else if (a != 0x2804) {
        top->cpu_en = 1; top->cpu_we = 1; top->cpu_off = a & 0x7FFF; top->cpu_wdata = v;
        tick();
        top->cpu_we = 0;
    } else top->rbpl = v;
    model.write(a, v);
}

static uint16_t cpuRead(uint32_t a) {
    top->cpu_en = 1; top->cpu_we = 0; top->cpu_off = a & 0x7FFF;
    tick();
    top->eval();
    return top->cpu_rdata;
}

// one sample through the RTL (sound RAM answered after a random delay) and the model
static bool sample(long n) {
    if (levelsOnly) { model.step(mixs, ramM); return true; }
    top->cpu_en = 0;
    top->go = 1; tick(); top->go = 0;
    uint64_t start = clocks;
    int wait = -1;
    while (top->busy || top->ram_req) {
        top->ram_ack = 0;
        if (top->ram_req) {
            if (wait < 0) wait = latMin + (int)(rnd() % (uint32_t)(latMax - latMin + 1));
            if (wait == 0) {
                const uint32_t ba = (top->ram_addr * 2u) & (uint32_t)(ramR.size() - 1);
                if (top->ram_we) { ramR[ba] = (uint8_t)top->ram_wdata; ramR[ba + 1] = (uint8_t)(top->ram_wdata >> 8); }
                else top->ram_rdata = (uint16_t)(ramR[ba] | (ramR[ba + 1] << 8));
                top->ram_ack = 1;
                wait = -1;
            } else wait--;
        }
        tick();
        top->ram_ack = 0;
        if (clocks - start > 100000) { printf("sample %ld: the DSP never finished\n", n); return false; }
    }
    if (clocks - start > maxRun) maxRun = clocks - start;
    model.step(mixs, ramM);
    for (int i = 0; i < 16; i++) {      // the mixer's port: output ef_ra, a clock later
        top->ef_ra = i; tick();
        if ((int16_t)top->ef_rd != model.efreg[i]) {
            printf("sample %ld: EFREG[%d] RTL %04X, model %04X\n", n, i, (uint16_t)top->ef_rd, (uint16_t)model.efreg[i]);
            return false;
        }
    }
    return true;
}

static bool ramSame(long n) {
    if (ramR == ramM) return true;
    for (size_t i = 0; i < ramR.size(); i++)
        if (ramR[i] != ramM[i]) { printf("sample %ld: sound RAM differs at %06zX: RTL %02X, model %02X\n", n, i, ramR[i], ramM[i]); break; }
    return false;
}

static bool buffersSame(long n) {
    for (int i = 0; i < 128; i++) {
        const uint32_t lo = cpuRead(0x4000 + 8 * i), hi = cpuRead(0x4004 + 8 * i);
        const int32_t v = aicadsp::sext((int32_t)((hi << 8) | (lo & 0xFF)), 24);
        if (v != model.temp[i]) { printf("sample %ld: TEMP[%d] RTL %06X, model %06X\n", n, i, v & 0xFFFFFF, model.temp[i] & 0xFFFFFF); return false; }
    }
    for (int i = 0; i < 32; i++) {
        const uint32_t lo = cpuRead(0x4400 + 8 * i), hi = cpuRead(0x4404 + 8 * i);
        const int32_t v = aicadsp::sext((int32_t)((hi << 8) | (lo & 0xFF)), 24);
        if (v != model.mems[i]) { printf("sample %ld: MEMS[%d] RTL %06X, model %06X\n", n, i, v & 0xFFFFFF, model.mems[i] & 0xFFFFFF); return false; }
    }
    return true;
}

// a reset after a program ran: MPRO reads 0 and samples make no memory steps (2026-12-23: the old program's ring buffer
// writes, RBP back at 0, landed on The King of Fighters XI's sound driver as it loaded again after an OSD reset)
static int resetCheck() {
    top->cpu_en = 0; top->rbpl = 0;
    top->rst = 1; tick(); tick(); top->rst = 0; tick();
    long steps = 0;
    top->go = 1; tick(); top->go = 0;          // a sample during the clear: run after it
    for (int i = 0; i < 140; i++) { if (top->ram_req) steps++; tick(); }
    for (int n = 0; n < 4; n++) {
        top->cpu_en = 0; top->go = 1; tick(); top->go = 0;
        while (top->busy || top->ram_req) {
            if (top->ram_req) { steps++; top->ram_ack = 1; }
            tick();
            top->ram_ack = 0;
        }
    }
    int bad = 0;
    for (int s = 0; s < 128; s++) for (int j = 0; j < 4; j++) if (cpuRead(0x3400 + 16 * s + 4 * j)) bad++;
    printf("reset: %d MPRO words not 0, %ld memory steps in 5 samples after it: %s\n", bad, steps, bad || steps ? "FAIL" : "ok");
    return bad || steps ? 1 : 0;
}

static int runRandom(long samples) {
    ramR.assign(0x200000, 0);
    for (auto& b : ramR) b = (uint8_t)rnd();
    ramM = ramR;
    long bad = 0;
    for (long n = 0; n < samples; n++) {
        if (n % 2000 == 0) {        // a new program now and then
            cpuWrite(0x2804, (uint16_t)(rnd() & 0x7FFF));
            for (int s = 0; s < 128; s++) {
                for (int j = 0; j < 4; j++) cpuWrite(0x3400 + 16 * s + 4 * j, (uint16_t)rnd() & wmask[j]);
                cpuWrite(0x3000 + 4 * s, (uint16_t)rnd());
            }
            for (int i = 0; i < 64; i++) cpuWrite(0x3200 + 4 * i, (uint16_t)rnd());
            for (int i = 0; i < 128; i++) { cpuWrite(0x4000 + 8 * i, (uint16_t)rnd()); cpuWrite(0x4004 + 8 * i, (uint16_t)rnd()); }
            for (int i = 0; i < 32; i++) cpuWrite(0x4404 + 8 * i, (uint16_t)rnd());
        }
        if (rnd() % 64 == 0) cpuWrite(0x3000 + 4 * (rnd() % 128), (uint16_t)rnd());   // a coefficient changed
        for (int i = 0; i < 16; i++) mixs[i] = (int32_t)(rnd() & 0xFFFFF);
        if (!sample(n)) { bad++; break; }
        if (n % 1000 == 999 && (!ramSame(n) || !buffersSame(n))) { bad++; break; }
    }
    if (!bad && (!ramSame(samples) || !buffersSame(samples))) bad++;
    printf("random: %ld samples, %ld memory steps, at most %llu clocks a sample (latency %d-%d): %s\n", samples,
           model.memOps, (unsigned long long)maxRun, latMin, latMax, bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}

static int runTrace(const char *path, long maxSamples) {
    FILE *f = fopen(path, "rb");
    uint32_t head[4], nreg;
    if (!f || fread(head, 4, 4, f) != 4 || head[0] != 0x31565741) { fprintf(stderr, "not an AICA trace\n"); return 2; }
    ramR.assign(head[2], 0);
    if (fread(ramR.data(), 1, ramR.size(), f) != ramR.size() || fread(&nreg, 4, 1, f) != 1 || nreg > 0x8000) return 2;
    std::vector<uint8_t> regs(0x8000);
    if (fread(regs.data(), 1, nreg, f) != nreg) return 2;
    ramM = ramR;
    auto r16 = [&](uint32_t a) { return (uint16_t)(regs[a] | (regs[a + 1] << 8)); };
    auto dspArea = [](uint32_t a) { return a == 0x2804 || a == 0x2805 || (a >= 0x3000 && a < 0x45C0); };
    cpuWrite(0x2804, r16(0x2804));
    for (uint32_t a = 0x3000; a < 0x45C0; a += 4) cpuWrite(a, r16(a));
    long n = 0, bad = 0, writes = 0, active = 0;
    // aica_top's mix: VolumePan of each EFREG (the previous sample's), the master volume, >> 18, clamped to 16 bits
    static const int64_t volTab[16] = {0, 256, 362, 512, 724, 1024, 1448, 2048, 2896, 4096, 5792, 8192, 11585, 16384, 23170, 32768};
    auto vol = [](int m) -> int64_t { return volTab[m & 15]; };
    int64_t peakD = 0, peakE = 0, clipD = 0, clipE = 0, peakEf = 0;
    int16_t efPrev[16] = {};
    int c;
    while ((c = fgetc(f)) != EOF && (maxSamples < 0 || n < maxSamples)) {
        uint32_t k, v[32];
        if (fread(&k, 4, 1, f) != 1 || k > 32 || fread(v, 4, k, f) != k) break;
        if (c == 'G') {
            const uint32_t a = v[0], size = v[1];
            for (uint32_t i = 0; i < size && a + i < 0x8000; i++) regs[a + i] = (uint8_t)(v[2] >> (8 * i));
            if (dspArea(a)) { cpuWrite(a & ~3u, r16(a & ~3u)); writes++; }
        } else if (c == 'W') {
            const uint32_t a = v[0] & (uint32_t)(ramR.size() - 1);
            for (uint32_t b = 0; b < v[1]; b++) { ramR[(a + b) & (ramR.size() - 1)] = (uint8_t)(v[2] >> (8 * b)); ramM[(a + b) & (ramM.size() - 1)] = (uint8_t)(v[2] >> (8 * b)); }
        } else if (c == 'V') {
            for (int i = 0; i < 16; i++) mixs[i] = (int32_t)v[2 + i];
            if (levelsOnly) {
                int64_t el = 0, er = 0;
                for (int i = 0; i < 16; i++) {
                    const uint16_t lv = r16(0x2000 + 4 * i);
                    const int sdl = (lv >> 8) & 15, pan = lv & 31;
                    if (!sdl) continue;
                    const int64_t t = (int64_t)efPrev[i] * vol(sdl) >> 15, sc = t * vol(15 - (pan & 15)) >> 15;
                    if (pan & 16) { el += t; er += sc; } else { el += sc; er += t; }
                }
                if (llabs(el) > peakEf) peakEf = llabs(el);
                if (llabs(er) > peakEf) peakEf = llabs(er);
                const uint16_t c0 = r16(0x2800);
                const int64_t mv = vol(c0 & 15);
                auto out = [&](int64_t x) { int64_t y = x * mv >> 18; if (c0 & 0x100) y >>= 2; return y; };
                const int64_t dl = out((int32_t)v[0]), dr = out((int32_t)v[1]), fl = out((int32_t)v[0] + el), fr = out((int32_t)v[1] + er);
                for (int64_t y : {dl, dr}) { if (llabs(y) > peakD) peakD = llabs(y); if (y > 32767 || y < -32768) clipD++; }
                for (int64_t y : {fl, fr}) { if (llabs(y) > peakE) peakE = llabs(y); if (y > 32767 || y < -32768) clipE++; }
            }
            if (!sample(n)) { bad++; break; }
            for (int i = 0; i < 16; i++) efPrev[i] = model.efreg[i];
            for (int i = 0; i < 16; i++) if (model.efreg[i]) { active++; break; }
            if (!levelsOnly && n % 1000 == 999 && !ramSame(n)) { bad++; break; }
            n++;
        }
    }
    if (levelsOnly) {
        printf("%s: %ld samples, %ld with an EFREG not 0; output peak %.3f of full scale direct only, %.3f with the DSP "
               "(its sum's peak %lld); clipped %lld direct only, %lld with the DSP\n", path, n, active, peakD / 32768.0,
               peakE / 32768.0, (long long)peakEf, (long long)clipD, (long long)clipE);
        return 0;
    }
    if (!bad && (!ramSame(n) || !buffersSame(n))) bad++;
    printf("%s: %ld samples (%ld with an EFREG not 0), %ld DSP register writes, %ld memory steps, at most %llu clocks a "
           "sample (latency %d-%d): %s\n", path, n, active, writes, model.memOps, (unsigned long long)maxRun, latMin, latMax,
           bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    long samples = -1;
    const char *trace = nullptr;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-samples")) samples = atol(argv[++i]);
        else if (!strcmp(argv[i], "-seed")) { rs = 88172645463325252ull ^ (uint64_t)atol(argv[++i]) * 0x9E3779B97F4A7C15ull; if (!rs) rs = 1; }
        else if (!strcmp(argv[i], "-lat")) { latMin = atoi(argv[++i]); latMax = atoi(argv[++i]); }
        else if (!strcmp(argv[i], "-trace")) trace = argv[++i];
        else if (!strcmp(argv[i], "-levels")) levelsOnly = true;
        else if (!strcmp(argv[i], "-mask")) for (int j = 0; j < 4; j++) wmask[j] = (uint16_t)strtoul(argv[++i], nullptr, 16);
    }
    top = new Vaica_dsp;
    top->clk = 0; top->rst = 1; top->go = 0; top->cpu_en = 0; top->cpu_we = 0; top->ram_ack = 0; top->rbpl = 0;
    for (int i = 0; i < 4; i++) tick();
    top->rst = 0; tick();
    for (int i = 0; i < 130; i++) tick();     // MPRO cleared after the reset, a row a clock
    int r = trace ? runTrace(trace, samples) : runRandom(samples < 0 ? 20000 : samples);
    if (!trace && !levelsOnly) r |= resetCheck();
    delete top;
    return r;
}

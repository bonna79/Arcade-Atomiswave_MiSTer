// tb_aicawave.cpp: rtl/aica_top.sv's wave reads (the voices' fetches through its wave cache) against stale data, the
// voices' output checked sample by sample against the C++ model (voice.h). The bench sets up voices through the SH-4's
// register port, from random loops in sound RAM (PCM16, PCM8, ADPCM, various pitches and pans, quiet enough never to
// clip), keys them on together and compares audio_l/audio_r with the model's mix at every pass (MVOL 15, so the output
// is the mix at -18 dB). DDR3 is busy at random and answers reads after a random delay; the ARM runs a copy loop elsewhere in
// sound RAM (its misses compete for the engine, its writes empty wave-cache entries of other lines).
//  - Phase 1, exact: now and then, between two passes, other masters write random words into the voices' loops (as
//    the SH-4 streams music), in DDR3 and the model at once. Every sample must match.
//  - Phase 2, collisions (PCM voices only): writes land in lines whose reads are in flight (or wait to be issued:
//    aica_wcache's list, read through Verilator). The output may differ for a while (a voice may have read the word
//    before or after the write), so 24 passes after each such write are not compared; after them the output must match
//    again, which it would not if the line had been kept with the word as it was.
//
// Phase 1 needs the engine idle between passes now and then (writes and key events wait for that): with random loops
// at up to four times their pitch, 32 voices (the default) leave it time; with 48 a pass outlasts a sample and the bench
// says so ("never went idle"), its writes then landing within passes. On a difference it lists the voices whose output
// differs (the engine's taken from its mix as each voice is added).
//
// -dsp n (a build with AW_DSP, run_aicawave.sh DSP=1): the DSP runs a random program with n ring-buffer steps a sample
// (KOF XI has 33), its ring buffer at 0x30000-0x33FFF (clear of the ARM's loop and the voices' data), its outputs mixed
// at random levels (EFSDL, EFPAN; the mixer's sums checked against Flycast's VolumePan): its reads and writes compete
// with the voices' and the ARM's for sound RAM; a sample's start that finds the DSP still running the sample before
// last is counted (the DSP then skips one). (From the branch dsp-experiment, 48ddeca.)
//
// usage: Vaica_top [-samples n] [-seed n] [-busy pct] [-lat min max] [-voices n] [-noarm] [-nowrites] [-phase1] [-dsp n]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>
#include <deque>
#ifdef AW_SND_SDRAM
// sound RAM in the SDRAM module (rtl/aica_sdram.sv behind rtl/aica_top.sv: sim/aica/aica_sd_top.sv, the chip in
// sim/common/sdram_model.h): the same phases, but that there is no cache to hold a stale word, so phase 2's writes
// land at any clock in the PCM voices' loops, and -busy / -lat do nothing
#include "Vaica_sd_top.h"
#include "Vaica_sd_top___024root.h"
#include "sdram_model.h"
typedef Vaica_sd_top Top;
#define P(x) aica_sd_top__DOT__u_aica__DOT__##x
static SdramModel sdm;
#else
#include "Vaica_top.h"
#include "Vaica_top___024root.h"
typedef Vaica_top Top;
#define P(x) aica_top__DOT__##x
#endif
#include "verilated.h"
#include "voice.h"

static Top *t;
static uint64_t rs = 0x9e3779b97f4a7c15ull;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
static const uint32_t SND_BASE = 0x3320000;            // aw_pkg: sound RAM's first 64-bit word in DDR3
static const uint32_t LINEW = 8;                        // aica_wcache: words a line (2^LW)
static std::vector<uint64_t> mem(1 << 18);              // 2 MB
struct Rd { uint64_t data; uint64_t due; };          // a read beat and the clock it comes back
static std::deque<Rd> rq;
static int busyPct = 40, latMin = 15, latMax = 120;
static int sndPending = -1;                             // a write taken this clock, signalled the next
static uint64_t ddrReads, clk;
static aicav::Chip model;
// every pass the engine makes (audio_tick) steps the model, wherever the bench is: the two stay in step
static long passes, compared, bad, skipped;
#ifdef AW_DSP
static const bool DSPON = true;         // the voices send to the DSP: no oD >> 4 into the mix for a voice without DISDL
static long dspMissed, dspRuns, dspLate;
static int32_t efUsedL, efUsedR;                       // the DSP's sums the engine mixed into this pass
static int32_t efExpL, efExpR; static bool efPending;  // the sums the mixer should give (VolumePan in C++)
static long efChecked, efBad;
static int32_t sx21(uint32_t v) { return (int32_t)(v << 11) >> 11; }
#else
static const bool DSPON = false;
#endif
static uint64_t passT0, passLen, passMax, passN;      // a pass of the voices: its clocks from the sample's tick
static int skip;                                        // passes not compared (after a collision)
static long lastCollide = -1000000;                     // the pass of the last collision write
static int32_t rtlL[64], rtlR[64], rtlA[64];          // each voice's output this pass, as the engine added it
static void onPass()
{
	int32_t ml = 0, mr = 0, vl[64], vr[64];
	int vst[64], vev[64];
	for (int v = 0; v < 64; v++) {                       // the model's voices one by one (as Chip::step does)
		int32_t l = 0, r = 0, x[16] = {};
		vst[v] = model.v[v].aegState; vev[v] = model.v[v].aegVal >> 16;
		model.v[v].step(l, r, x, DSPON);
		vl[v] = l; vr[v] = r; ml += l; mr += r;
	}
#ifdef AW_DSP
	ml += efUsedL; mr += efUsedR;                       // the DSP's outputs (the mixer checked in dspEdge)
#endif
	ml >>= 3; mr >>= 3;                                 // aica_top's output: the mix at -18 dB, then clamped
	ml = std::max(-32768, std::min(32767, ml)); mr = std::max(-32768, std::min(32767, mr));
	passes++;
	if (skip > 0) { skip--; skipped++; }
	else {
		compared++;
		if ((int16_t)t->audio_l != (int16_t)ml || (int16_t)t->audio_r != (int16_t)mr) {
			if (bad < 8) {
				printf("pass %ld (%ld after a collision): engine %d %d, model %d %d\n", passes, passes - lastCollide,
					   (int16_t)t->audio_l, (int16_t)t->audio_r, ml, mr);
				for (int v = 0; v < 64; v++)
					if (vl[v] != rtlL[v] || vr[v] != rtlR[v])
						printf("  voice %d: engine %d %d (EG state %d), model %d %d (EG state %d, level %x, CA %u, %s)\n", v,
							   rtlL[v], rtlR[v], rtlA[v], vl[v], vr[v], vst[v], vev[v], model.v[v].CA,
							   model.v[v].enabled ? "on" : "off");
			}
			bad++;
		}
	}
	for (int v = 0; v < 64; v++) rtlL[v] = rtlR[v] = 0;
}

static void memWrite(uint32_t w, uint64_t v, uint32_t be)
{
	for (int b = 0; b < 8; b++)
		if (be >> b & 1) {
			mem[w] = (mem[w] & ~(0xffull << 8 * b)) | (v & (0xffull << 8 * b));
			model.ram[8 * w + b] = (uint8_t)(v >> 8 * b);
		}
}

// a write by another master this clock (the port takes it; snd_wr comes a clock later), if the AICA's own is not taken
static bool foreignWrite(uint32_t w, uint64_t v, uint32_t be);
static int fwW = -1; static uint64_t fwV; static uint32_t fwBe;

#ifdef AW_DSP
// before the clock edge: the sums the engine takes into the mix at it (with v_done); after it: the EFREG mixer's sums
// against VolumePan of the outputs and levels it started from, and the DSP's runs
static bool dspPre()
{
	const auto *r = t->rootp;
	if (r->P(v_done)) { efUsedL = sx21(r->P(efl)); efUsedR = sx21(r->P(efr)); }
	return r->P(e2_v) && r->P(e2_last);
}
static void dspPost(bool efEnd)
{
	const auto *r = t->rootp;
	if (r->P(ef_i) == 0 && !r->P(e0_v)) {
		static const int64_t vt[16] = {0, 256, 362, 512, 724, 1024, 1448, 2048, 2896, 4096, 5792, 8192, 11585, 16384, 23170, 32768};
		int64_t l = 0, rr = 0;
		for (int i = 0; i < 16; i++) {
			const int64_t e = (int16_t)r->P(u_dsp__DOT__ef_m)[i];
			const uint32_t lv = (uint32_t)r->P(ef_sdl)[i] << 5 | r->P(ef_pan)[i];
			const int64_t tt = (e * vt[(lv >> 5) & 15]) >> 15, sc = (tt * vt[15 - (lv & 15)]) >> 15;
			if (lv & 16) { l += tt; rr += sc; } else { l += sc; rr += tt; }
		}
		efExpL = (int32_t)l; efExpR = (int32_t)rr; efPending = true;
	}
	if (efEnd && efPending) {
		efChecked++; efPending = false;
		if (sx21(r->P(efl)) != efExpL || sx21(r->P(efr)) != efExpR) {
			if (efBad < 4) printf("EFREG mixer: %d %d, expected %d %d\n", sx21(r->P(efl)), sx21(r->P(efr)), efExpL, efExpR);
			efBad++;
		}
	}
	if (r->P(v_done)) {
		dspRuns++;
		if (r->P(u_dsp__DOT__run)) dspLate++;
		if (r->P(u_dsp__DOT__pend)) dspMissed++;
	}
}
#else
static bool dspPre() { return false; }
static void dspPost(bool) {}
#endif

#ifdef AW_SND_SDRAM
static int fwSt;                        // the other master's write: 0 none, 1 offered, 2 taken (until the port is quiet)
static void tick()
{
	t->p_rd = 0; t->p_burst = 1; t->p_be = 0xff;
	if (fwW >= 0 && fwSt == 0) fwSt = 1;
	t->p_we = fwSt == 1; t->p_addr = fwW >= 0 ? (uint32_t)fwW : 0; t->p_wdata = fwV; t->p_be = fwBe;
	t->clk = 0; t->eval();
	const bool took = fwSt == 1 && !t->p_busy;
	const bool efEnd = dspPre();
	t->clk = 1; t->eval();
	dspPost(efEnd);
	// the chip: its writes go into the model's RAM as they are made
	if (!(t->sd_cmd & 8) && (t->sd_cmd & 7) == 4) {
		const uint32_t hw = (uint32_t)sdm.bank[t->sd_ba].row << 9 | (t->sd_a & 511);
		if (hw >= (1u << 20) || t->sd_ba) { printf("write outside sound RAM: bank %d halfword %x\n", t->sd_ba, hw); exit(1); }
		if (!(t->sd_a >> 11 & 1)) model.ram[2 * hw] = (uint8_t)t->sd_dq_o;
		if (!(t->sd_a >> 12 & 1)) model.ram[2 * hw + 1] = (uint8_t)(t->sd_dq_o >> 8);
	}
	t->sd_dq_i = sdm.edge(t->sd_cmd, t->sd_ba, t->sd_a, t->sd_dq_o, t->sd_dq_oe);
	if (took) fwSt = 2;
	else if (fwSt == 2 && t->p_quiet) { fwSt = 0; fwW = -1; }
	if (t->sd_dbg & 1) ddrReads++;
	{   // a voice's output as the engine adds it into the mix (Q_DPW with d_done)
		const auto *r = t->rootp;
		if (r->P(u_voices__DOT__qs) == 10 && r->P(u_voices__DOT__d_done)) {
			const int v = r->P(u_voices__DOT__v);
			int32_t ol = (int32_t)r->P(u_voices__DOT__d_ol), orr = (int32_t)r->P(u_voices__DOT__d_or);
			if (ol + orr == 0 && !DSPON) ol = orr = (int32_t)r->P(u_voices__DOT__d_od) >> 4;
			rtlL[v] = ol; rtlR[v] = orr; rtlA[v] = r->P(u_voices__DOT__aegs);
		}
		if (r->P(sample)) passT0 = clk;
		if (r->P(v_done)) { const uint64_t l = clk - passT0; passLen += l; passN++; if (l > passMax) passMax = l; }
	}
	if (t->audio_tick) onPass();
	clk++;
}
#else
static void tick()
{
	t->snd_wr = sndPending >= 0; t->snd_wr_word = sndPending >= 0 ? (uint32_t)sndPending : 0;
	sndPending = -1;
	t->m_busy = (int)(rnd() % 100) < busyPct;
	t->m_rvalid = 0;
	if (!rq.empty() && rq.front().due <= clk) { t->m_rvalid = 1; t->m_rdata = rq.front().data; rq.pop_front(); }
	t->clk = 0; t->eval();
	bool took = false;
	if (!t->m_busy && (t->m_rd || t->m_we)) {
		const uint32_t w = t->m_addr - SND_BASE;
		if (w >= (1u << 18)) { printf("address outside sound RAM: %07x\n", t->m_addr); exit(1); }
		if (t->m_we) {
			for (int b = 0; b < 8; b++)
				if (t->m_be >> b & 1) {
					mem[w] = (mem[w] & ~(0xffull << 8 * b)) | (t->m_wdata & (0xffull << 8 * b));
					model.ram[8 * w + b] = (uint8_t)(t->m_wdata >> 8 * b);
				}
			sndPending = (int)w; took = true;
		} else {
			// pipelined, as DDR3 is: each read's beats a latency after it is taken, after the reads before it, a beat a
			// clock; the data as DDR3 holds it now (a later write does not change it)
			const int lat = latMin + (int)(rnd() % (uint32_t)(latMax - latMin + 1));
			uint64_t due = std::max<uint64_t>(clk + lat, rq.empty() ? 0 : rq.back().due + 1);
			for (uint32_t k = 0; k < t->m_burst; k++) rq.push_back({mem[(w + k) & 0x3ffff], due + k});
			ddrReads++;
		}
	}
	if (fwW >= 0 && !took) { memWrite((uint32_t)fwW, fwV, fwBe); sndPending = fwW; fwW = -1; }
	const bool efEnd = dspPre();
	t->clk = 1; t->eval();
	dspPost(efEnd);
	{   // a voice's output as the engine adds it into the mix (Q_DPW with d_done)
		const auto *r = t->rootp;
		if (r->P(u_voices__DOT__qs) == 10 && r->P(u_voices__DOT__d_done)) {
			const int v = r->P(u_voices__DOT__v);
			int32_t ol = (int32_t)r->P(u_voices__DOT__d_ol), orr = (int32_t)r->P(u_voices__DOT__d_or);
			if (ol + orr == 0 && !DSPON) ol = orr = (int32_t)r->P(u_voices__DOT__d_od) >> 4;
			rtlL[v] = ol; rtlR[v] = orr; rtlA[v] = r->P(u_voices__DOT__aegs);
		}
		if (r->P(sample)) passT0 = clk;
		if (r->P(v_done)) { const uint64_t l = clk - passT0; passLen += l; passN++; if (l > passMax) passMax = l; }
	}
	if (t->audio_tick) onPass();
	clk++;
}
#endif
static bool foreignWrite(uint32_t w, uint64_t v, uint32_t be)
{
	fwW = (int)w; fwV = v; fwBe = be;
	for (int i = 0; i < 100 && fwW >= 0; i++) tick();
	return fwW < 0;
}

static void regWrite(uint32_t addr, uint32_t data)
{
	model.regWrite(addr, 2, data & 0xffff);
	t->r_req = 1; t->r_we = 1; t->r_addr = addr; t->r_wdata = data; t->r_be = 0x3;
	for (int i = 0; i < 4000 && !t->r_ack; i++) { tick(); t->r_req = 0; }   // (a DSP register waits while the DSP runs)
	t->r_req = 0; t->r_we = 0;
	tick();
}

// until the voice engine is between passes with no tick owed (DDR3 made fast meanwhile, so it catches up): a write
// then lands between two passes, where the model takes it
static void waitIdle()
{
	const int b = busyPct, l0 = latMin, l1 = latMax;
	busyPct = 0; latMin = 4; latMax = 8;
	for (int i = 0; i < 400000; i++) {
		const auto *r = t->rootp;
		if (r->P(u_voices__DOT__qs) == 0 && r->P(u_voices__DOT__owed) == 0 &&
			r->P(mph) == 0 && !r->P(v_done) && !t->audio_tick && !r->P(sample) && r->P(sacc) < (81000000u - 44100u * 200u) / 900u)
			break;   // (mph: a pass done, its output not out yet)   // 200 clocks to the next sample at least
			         // (aica_top's sample clock counts in units of 900 since 2026-12-17: 49 a clock in 90,000)
		tick();
	}
	busyPct = b; latMin = l0; latMax = l1;
	static int warned;
	const auto *r = t->rootp;
	if (r->P(u_voices__DOT__qs) != 0 && warned++ < 3)
		printf("waitIdle: the engine never went idle (too many voices for a sample?)\n");
}
static bool idleNow()
{
	const auto *r = t->rootp;
	return r->P(u_voices__DOT__qs) == 0 && r->P(u_voices__DOT__owed) == 0;
}

struct Loop { uint32_t lo, hi; bool pcm; };            // a voice's bytes in sound RAM
static std::vector<Loop> loops;

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	long samples = 400000, keyRounds = 600; int nv = 32, dspSteps = 0; bool arm = true, nowrites = false, phase1only = false;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-samples")) samples = atol(argv[++i]);
		else if (!strcmp(argv[i], "-seed")) rs ^= strtoull(argv[++i], nullptr, 0) * 0x2545F4914F6CDD1Dull;
		else if (!strcmp(argv[i], "-busy")) busyPct = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-lat")) { latMin = atoi(argv[++i]); latMax = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-voices")) nv = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-noarm")) arm = false;
		else if (!strcmp(argv[i], "-nowrites")) nowrites = true;
		else if (!strcmp(argv[i], "-phase1")) phase1only = true;
		else if (!strcmp(argv[i], "-keys")) keyRounds = atol(argv[++i]);
		else if (!strcmp(argv[i], "-dsp")) dspSteps = atoi(argv[++i]);
	}
#ifndef AW_DSP
	if (dspSteps) { printf("-dsp: a build with AW_DSP (run_aicawave.sh DSP=1)\n"); return 2; }
#endif
	model.ram.assign(2 << 20, 0);
	// the ARM's copy loop (tb_aicamem's): 0x10000 to 0x20100, 256 bytes round and round
	const uint32_t prog[] = { 0xE3A00801, 0xE3A04802, 0xE3844C01, 0xE3A05000, 0xE7901005, 0xE7841005, 0xE2855004,
		0xE20550FC, 0xEAFFFFFA };
	for (uint32_t i = 0; i < sizeof prog / 4; i++) mem[i >> 1] |= (uint64_t)prog[i] << (32 * (i & 1));
	// the voices' data: random from 0x40000 up
	for (uint32_t w = 0x40000 >> 3; w < (1u << 18); w++) mem[w] = ((uint64_t)rnd() << 32) | rnd();
	for (uint32_t w = 0; w < (1u << 18); w++) for (int b = 0; b < 8; b++) model.ram[8 * w + b] = (uint8_t)(mem[w] >> 8 * b);
	model.hwRules = true;   // the RTL's ADPCM step terms and key rate scaling (voice.h, as the chip has them)
	model.init();
	t = new Top;
#ifdef AW_SND_SDRAM
	sdm.bl = 1;
	for (uint32_t hw = 0; hw < (1u << 20); hw++) sdm.mem[sdm.idx(0, (int)(hw >> 9), (int)(hw & 511))] = (uint16_t)(mem[hw >> 2] >> (16 * (hw & 3)));
	t->rst = 1; t->r_req = 0; t->t_req = 0; t->p_rd = 0; t->p_we = 0; t->clk = 0; t->eval();
#else
	t->rst = 1; t->r_req = 0; t->t_req = 0; t->snd_wr = 0;
#endif
	for (int i = 0; i < 20; i++) tick();
	t->rst = 0;
	for (int i = 0; i < 600; i++) tick();                // (with the SDRAM: past the chip's start)
	regWrite(0x2800, 0x000F);                            // MVOL 15: the output is the mix
	if (arm) regWrite(0x2C00, 0);                        // ARMRST off: the ARM starts at 0
	if (dspSteps) {                                      // RBP 0x30000, RBL 8K words; TABLE 0 in every step (in the ring)
		regWrite(0x2804, 0x30000 / 2048);
		for (int i = 0; i < 16; i++) regWrite(0x2000 + 4 * i, ((rnd() % 16) << 8) | (rnd() % 32));   // EFSDL, EFPAN
		for (int i = 0; i < 64; i++) regWrite(0x3200 + 4 * i, rnd() & 0xffff);
		for (int st = 0; st < 128; st++) {
			const bool mem = st * dspSteps / 128 != (st + 1) * dspSteps / 128;
			const uint32_t w2 = (rnd() & 0x0fff) | (mem ? (rnd() % 2 ? 0x4000u : 0x2000u) : 0u);
			regWrite(0x3400 + 16 * st, rnd() & 0xffff);
			regWrite(0x3404 + 16 * st, rnd() & 0xffff);
			regWrite(0x3408 + 16 * st, w2);
			regWrite(0x340C + 16 * st, rnd() & 0xff80);
		}
	}

	auto setup = [&](bool pcmOnly) {
		loops.clear();
		for (int v = 0; v < nv; v++) {
			int fmt = rnd() % 10 < 6 ? 0 : rnd() % 2 ? 1 : 2;
			if (pcmOnly && fmt == 2) fmt = 0;
			const uint32_t bps2 = fmt == 0 ? 4 : fmt == 1 ? 2 : 1;          // half-bytes a sample
			const uint32_t len = 16 + rnd() % 3000;                             // samples in the loop
			uint32_t sa = 0x40000 + (rnd() % (0x1C0000 - len * 2)) & ~7u;
			const uint32_t lsa = rnd() % 64, lea = lsa + len;
			loops.push_back({sa, sa + (lea * bps2 + 1) / 2 + 16, fmt != 2});
			const uint32_t b = 0x80 * v;
			regWrite(b + 0x04, sa & 0xffff);
			regWrite(b + 0x08, lsa);
			regWrite(b + 0x0C, lea);
			regWrite(b + 0x10, 31);                                             // AR 31, D1R 0, D2R 0
			regWrite(b + 0x14, (15 << 10) | 31);                                // KRS off, DL 0, RR 31
			const uint32_t oct = (uint32_t)(rnd() % 4 + 14) & 15;               // -2 .. +1
			regWrite(b + 0x18, (oct << 11) | (rnd() % 1024));
			regWrite(b + 0x1C, 0);
			regWrite(b + 0x20, 0);
			regWrite(b + 0x24, (15 << 8) | (rnd() % 32));                       // DISDL 15, a random pan
			regWrite(b + 0x28, ((0x58 + rnd() % 0x40) << 8) | 0x20);            // TL 0x58-0x97 (quiet), LPOFF
			regWrite(b + 0x00, (1 << 14) | (1 << 9) | ((uint32_t)fmt << 7) | ((sa >> 16) & 0x7f));   // KYONB, LPCTL
		}
	};
	auto keyAll = [&](bool on) {
		if (!on)                                                                // KYONB off for every voice first
			for (int v = 0; v < nv; v++) regWrite(0x80 * v, (model.reg[0x80 * v] | model.reg[0x80 * v + 1] << 8) & ~(1u << 14));
		waitIdle();                                                             // between two passes
		regWrite(0x00, (1u << 15) | ((model.reg[0] | model.reg[1] << 8) & 0x7fff));   // KYONEX
	};

	long between = 0, collide = 0;
	auto pass = [&]() {                   // until the engine's next pass (compared in onPass)
		const long p0 = passes;
		for (int i = 0; i < 400000 && passes == p0; i++) tick();
	};
	auto loopWord = [&](bool pcmOnly) {
		for (;;) {
			const Loop& l = loops[rnd() % loops.size()];
			if (pcmOnly && !l.pcm) continue;
			return (l.lo >> 3) + rnd() % ((l.hi - l.lo) / 8 + 1);
		}
	};

	for (int phase = 1; phase <= (phase1only ? 1 : 2); phase++) {
		printf("phase %d from pass %ld\n", phase, passes);
		setup(phase == 2);
		keyAll(true);
		for (long s = 0; s < samples; s++) {
			if (phase == 1) pass();
			if (phase == 1 && !nowrites && rnd() % 64 == 0) {
				waitIdle();
				// between passes (the engine has just finished one): a few words of the voices' loops rewritten
				const int n = 1 + rnd() % 8;
				for (int k = 0; k < n; k++) {
					const uint32_t w = loopWord(false);
					foreignWrite(w, ((uint64_t)rnd() << 32) | rnd(), 0xff);
				}
				between += n;
			}
			if (phase == 2) {
				// during the pass to come: a word of a line whose read is in flight (or waits to be issued) rewritten
				const long p0 = passes;
				for (int i = 0; i < 400000 && passes == p0; i++) {
					tick();
#ifdef AW_SND_SDRAM
					// (no cache here: a word of the PCM voices' loops rewritten at any clock, as the SH-4 streams)
					if (fwW < 0 && rnd() % 4096 == 0) {
						const uint32_t w = loopWord(true);
#else
					const auto *r = t->rootp;
					const int n = r->P(u_wcache__DOT__fl_n), isv = r->P(u_wcache__DOT__is_v);
					if (n + isv > 0 && rnd() % 4096 == 0) {
						const int k = (int)(rnd() % (uint32_t)(n + isv));
						const uint32_t line = k < n ? r->P(u_wcache__DOT__fl_a)[k] : r->P(u_wcache__DOT__is_a);
						const uint32_t w = line * LINEW + (rnd() % LINEW);   // (aica_wcache LW: 2^LW words a line)
#endif
						bool inPcm = false;
						for (const Loop& l : loops) if (l.pcm && w * 8 >= l.lo && w * 8 < l.hi) inPcm = true;
						bool inAdpcm = false;
						for (const Loop& l : loops) if (!l.pcm && w * 8 + 8 > l.lo && w * 8 < l.hi) inAdpcm = true;
						if (inPcm && !inAdpcm) { fwW = (int)w; fwV = ((uint64_t)rnd() << 32) | rnd(); fwBe = 0xff; collide++; skip = 24; lastCollide = passes; }
					}
				}
			}
		}
		keyAll(false);
		skip = 0;
		for (int k = 0; k < 20000; k++) {                                       // until every voice is silent
			pass();
			bool any = false;
			for (int v = 0; v < 64; v++) any = any || model.v[v].enabled;
			if (!any) break;
		}
	}
	// Phase 3, key events at any clock (the ARM writes KYONEX whenever its driver runs, not between passes): each round
	// keys every voice on, or off, by one KYONEX at a random clock; the outputs are not compared from here on (the engine
	// takes an event when the voice next comes up, the model at once: a sample apart). After 400 quiet passes (the
	// releases over) the voices playing must be the model's: a lost key-off leaves a voice looping (the held notes the
	// owner heard at the end of a song, 2026-12-02), a lost key-on a voice silent.
	long keyBad = 0, keyEvents = 0;
	if (keyRounds && !phase1only) {
		printf("phase 3 from pass %ld\n", passes);
		setup(true);
		keyAll(true);
		skip = 1 << 30;
		for (long r = 0; r < keyRounds; r++) {
			// all on, or all off (alternating), by one KYONEX at a random clock: it is the last event for a while, so a
			// lost one is not made good by the next (each KYONEX applies every voice's KYONB)
			const uint32_t on = (r & 1) ? 0u : 1u;
			for (int v = 0; v < nv; v++) {
				const uint32_t r0 = (uint32_t)(model.reg[0x80 * v] | model.reg[0x80 * v + 1] << 8) & ~(3u << 14);
				regWrite(0x80 * v, r0 | (on << 14));
			}
			const int d = (int)(rnd() % 1900);
			for (int i = 0; i < d; i++) tick();
			regWrite(0x00, (1u << 15) | ((model.reg[0] | model.reg[1] << 8) & 0x7fff));
			keyEvents++;
			for (int k = 0; k < 400; k++) pass();
			const uint64_t env = t->rootp->P(u_voices__DOT__env);
			int off = 0;
			for (int v = 0; v < 64; v++)
				if (model.v[v].enabled != (bool)((env >> v) & 1)) {
					if (keyBad < 8) printf("round %ld: voice %d %s in the engine, %s in the model\n", r, v,
										   (env >> v) & 1 ? "playing" : "silent", model.v[v].enabled ? "playing" : "silent");
					keyBad++; off++;
				}
			if (off) {                                   // in step again: everything off, between passes
				keyAll(false);
				for (int k = 0; k < 20000; k++) {
					pass();
					bool any = false;
					for (int v = 0; v < 64; v++) any = any || model.v[v].enabled;
					if (!any) break;
				}
				keyAll(true);
			}
		}
		printf("phase 3: %ld KYONEX writes at random clocks, %ld voices ended in the wrong state\n", keyEvents, keyBad);
	}
	if (keyBad) bad += keyBad;
#ifdef AW_DSP
	if (dspSteps) {
		printf("DSP: %d ring-buffer steps a sample, %ld runs, %ld started late, %ld samples found it a sample behind\n", dspSteps, dspRuns, dspLate, dspMissed);
		printf("EFREG mixer: %ld passes checked, %ld wrong\n", efChecked, efBad);
		if (dspMissed || efBad || !efChecked) bad++;
	}
#endif
	printf("%s: %ld passes, %ld compared, %ld differ (%ld skipped after collisions); %ld words rewritten between passes, "
		   "%ld while their line was filled; %llu DDR3 reads, %llu clocks (%.0f a pass); the voices' pass %.0f clocks, longest %llu\n", bad ? "FAIL" : "PASS", passes,
		   compared, bad, skipped, between, collide, (unsigned long long)ddrReads, (unsigned long long)clk,
		   (double)clk / (passes ? passes : 1), passN ? (double)passLen / passN : 0.0, (unsigned long long)passMax);
#ifdef AW_SND_SDRAM
	printf("SDRAM (the reads above are the voices'): ACTIVE %llu, READ %llu, WRITE %llu, REFRESH %llu, %llu timing errors%s%s\n",
		   (unsigned long long)sdm.nAct, (unsigned long long)sdm.nRd, (unsigned long long)sdm.nWr, (unsigned long long)sdm.nRef,
		   (unsigned long long)sdm.errors, sdm.errors ? ", the first: " : "", sdm.errors ? sdm.firstErr.c_str() : "");
	if (sdm.errors) bad++;
#endif
	delete t;
	return bad ? 1 : 0;
}

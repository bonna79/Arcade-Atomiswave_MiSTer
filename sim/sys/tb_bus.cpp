// tb_bus.cpp: the CPU's bus from its own clock to the system's (rtl/cpu_bridge.sv, rtl/aw_bus.sv, the DDR3 arbiter,
// rtl/fsca_unit.sv). A random stream of transactions as sh4_cache.sv makes them (single reads and writes of each size,
// line reads, line writes) at every region of the address map, the two clocks at 72 and 81 MHz (or as given), checked
// against a model: what reads return (DDR3-backed areas through their mapping, the 32-bit video path's bank interleave,
// mirrors, the BIOS read only, a register stub, FSCA's sine within 2^-20, nothing elsewhere), what reaches the TA FIFO
// and in what order, what the register devices are given, and what ends up in DDR3.
// Build and run: run_bus.sh [transactions] [cpu period ps] [system period ps]
#include "Vtb_bus_top.h"
#include "verilated.h"
#include "ddr3port.h"
#ifdef AW_MAIN_SDRAM
#include "sdram_model.h"
static SdramModel sdm;                  // main RAM (rtl/sdram_main.sv), from MAIN on
#endif
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <vector>

typedef uint32_t u32;
typedef uint64_t u64;
static Vtb_bus_top *t;
static Ddr3Port ddr;
static Ddr3Port sh;                     // the model's own copy of the memory
static int checks, fails;
static u64 tps, sysClocks;
static u64 pCpu = 13889, pSys = 12346, nextCpu, nextSys;

static uint32_t rng = 4242;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static const u64 W0 = 0x20000000;
static const u64 MAIN = 0x38000000, VRAM = 0x39000000, SND = 0x39800000, BIOS = 0x39A00000, SRAM = 0x39A20000;

static void fail(const char *fmt, u32 a, u32 b, u32 c)
{
	fails++;
	if (fails < 20) { printf("  FAIL "); printf(fmt, a, b, c); printf("\n"); }
}

// ---------------------------------------------------------------- the model
static bool lm0, lm1;
enum Kind { K_NONE, K_DDR, K_ROM, K_REG, K_TA, K_YUV, K_FSCA };
// where a byte of the CPU's address space is: kind, and for DDR3 the byte address in the window
static Kind where(u32 a, u64 &ba, int &dev)
{
	a &= 0x1fffffff;
	dev = -1;
	const u32 area = a >> 26;
	if (area == 0)
	{
		const u32 o = a & 0x1ffffff;
		if (o >= 0x5f6800 && o < 0x5f8000) { dev = (o >> 8) == 0x5f70 ? 1 : 0; return K_REG; }
		if (o >= 0x5f8000 && o < 0x5fa000) { dev = 2; return K_REG; }
		if (o >= 0x600000 && o < 0x600800) { dev = 3; return K_REG; }
		if (o >= 0x700000 && o < 0x708000) { dev = 4; return K_REG; }
		if (o >= 0x710000 && o < 0x710010) { dev = 5; return K_REG; }
		if (o < 0x200000) { ba = BIOS + (o & 0x1ffff); return K_ROM; }
		if (o < 0x400000) { ba = SRAM + (o & 0x1ffff); return K_DDR; }
		if (o >= 0x800000 && o < 0x1000000) { ba = SND + (o & 0x1fffff); return K_DDR; }
		return K_NONE;
	}
	auto map32 = [](u32 o) { o &= 0x7fffff; return (o & 3) | ((o & 0x3ffffc) << 1) | (((o >> 22) & 1) << 2); };
	if (area == 1) { ba = VRAM + ((a & 0x1000000) ? map32(a) : (a & 0x7fffff)); return K_DDR; }
	if (area == 3) { ba = MAIN + (a & 0xffffff); return K_DDR; }
	if (area == 4)
	{
		if (!(a & 0x1000000)) return (a & 0x800000) ? K_YUV : K_TA;
		const bool p64 = (a & 0x2000000) ? !lm1 : !lm0;
		ba = VRAM + (p64 ? (a & 0x7fffff) : map32(a));
		return K_DDR;
	}
	if (area == 6) return K_FSCA;
	return K_NONE;
}
static std::vector<u32> rfm(6144);
static u32 ridx(int dev, u32 a) { return dev * 1024 + (((a >> 2) & 0x3ff) ^ ((a >> 12) & 0xf)); }
static u32 modelRead(u32 a)                 // the aligned longword
{
	a &= ~3u;
	u64 ba; int dev;
	switch (where(a, ba, dev))
	{
	case K_DDR: case K_ROM: return sh.rd32(ba);
	case K_REG: return rfm[ridx(dev, a)];
	default: return 0;
	}
}
static std::deque<u32> taWant;
static u32 lastFsca;
static bool modelWrite(u32 a, u32 d, u32 strb)   // false: a register write (checked when the stub sees it)
{
	u64 ba; int dev;
	switch (where(a & ~3u, ba, dev))
	{
	case K_DDR: for (int i = 0; i < 4; i++) if (strb >> i & 1) sh.wr8(ba + i, (uint8_t)(d >> (8 * i))); return true;
	case K_REG: { u32 &r = rfm[ridx(dev, a)]; for (int i = 0; i < 4; i++) if (strb >> i & 1) r = (r & ~(0xffu << (8 * i))) | (d & (0xffu << (8 * i))); return false; }
	case K_TA: taWant.push_back(d); return true;
	default: return true;
	}
}

// ---------------------------------------------------------------- clocks
static std::deque<u32> taGot;
static int taReadyPct = 80;
// another master's write (the second-level cache's l2_inv): 8 bytes straight into DDR3 and the model, in pokeIn clocks
static int pokeIn = -1, pokeRun, l2mode;   // pokeRun: more words after it, one a clock (a burst)
static u64 pokeAt, nPokes;
static void sysEdge()
{
	t->l2_inv = 0;
	if (pokeIn >= 0 && pokeIn-- == 0)
	{
		const u32 lo = rnd(), hi = rnd();
#ifdef AW_MAIN_SDRAM
		if (pokeAt >= MAIN && pokeAt < MAIN + 0x1000000)
			for (int i = 0; i < 8; i++) sdm.setByte((u32)(pokeAt - MAIN) + i, (uint8_t)((i < 4 ? lo : hi) >> (8 * (i & 3))));
		else
#endif
		{ ddr.wr32(pokeAt, lo); ddr.wr32(pokeAt + 4, hi); }
		sh.wr32(pokeAt, lo); sh.wr32(pokeAt + 4, hi);
		t->l2_inv = 1; t->l2_inv_word = (u32)((pokeAt - W0) >> 3); nPokes++;
		if (pokeRun > 0) { pokeRun--; pokeAt += 8; pokeIn = 0; }
	}
	ddr.before();
	t->ddr_busy = ddr.busy; t->ddr_dout_ready = ddr.doutReady; t->ddr_dout = ddr.dout;
	t->tw_ready = (int)(rnd() % 100) < taReadyPct;
	t->clk = 0; t->eval();
	if (t->tw_valid && t->tw_ready) taGot.push_back(t->tw_data);
	ddr.after(t->ddr_rd, t->ddr_we, t->ddr_addr, t->ddr_burst, t->ddr_din, t->ddr_be);
	t->clk = 1; t->eval();
#ifdef AW_MAIN_SDRAM
	t->sd_dq_i = sdm.edge(t->sd_cmd, t->sd_ba, t->sd_a, t->sd_dq_o, t->sd_dq_oe);
#endif
	sysClocks++;
}
// run until the next CPU rising edge, doing the system's edges in between; then the caller sets inputs and calls
// cpuEdge(), which makes the CPU's rising edge
static void untilCpu()
{
	while (nextSys <= nextCpu) { tps = nextSys; sysEdge(); nextSys += pSys; }
}
static void cpuEdge()
{
	t->clk_cpu = 0; t->eval();
	tps = nextCpu;
	t->clk_cpu = 1; t->eval();
	nextCpu += pCpu;
}
// one CPU clock: inputs set by the caller beforehand; returns what the CPU side saw before the edge
static void cpuClock()
{
	untilCpu();
	t->clk_cpu = 0; t->eval();
	cpuEdge();
}

// ---------------------------------------------------------------- transactions on the CPU's side
static u64 nTrans, nBeats;
static void putReq(bool wr, int size, bool burst, u32 addr, u32 data, u32 strb)
{
	t->req_valid = 1; t->req_write = wr; t->req_size = size; t->req_burst = burst; t->req_addr = addr;
	t->req_wdata = data; t->req_wstrb = strb;
	for (int n = 0; ; n++)
	{
		untilCpu();
		t->clk_cpu = 0; t->eval();
		const bool ok = t->req_ready;
		cpuEdge();
		if (ok) break;
		if (n > 100000) { fail("request never taken at %08X%s%s", addr, 0, 0); exit(1); }
	}
	t->req_valid = 0;
	// a gap now and then long enough for the second-level cache to start something of its own (reading on)
	int gap = rnd() % 3; if (rnd() % 8 == 0) gap += 4 + rnd() % 16;
	for (int g = gap; g > 0; g--) cpuClock();
}
static bool rspTwo; static u32 rspD2; static u64 nPairs;
static u32 getRsp()
{
	t->rsp_ready = 1;
	for (int n = 0; ; n++)
	{
		untilCpu();
		t->clk_cpu = 0; t->eval();
		const bool v = t->rsp_valid;
		const u32 d = t->rsp_rdata;
		rspTwo = t->rsp_two; rspD2 = t->rsp_rdata2;
		const bool rdy = (rnd() % 4) != 0;
		t->rsp_ready = rdy;
		t->eval();
		cpuEdge();
		if (v && rdy) { t->rsp_ready = 0; return d; }
		if (n > 200000) { fail("no answer%s%s%s", 0, 0, 0); exit(1); }
	}
}

static void checkRead(u32 a, u32 got, u32 want, const char *what)
{
	checks++;
	if (got != want) { fails++; if (fails < 20) printf("  FAIL %s read at %08X: got %08X, want %08X\n", what, a, got, want); }
}

static u32 pickAddr()
{
	// l2mode: a third walk down through main RAM a line at a time (a backward copy: the second-level cache reads the
	// eight lines below), from a new start now and then
	static u32 walk = 0x8C100000;
	static int wdir = -32;              // the walk's direction: down (reading down) or up (reading on)
	if (l2mode && (int)(rnd() % 3) < (l2mode == 2 ? 2 : 1))   // (mode 2: two thirds walk)
	{
		if (rnd() % 200 == 0) { walk = 0x8C000000 | (rnd() & 0xffffe0); wdir = (rnd() & 1) ? 32 : -32; }
		walk = ((walk + wdir) & 0x00ffffe0) | 0x8C000000;
		return walk | (rnd() & 0x1c);
	}
	// l2mode: half of the rest in a few lines of main RAM, under four tags and the mirrors
	if (l2mode && (rnd() & 1)) return ((rnd() & 1) ? 0x8C000000 : 0xAC000000) | ((rnd() & 3) << 24) | ((rnd() % 3 == 0) << 17) | (rnd() & 0x1ff) | ((rnd() % 9 == 0) << 23);
	switch (rnd() % 12)
	{
	case 0: return 0x8C000000 | (rnd() & 0xffffff);                       // main RAM, cached
	case 1: return 0xAC000000 | (rnd() & 0x3ffffff);                      // main RAM and mirrors
	case 2: return 0xA4000000 | (rnd() & 0xfffff) | ((rnd() & 1) << 25);  // video, 64-bit path
	case 3: return 0xA5000000 | (rnd() & 0x7fffff) | ((rnd() & 1) << 25); // video, 32-bit path
	case 4: return 0xA0800000 | (rnd() & 0x7fffff);                       // sound RAM
	case 5: return 0xA0000000 | (rnd() & 0x1fffff);                       // BIOS
	case 6: return 0xA0200000 | (rnd() & 0x1ffff);                        // SRAM
	case 7: { static const u32 r[] = { 0x5f6800, 0x5f7000, 0x5f8000, 0x600280, 0x700000, 0x710000 };
	          const int i = rnd() % 6; const u32 span[] = { 0x1800, 0x100, 0x2000, 0x80, 0x8000, 0x10 };
	          return 0xA0000000 | r[i] | (rnd() % span[i]); }
	case 8: return 0xB0000000 | (rnd() & 0x7fffe0);                       // TA
	case 9: return 0xB1000000 | (rnd() & 0x7fffff) | ((rnd() & 1) << 25); // texture path
	case 10: return 0xA0300000 + (rnd() & 0xffff) * 0 + 0x100000;         // nothing (0x00400000)
	default: return 0xB8000000 | ((rnd() & 0xffff) << 2);                 // FSCA
	}
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	const int n = argc > 1 ? atoi(argv[1]) : 20000;
	if (argc > 2) pCpu = atoi(argv[2]);
	if (argc > 3) pSys = atoi(argv[3]);
	if (argc > 4) l2mode = atoi(argv[4]);
	t = new Vtb_bus_top;
#ifdef AW_MAIN_SDRAM
	sdm.clear();                        // as the DDR3 model: zeros until written
	sdm.refMax = 632;
#endif
	// DDR3 and the BIOS with a pattern
	for (u64 a = 0; a < 0x20000; a += 4) { ddr.wr32(BIOS + a, (u32)(a * 0x01000193u) ^ 0xB105B105u); sh.wr32(BIOS + a, (u32)(a * 0x01000193u) ^ 0xB105B105u); }
	nextCpu = pCpu; nextSys = pSys;
	t->rst = 1; t->rlat = 0;
	for (int i = 0; i < 20; i++) cpuClock();
	t->rst = 0;
	// the bridge holds the CPU in reset for 15 system clocks and a few of its own after (rst_cpu_n): the CPU issues
	// nothing before
	for (int i = 0; i < 100; i++) cpuClock();

	u64 rdS = 0, wrS = 0, rdL = 0, wrL = 0, fsca = 0;
	for (int k = 0; k < n; k++)
	{
		if (k % 500 == 0)
		{
			// SB_LMMODE0/1 are set here straight on the bus's inputs, where the chip has them as registers written in
			// order with the rest: first a read, whose answer comes after every (posted) write before it is done
			if (k) { putReq(false, 2, false, 0xA0000000, 0, 0); getRsp(); }     // through the bridge
			lm0 = rnd() & 1; lm1 = rnd() & 1;
			t->lmmode0 = lm0; t->lmmode1 = lm1;
			t->rlat = rnd() % 6;
			ddr.busyPct = rnd() % 30; ddr.lat = 4 + rnd() % 30;
			taReadyPct = 30 + rnd() % 70;
		}
		u32 a = pickAddr();
		u64 ba; int dev;
		const Kind kd = where(a, ba, dev);
		if (l2mode && kd == K_DDR && (a & 0x1c000000) == 0x0c000000 && rnd() % 96 == 0)
		{
			// another master writes this line: either with nothing of the CPU's under way (a read first: its answer
			// comes after every posted write), or while the CPU reads the line (what that read gives is not checked)
			putReq(false, 2, false, 0xA0000000, 0, 0); getRsp();     // through the bridge (the BIOS: never from the cache)
			pokeAt = ba & ~7ull;
			pokeRun = (rnd() % 3 == 0) ? (int)(rnd() % 24) : 0;
			if (rnd() & 1)
			{
				pokeIn = 0; cpuClock(); cpuClock();
				while (pokeIn >= 0) cpuClock();
				// the token reaches the cache: it comes with the answers, in order, so the CPU learns that the write is
				// done by an answer that is behind it (here a read through the bridge; lines read ahead may still be
				// arriving in front of both)
				{ const u64 s0 = sysClocks; while (sysClocks < s0 + 4) cpuClock(); }
				putReq(false, 2, false, 0xA0000000, 0, 0); getRsp();
				for (int j = 0; j < 8; j++) cpuClock();
			}
			else
			{
				const bool line = rnd() & 1;
				pokeIn = rnd() % 60;
				putReq(false, 2, line, a & ~3u, 0, 0);
				for (int j = 0; j < (line ? 8 : 1); j++) getRsp();
				while (pokeIn >= 0) cpuClock();
				// the token reaches the cache: it comes with the answers, in order, so the CPU learns that the write is
				// done by an answer that is behind it (here a read through the bridge; lines read ahead may still be
				// arriving in front of both)
				{ const u64 s0 = sysClocks; while (sysClocks < s0 + 4) cpuClock(); }
				putReq(false, 2, false, 0xA0000000, 0, 0); getRsp();
				for (int j = 0; j < 8; j++) cpuClock();
			}
		}
		if (l2mode && rnd() % 24 == 0)
		{
			// reading on and down against another master's write: the cache reads a set's tags before it writes them
			// back with a new line's, so a token for the other line of that set must not fall in between. w: that line,
			// here and written by the other; x: the line whose read makes the cache read on (x is here, x + 1 is not) or
			// down (the line after x was the last fill's first)
			auto rdLine = [&](u32 la) {
				putReq(false, 2, true, la, 0, 0);
				for (int j = 0; j < 8; j++) { const u32 d = getRsp(); checkRead(la + 4 * j, d, modelRead(la + 4 * j), "line by a write"); }
			};
			auto wait = [&](int c) { for (int j = 0; j < c; j++) cpuClock(); };
			const bool down = rnd() & 1;
			const u32 x = 0x8C000000 | ((rnd() % 0x70000 + 16) << 5);
			const u32 w = (down ? x - 7 * 32 : x + 32) ^ ((1 + rnd() % 7) << 16);
			if (!down)
			{
				for (int j = 0; j < 8; j++) { const u32 d = rnd(); modelWrite(x + 4 * j, d, 0xf); putReq(true, 2, true, x + 4 * j, d, 0xf); }
				getRsp();
			}
			rdLine(w); wait(200);
			if (down) { rdLine(x + 32); wait(200); }
			u64 wb; int wd;
			where(w, wb, wd);
			pokeAt = wb & ~7ull; pokeRun = 0; pokeIn = rnd() % 10;
			wait(rnd() % 40);
			rdLine(x);
			while (pokeIn >= 0) cpuClock();
			{ const u64 s0 = sysClocks; while (sysClocks < s0 + 4) cpuClock(); }
			putReq(false, 2, false, 0xA0000000, 0, 0); getRsp();
			wait(200);
			rdLine(w);
		}
		const bool cacheable = kd == K_DDR || kd == K_ROM || kd == K_TA || kd == K_YUV;
		const int op = rnd() % 4;
		nTrans++;
		if (op == 0 && cacheable && kd != K_TA && kd != K_YUV)
		{	// line read
			const u32 la = a & ~3u;
			// the CPU's cache may take pairs (an operand fill): a line the second-level cache has then comes in four
			// beats, the pair with the asked longword first; one it has not comes as ever
			const bool pairs = l2mode && (rnd() & 1);
			t->req_pairs = pairs;
			putReq(false, 2, true, la, 0, 0);
			t->req_pairs = 0;
			for (int j = 0; j < 8; j++)
			{
				const u32 d = getRsp();
				if (rspTwo)
				{
					if (!pairs || (j & 1)) { fail("a pair not asked for or out of step at %08X%s%s", la, 0, 0); break; }
					const u32 pa = (la & ~31u) | ((((la >> 3) & 3) + j / 2) & 3) << 3;
					checkRead(pa, d, modelRead(pa), "line pair even");
					checkRead(pa + 4, rspD2, modelRead(pa + 4), "line pair odd");
					j++; nPairs++;
					continue;
				}
				const u32 wa = (la & ~31u) | ((la + 4 * j) & 31);
				checkRead(wa, d, modelRead(wa), "line");
			}
			rdL++;
		}
		else if (op == 1 && cacheable)
		{	// line write: the 8 beats in order from the line's start
			const u32 la = a & ~31u;
			for (int j = 0; j < 8; j++)
			{
				const u32 d = rnd(), s = (kd == K_TA) ? 0xf : (rnd() % 5 ? 0xf : rnd() & 0xf);
				if (kd != K_ROM) modelWrite(la + 4 * j, d, s);
				putReq(true, 2, true, la + 4 * j, d, s);
			}
			getRsp();
			wrL++;
		}
		else if (op == 2 && kd != K_FSCA)
		{	// single write
			const int size = rnd() % 3;
			a &= ~((1u << size) - 1);
			const u32 strb = ((1u << (1 << size)) - 1) << (a & 3);
			const u32 d = rnd();
			if (kd != K_ROM && kd != K_REG) modelWrite(a, d, strb);
			if (kd == K_REG) modelWrite(a, d, strb);
			putReq(true, size, false, a, d, strb);
			getRsp();
			wrS++;
		}
		else
		{	// single read
			const int size = rnd() % 3;
			a &= ~((1u << size) - 1);
			putReq(false, size, false, a, 0, 0);
			const u32 got = getRsp();
			if (kd == K_FSCA)
			{
				const u32 i = (a >> 2) & 0xffff;
				float f; memcpy(&f, &got, 4);
				const double want = sin(i * 2 * M_PI / 65536);
				checks++;
				const bool signOk = (i == 0x8000) ? got == 0x80000000u : (i == 0) ? got == 0 : true;
				if (fabs(f - want) > 1.0 / (1 << 20) || !signOk)
				{ fail("FSCA %04X: %08X (want about %08X)", i, got, 0); printf("    %.9f vs %.9f\n", f, want); }
				fsca++;
			}
			else checkRead(a, got, modelRead(a), "single");
			rdS++;
		}
	}
	putReq(false, 2, false, 0xA0000000, 0, 0); getRsp();     // its answer comes after every posted write is done
	printf("pair beats %llu\n", (unsigned long long)nPairs);
	for (int i = 0; i < 400; i++) cpuClock();
	// what reached the TA
	checks++;
	if (taGot.size() != taWant.size()) fail("TA words: %u (want %u)%s", (u32)taGot.size(), (u32)taWant.size(), 0);
	for (size_t i = 0; i < taGot.size() && i < taWant.size(); i++)
		if (taGot[i] != taWant[i]) { fail("TA word %u: %08X (want %08X)", (u32)i, taGot[i], taWant[i]); break; }
	// DDR3 against the model's copy, every word the model touched
	{
		int bad = 0;
		for (auto &pg : sh.pages)
			for (u32 i = 0; i < (1u << 16); i++)
			{
				const u32 wa = (pg.first << 16) | i;
				uint64_t got = ddr.word(wa);
#ifdef AW_MAIN_SDRAM
				if ((u64)wa * 8 >= MAIN && (u64)wa * 8 < MAIN + 0x1000000)
				{
					got = 0;
					for (int b = 7; b >= 0; b--) got = got << 8 | sdm.byte((u32)((u64)wa * 8 - MAIN) + b);
				}
#endif
				if (pg.second[i] != got && bad++ < 5)
					printf("  FAIL DDR3 byte %08X: %016llX (want %016llX)\n", wa * 8, (unsigned long long)got,
						(unsigned long long)pg.second[i]);
			}
		checks++; if (bad) fails++;
	}
	printf("%s: %d of %d checks; %llu transactions (%llu single reads, %llu single writes, %llu line reads, %llu line writes,"
		" %llu FSCA), %zu TA words, %llu system clocks, %llu foreign writes\n", fails ? "FAIL" : "PASS", checks - fails, checks,
		(unsigned long long)nTrans, (unsigned long long)rdS, (unsigned long long)wrS, (unsigned long long)rdL,
		(unsigned long long)wrL, (unsigned long long)fsca, taGot.size(), (unsigned long long)sysClocks, (unsigned long long)nPokes);
	delete t;
	return fails ? 1 : 0;
}

// tb_asdram.cpp: rtl/aica_sdram.sv (sound RAM in the SDRAM module) against the chip model (sim/common/sdram_model.h,
// single-word mode): random traffic from its three kinds of clients at once, each as the real one behaves,
//   the voices: a byte or a word, the request held until the answer and at times a clock past it; often two reads a
//               clock or two apart (a voice's two samples), then a pause
//   the ARM:    aligned 32-bit reads and writes with byte enables, and runs of four 64-bit reads (a cache line)
//   two beat ports: bursts of 1 to 8 beats read or written as the DDR3 arbiter's masters do, a write's beats with
//               gaps, at times cut short by a flush
// A shadow of sound RAM follows the accesses in the order the controller starts them (its dbg strobes): every answer
// is compared with it, and at the end the chip's memory is. The model checks the chip's timing and protocol.
// Arguments: [clocks] [seed] [-busyarm]  (-busyarm: the ARM asks without a pause, for the voices' worst waits)
#include "Vaica_sdram.h"
#include "verilated.h"
#include "sdram_model.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <deque>
typedef uint64_t u64; typedef uint32_t u32; typedef uint16_t u16; typedef uint8_t u8;
static u64 rs = 0x243F6A8885A308D3ull;
static u32 rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (u32)(rs >> 20); }
static SdramModel sd;
static std::vector<u16> sh;             // the shadow: sound RAM's halfwords
static u64 errors = 0;
static void bad(const char *what, u64 clk, u64 got, u64 want)
{
	if (errors++ < 12) printf("  %s at clock %llu: %016llX, want %016llX\n", what, (unsigned long long)clk, (unsigned long long)got, (unsigned long long)want);
}
static u64 shq(u32 hw, int n) { u64 v = 0; for (int i = 0; i < n; i++) v |= (u64)sh[(hw + i) & 0xFFFFF] << (16 * i); return v; }
static void shw(u32 hw, int n, u64 d, u32 be)
{
	for (int i = 0; i < n; i++)
	{
		u16 &m = sh[(hw + i) & 0xFFFFF];
		const u16 w = (u16)(d >> (16 * i));
		if (be >> (2 * i) & 1) m = (u16)((m & 0xFF00) | (w & 0x00FF));
		if (be >> (2 * i) & 2) m = (u16)((m & 0x00FF) | (w & 0xFF00));
	}
}
int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	u64 N = 4000000; bool busyArm = false;
	int pos = 0;
	for (int i = 1; i < argc; i++)
	{
		if (!strcmp(argv[i], "-busyarm")) busyArm = true;
		else if (pos == 0) { N = strtoull(argv[i], 0, 0); pos++; }
		else if (pos == 1) { rs ^= strtoull(argv[i], 0, 0) * 0x9E3779B97F4A7C15ull; pos++; }
	}
	sd.bl = 1;
	sh.resize(1 << 20);
	for (u32 h = 0; h < (1u << 20); h++) sh[h] = sd.mem[sd.idx(0, (int)(h >> 9), (int)(h & 511))];
	Vaica_sdram *t = new Vaica_sdram;
	u16 dq_next = 0;
	// the voices
	int vst = 0, vgap = 20, vpair = 0; u32 vaddr = 0; bool vbyte = false; u64 vwant = 0, vt0 = 0; bool vwv = false;
	u64 vreads = 0, vlat = 0, vmax = 0;
	// the ARM
	int ast = 0, agap = 5, afill = 0; u32 aaddr = 0, awd = 0, abe = 0; bool awe = false, an4 = false; u64 awant = 0; bool awv = false;
	u64 areads = 0, awrites = 0, afills = 0, vhits = 0;
	// the beat ports
	struct Port { int st = 0, gap = 10, n = 0, i = 0, got = 0; u32 a = 0; bool wr = false, flush = false; std::deque<u64> want; std::deque<std::pair<u64, u32>> pend; u32 wa = 0, ra = 0; int rstart = 0; u64 d = 0; u32 be = 0; int wgap = 0; } P[2];
	int bport = -1;                     // the port whose burst the controller holds
	std::deque<int> order;              // the ports' bursts in the order they were taken
	u64 brd = 0, bwr = 0, bfl = 0;
	t->rst = 1; t->clk = 0; t->eval();
	for (int i = 0; i < 4; i++) { t->clk = 1; t->eval(); t->clk = 0; t->eval(); dq_next = sd.edge(t->sd_cmd, t->sd_ba, t->sd_a, t->sd_dq_o, t->sd_dq_oe); }
	t->rst = 0;
	for (u64 c = 0; c < N; c++)
	{
		const bool closing = c + 3000 > N;      // no new requests near the end: everything in flight finishes
		// ---- the clients' inputs for this clock (from the outputs seen after the last edge)
		// voices
		if (vst == 0) { if (vgap > 0) vgap--; else if (!closing) {
			// (a voice's second read: mostly the sample after the first's, as the fetch reads them)
			if (vpair >= 1 && (rnd() & 7)) vaddr = (vaddr + (vbyte ? rnd() % 3 : 2 * (rnd() % 3))) & 0x1FFFFF;
			else { vaddr = rnd() & 0x1FFFFF; vbyte = rnd() & 1; if (!vbyte) vaddr &= ~1u; if ((rnd() & 7) == 0) vaddr |= 0x3FC; }
			vst = 1; vt0 = c; } }
		t->v_req = vst == 1 || vst == 2; t->v_addr = vaddr; t->v_byte = vbyte;
		// the ARM
		if (ast == 0)
		{
			if (agap > 0) agap--;
			else if (!closing)
			{
				if (afill) { aaddr = (aaddr & ~0x1Fu) | ((4 - afill) << 3); an4 = true; awe = false; }
				else
				{
					const u32 k = rnd() % 16;
					aaddr = rnd() & 0x1FFFFC;
					if ((rnd() & 3) == 0) aaddr = ((vaddr & 0x1FFFFC) ^ ((rnd() & 3) << 2)) + ((rnd() & 1) << 2);    // near the voices' reads
					an4 = false; awe = k < 5; awd = rnd() << 12 ^ rnd(); abe = (rnd() & 3) ? 15 : (rnd() & 15);
					if (k == 15) { afill = 4; aaddr &= ~0x1Fu; an4 = true; awe = false; afills++; }
				}
				ast = 1;
			}
		}
		t->a_req = ast == 1; t->a_we = awe; t->a_n4 = an4; t->a_addr = aaddr >> 2; t->a_wdata = awd; t->a_be = abe;
		// the beat ports
		for (int k = 0; k < 2; k++)
		{
			Port &p = P[k];
			if (p.st == 0)
			{
				if (p.gap > 0) p.gap--;
				else if (!closing)
				{
					p.n = 1 + rnd() % 8; p.i = 0; p.got = 0; p.wr = rnd() & 1;
					p.a = rnd() & 0x3FFFF; if (p.a + p.n > 0x40000) p.a = 0x40000 - p.n;
					if ((rnd() & 7) == 0) p.a = (aaddr >> 3) & 0x3FFFF, p.n = 1;
					p.flush = false; p.wgap = 0;
					p.d = (u64)rnd() << 40 ^ (u64)rnd() << 20 ^ rnd(); p.be = (rnd() & 3) ? 255 : (rnd() & 255);
					p.st = p.wr ? 2 : 1;
				}
			}
			t->p_rd = (t->p_rd & ~(1 << k)) | ((p.st == 1) << k);
			const bool we = p.st == 2 && p.wgap == 0;
			t->p_we = (t->p_we & ~(1 << k)) | (we << k);
			// (the two ports' buses are packed: port k's field above port k - 1's)
			t->p_addr = (t->p_addr & ~((u64)0x3FFFF << (18 * k))) | ((u64)p.a << (18 * k));
			t->p_burst = (u16)((t->p_burst & ~(0xFF << (8 * k))) | (p.n << (8 * k)));
			t->p_wdata[2 * k] = (u32)p.d; t->p_wdata[2 * k + 1] = (u32)(p.d >> 32);
			t->p_be = (u16)((t->p_be & ~(0xFF << (8 * k))) | (p.be << (8 * k)));
			t->p_flush = (t->p_flush & ~(1 << k)) | (p.flush << k);
		}
		t->sd_dq_i = dq_next;
		t->eval();
		// ---- what this edge takes (combinational outputs with these inputs)
		const int busy = t->p_busy;
		bool took[2] = { false, false };
		for (int k = 0; k < 2; k++)
		{
			Port &p = P[k];
			if (p.st == 1 && !(busy >> k & 1)) { took[k] = true; }
			if (p.st == 2 && p.wgap == 0 && !p.flush && !(busy >> k & 1)) { took[k] = true; }
		}
		t->clk = 1; t->eval();
		dq_next = sd.edge(t->sd_cmd, t->sd_ba, t->sd_a, t->sd_dq_o, t->sd_dq_oe);
		// ---- after the edge
		// the access started (dbg, a clock after its ACTIVE was decided: nothing else starts in between)
		// (a read answered from the kept pair: the shadow's word now, before a write started at this same edge)
		if (t->dbg & 9) { vwant = vbyte ? ((sh[vaddr >> 1] >> ((vaddr & 1) * 8)) & 0xFF) : sh[vaddr >> 1]; vwv = true; }
		if (t->dbg & 8) vhits++;
		if (t->dbg & 2)
		{
			if (awe) { shw((aaddr >> 2) << 1, 2, awd, abe); awrites++; }
			else { awant = shq((aaddr >> 2) << 1, an4 ? 4 : 2); awv = true; areads++; }
		}
		if (t->dbg & 4)
		{
			if (order.empty()) { bad("a beat access with no burst taken", c, 0, 0); }
			else
			{
				Port &p = P[order.front()];
				if (p.wr)
				{
					if (p.pend.empty()) bad("a write beat issued that was not taken", c, 0, 0);
					else { shw(p.wa << 2, 4, p.pend.front().first, p.pend.front().second); p.pend.pop_front(); p.wa++; bwr++; }
				}
				else { p.want.push_back(shq(p.ra << 2, 4)); p.ra++; p.rstart++; brd++; }
			}
		}
		// the voices' answer
		if (t->v_ack)
		{
			if (vst != 1) bad("a voice answer nobody waits for", c, t->v_data, 0);
			else
			{
				if (!vwv || t->v_data != vwant) bad("voice read", c, t->v_data, vwant);
				vwv = false; vreads++; const u64 l = c - vt0 + 1; vlat += l; if (l > vmax && vt0 > 400) vmax = l;   // (not the one waiting for the chip's start)
				vst = (rnd() & 1) ? 2 : 3;      // the request a clock past the answer, or dropped with it
			}
		}
		else if (vst == 2) vst = 3;
		if (vst == 3)
		{
			vst = 0;
			// the voice's second read, soon after (or later, when something may have been written in between), and more
			if (vpair < 4 && (rnd() & 3)) { vpair++; vgap = (rnd() & 3) ? rnd() % 3 : rnd() % 60; }
			else { vpair = 0; vgap = 2 + rnd() % ((rnd() & 15) ? 12 : 400); }
		}
		// the ARM's
		if (t->a_ack)
		{
			if (ast != 1) bad("an ARM answer nobody waits for", c, 0, 0);
			else
			{
				if (!awe)
				{
					const u64 got = an4 ? t->a_rdata : (t->a_rdata & 0xFFFFFFFFull);
					if (!awv || got != awant) bad(an4 ? "ARM 64-bit read" : "ARM read", c, got, awant);
					awv = false;
				}
				ast = 2;
			}
		}
		else if (ast == 2)
		{
			ast = 0;
			if (afill) { afill--; agap = 0; }
			if (!afill) agap = busyArm ? 0 : (rnd() % ((rnd() & 7) ? 16 : 300));
		}
		// the beat ports'
		for (int k = 0; k < 2; k++)
		{
			Port &p = P[k];
			if (took[k])
			{
				if (p.st == 1) { p.st = 3; p.ra = p.a; p.rstart = 0; order.push_back(k); }
				else
				{
					if (p.i == 0) { p.wa = p.a; order.push_back(k); }
					p.pend.push_back({ p.d, p.be });
					p.i++;
					p.d = (u64)rnd() << 40 ^ (u64)rnd() << 20 ^ rnd(); p.be = (rnd() & 3) ? 255 : (rnd() & 255);
					p.wgap = (rnd() & 3) ? 0 : rnd() % 6;
					if (p.i == p.n) p.st = 4;
					else if ((rnd() & 63) == 0) { p.flush = true; p.st = 5; bfl++; }      // its master is reset mid-burst
				}
			}
			else if (p.st == 2 && p.wgap > 0) p.wgap--;
			if (t->p_rvalid >> k & 1)
			{
				if (p.st != 3 || p.want.empty()) bad("a read beat nobody waits for", c, t->p_rdata, k);
				else
				{
					if (t->p_rdata != p.want.front()) bad("beat read", c, t->p_rdata, p.want.front());
					p.want.pop_front();
					if (++p.got == p.n) { p.st = 0; p.gap = rnd() % ((rnd() & 3) ? 30 : 500); order.pop_front(); }
				}
			}
			// a write burst is over once the controller says nothing of the port's is in flight and all it took is issued
			if ((p.st == 4 || p.st == 5) && (t->p_quiet >> k & 1) && p.pend.empty())
			{
				p.st = 0; p.flush = false; p.gap = rnd() % ((rnd() & 3) ? 30 : 500); order.pop_front();
			}
		}
		(void)bport;
		t->clk = 0; t->eval();
	}
	// the chip's memory against the shadow
	u64 memBad = 0;
	for (u32 h = 0; h < (1u << 20); h++) if (sh[h] != sd.mem[sd.idx(0, (int)(h >> 9), (int)(h & 511))]) memBad++;
	const bool stuck = vst == 1 || ast == 1 || P[0].st || P[1].st;
	const bool ok = !errors && !sd.errors && !memBad && !stuck && vreads > 100 && vhits > 20 && areads > 100 && awrites > 100 && brd > 100 && bwr > 100;
	printf("%s: %llu clocks; voices %llu reads, %llu from the kept pair (%.2f clocks each, longest %llu); ARM %llu reads (%llu lines), %llu writes; beats %llu read, %llu written, %llu bursts flushed; "
		"chip: %llu ACTIVE, %llu READ, %llu WRITE, %llu REFRESH; %llu answers wrong, %llu protocol errors, %llu halfwords differ at the end%s\n",
		ok ? "PASS" : "FAIL", (unsigned long long)N, (unsigned long long)vreads, (unsigned long long)vhits, vreads ? (double)vlat / vreads : 0.0, (unsigned long long)vmax,
		(unsigned long long)areads, (unsigned long long)afills, (unsigned long long)awrites, (unsigned long long)brd, (unsigned long long)bwr, (unsigned long long)bfl,
		(unsigned long long)sd.nAct, (unsigned long long)sd.nRd, (unsigned long long)sd.nWr, (unsigned long long)sd.nRef,
		(unsigned long long)errors, (unsigned long long)sd.errors, (unsigned long long)memBad, stuck ? ", a client still waits" : "");
	delete t;
	return ok ? 0 : 1;
}

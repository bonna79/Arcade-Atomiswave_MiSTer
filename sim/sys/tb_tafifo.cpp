// tb_tafifo.cpp: rtl/ta_fifo.sv alone. A writer sends numbered words in bursts (as fast as a word a clock, then
// pauses), a reader takes them at the list builder's uneven pace, and a memory behind the arbiter's master protocol
// (a beat taken in a clock without busy; a read's eight beats later, with gaps) keeps the ring. Checked: every word
// comes out once, in order; a burst starts only under grant; no access outside the ring; `empty` only with nothing
// inside. Arguments: [clocks] [seed]. Build with small parameters (run_tafifo.sh) to reach the ring's wrap and its
// being full.
#include "Vta_fifo.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <deque>
#include <vector>
typedef uint64_t u64; typedef uint32_t u32;
static u64 rs = 0x243F6A8885A308D3ull;
static u32 rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (u32)(rs >> 20); }
#ifndef RINGB
#define RINGB 15
#endif
#ifndef LB
#define LB 3
#endif
int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	u64 N = 4000000;
	if (argc > 1) N = strtoull(argv[1], 0, 0);
	if (argc > 2) rs ^= strtoull(argv[2], 0, 0) * 0x9E3779B97F4A7C15ull;
	const u32 BASE = 0x3440000, RW = (1u << LB) << RINGB;
	std::vector<u64> mem(RW, 0xDEADDEADDEADDEADull);
	Vta_fifo *t = new Vta_fifo;
	u64 errors = 0, sent = 0, got = 0, wbursts = 0, rbursts = 0, maxin = 0, emptyc = 0, fullc = 0;
	// the memory
	int wleft = 0; u32 waddr = 0;
	struct Rd { u32 a; int n; int wait; };
	std::deque<Rd> rq;
	// phases of traffic
	int wmode = 0, rmode = 0; u64 wtil = 0, rtil = 0; int wgap = 0;
	bool grant = true;
	t->rst = 1; t->clk = 0; t->w = 0; t->ta_ready = 0; t->m_busy = 1; t->m_rvalid = 0; t->grant = 1;
	for (int i = 0; i < 8; i++) { t->clk = !t->clk; t->eval(); }
	t->rst = 0;
	for (u64 c = 0; c < N + 4000000 && !(c > N + 100 && t->empty); c++)
	{
		const bool drain = c >= N;
		// inputs for this clock (from registered outputs: evaluate first)
		t->eval();
		if (c >= wtil) { wmode = rnd() % 4; wtil = c + 200 + rnd() % (wmode == 0 ? 60000 : 20000); }
		if (c >= rtil) { rmode = rnd() % 4; rtil = c + 200 + rnd() % 30000; }
		bool w = false;
		if (!drain && t->room)
		{
			if (wmode == 0) w = true;                                     // a word a clock
			else if (wmode == 1) w = rnd() % 3 == 0;
			else if (wmode == 2) { if (wgap) wgap--; else { w = true; wgap = rnd() % 40; } }
			else w = false;                                               // a pause
		}
		t->w = w; t->w_data = (u32)(sent * 2654435761u + 12345u);
		bool rdy = drain ? true : rmode == 0 ? true : rmode == 1 ? rnd() % 20 == 0 : rmode == 2 ? rnd() % 130 == 0 : rnd() % 4 == 0;
		t->ta_ready = rdy;
		if (rnd() % 5000 == 0) grant = !grant;
		t->grant = grant || drain;
		const bool busy = rnd() % 3 == 0 || (wleft == 0 && rq.size() >= 4);
		t->m_busy = busy;
		// read data out
		t->m_rvalid = 0;
		if (!rq.empty())
		{
			Rd &r = rq.front();
			if (r.wait) r.wait--;
			else if (rnd() % 4)
			{
				t->m_rvalid = 1; t->m_rdata = mem[r.a - BASE];
				r.a++; if (--r.n == 0) rq.pop_front();
			}
		}
		t->eval();
		// what the clock edge takes
		static bool was_active = false;
		if ((t->m_rd || t->m_we) && !was_active && !t->active) { if (errors++ < 12) printf("  request while not active at %llu\n", (unsigned long long)c); }
		if (t->m_rd && t->m_we) { if (errors++ < 12) printf("  read and write at %llu\n", (unsigned long long)c); }
		if (t->m_we && !busy)
		{
			if (wleft == 0) { waddr = t->m_addr; wleft = t->m_burst; wbursts++; if (t->m_burst != (1 << LB)) errors++; }
			if (waddr < BASE || waddr >= BASE + RW) { if (errors++ < 12) printf("  write outside the ring %X at %llu\n", waddr, (unsigned long long)c); }
			else mem[waddr - BASE] = t->m_wdata;
			waddr++; wleft--;
		}
		if (t->m_rd && !busy)
		{
			if (wleft) { if (errors++ < 12) printf("  read inside a write burst at %llu\n", (unsigned long long)c); }
			if (t->m_addr < BASE || t->m_addr + (1 << LB) > BASE + RW) { if (errors++ < 12) printf("  read outside the ring %X\n", (u32)t->m_addr); }
			else rq.push_back({(u32)t->m_addr, 1 << LB, 2 + (int)(rnd() % 30)});
			rbursts++;
		}
		// a burst starts only under grant: active rising
		static bool was_grant = true;
		if (t->active && !was_active && !was_grant) { if (errors++ < 12) printf("  a burst started without grant at %llu\n", (unsigned long long)c); }
		was_active = t->active; was_grant = t->grant;
		if (t->ta_valid && rdy)
		{
			const u32 want = (u32)(got * 2654435761u + 12345u);
			if (t->ta_data != want) { if (errors++ < 12) printf("  word %llu at clock %llu: %08X, want %08X\n", (unsigned long long)got, (unsigned long long)c, (u32)t->ta_data, want); }
			got++;
		}
		if (t->empty) { emptyc++; if (sent != got) { if (errors++ < 12) printf("  empty with %llu words inside at %llu\n", (unsigned long long)(sent - got), (unsigned long long)c); } }
		if (!t->room) fullc++;
		if (w) sent++;
		if (sent - got > maxin) maxin = sent - got;
		t->clk = 1; t->eval(); t->clk = 0;
	}
	t->eval();
	if (sent != got) { errors++; printf("  %llu words sent, %llu out\n", (unsigned long long)sent, (unsigned long long)got); }
	if (!t->empty) { errors++; printf("  not empty at the end\n"); }
	printf("ta_fifo: %llu words through, at most %llu inside, %llu bursts to the ring and %llu back, no room %llu clocks, empty %llu: %s (%llu errors)\n",
		(unsigned long long)got, (unsigned long long)maxin, (unsigned long long)wbursts, (unsigned long long)rbursts,
		(unsigned long long)fullc, (unsigned long long)emptyc, errors ? "FAIL" : "PASS", (unsigned long long)errors);
	return errors ? 1 : 0;
}

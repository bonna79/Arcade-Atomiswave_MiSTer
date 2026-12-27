// tb_touch.cpp: rtl/aw_touch.sv (Victory Furlong's touch panel) against the game's packet reader and parser
// (work/exp/inputs/RESEARCH.md): random touches, positions, flips and field lengths over a run of fields, on two
// unrelated clocks (the machine's and the CPU's). Each packet the CPU's side sends must be ten characters in a burst,
// 'U' 'T', the status the parser needs (0x01 first, 0x02 while held, 0x04 once when let go, nothing while untouched),
// X = vx * 16 + 8 and Y = (255 - vy) * 16 + 8 of the position the field began with (turned when flipped), the sum
// (0xAA + bytes 0..8) & 0xFF. Build and run: run_touch.sh [fields]
#include "Vaw_touch.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <vector>

typedef uint8_t u8; typedef uint32_t u32;
static uint32_t rng = 4242;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static int checks, fails;
static void expect(bool ok, const char *what, int got, int want)
{
	checks++;
	if (!ok) { fails++; if (fails < 20) printf("  FAIL %s: %d (want %d)\n", what, got, want); }
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	const int fields = argc > 1 ? atoi(argv[1]) : 2000;
	Vaw_touch *t = new Vaw_touch;
	// time in ps: the machine's clock 81 MHz (12346), the CPU's 115.7 MHz (8642)
	const long long PS = 12346, PC = 8642;
	long long ns = 0, nc = 0;
	t->clk = 0; t->clk_cpu = 0; t->rst = 1; t->vblank = 0; t->touch = 0; t->pos = 0; t->flip = 0; t->eval();
	std::vector<u8> got;            // characters since the last packet's end
	int lastRx = -1000000, cpuClk = 0, bursts = 0, packets = 0;
	bool touching = false;          // the model: touching in the last field
	struct Want { u8 st; u32 x, y; };
	std::vector<Want> wants;
	auto cpuEdge = [&]() {
		t->clk_cpu = 1; t->eval();
		cpuClk++;
		if (t->rx_valid)
		{
			if (!got.empty() && cpuClk - lastRx != 1) { expect(false, "a packet's characters one a clock", cpuClk - lastRx, 1); }
			got.push_back(t->rx_data); lastRx = cpuClk;
		}
		t->clk_cpu = 0; t->eval();
	};
	auto sysEdge = [&]() { t->clk = 1; t->eval(); t->clk = 0; t->eval(); };
	auto run = [&](long long until) {
		while (true)
		{
			const long long a = ns + PS, b = nc + PC;
			if (a > until && b > until) break;
			if (a <= b) { ns = a; sysEdge(); } else { nc = b; cpuEdge(); }
		}
	};
	// reset a while, then the fields
	run(200000); t->rst = 0; run(400000);
	long long now = 400000;
	for (int f = 0; f < fields; f++)
	{
		// the field: inputs change somewhere in it, then vblank rises
		const bool touch = (rnd() % 3) != 0 ? touching : !touching;
		const u32 vx = rnd() & 255, vy = rnd() & 255;
		const bool flip = (rnd() % 8) == 0;
		t->touch = touch; t->pos = (vy << 8) | vx; t->flip = flip;
		now += 2000000 + (rnd() % 500000); run(now);
		t->vblank = 1;
		now += 1000000; run(now);
		t->vblank = 0;
		if (touch || touching)
		{
			const u32 fx = flip ? 255 - vx : vx, fy = flip ? 255 - vy : vy;
			wants.push_back({ (u8)(touch ? (touching ? 2 : 1) : 4), fx * 16 + 8, (255 - fy) * 16 + 8 });
		}
		touching = touch;
		now += 3000000 + (rnd() % 1000000); run(now);
		// what came in this field
		if (!got.empty()) bursts++;
		if (got.size() % 10 != 0) expect(false, "characters in whole packets", (int)got.size(), 10);
		for (size_t p = 0; p + 10 <= got.size(); p += 10)
		{
			const u8 *c = &got[p];
			if (wants.empty()) { expect(false, "a packet only when wanted", 1, 0); continue; }
			const Want w = wants.front(); wants.erase(wants.begin());
			u32 sum = 0xAA;
			for (int i = 0; i < 9; i++) sum += c[i];
			expect(c[0] == 'U' && c[1] == 'T', "'U' 'T'", c[0] << 8 | c[1], 'U' << 8 | 'T');
			expect(c[2] == w.st, "status", c[2], w.st);
			expect((u32)(c[3] | c[4] << 8) == w.x, "X", c[3] | c[4] << 8, w.x);
			expect((u32)(c[5] | c[6] << 8) == w.y, "Y", c[5] | c[6] << 8, w.y);
			expect(c[9] == (sum & 0xFF), "sum", c[9], sum & 0xFF);
			packets++;
		}
		got.clear();
		expect(wants.empty(), "every wanted packet sent within its field", (int)wants.size(), 0);
		wants.clear();
	}
	printf("%s: %d of %d checks; %d fields, %d packets\n", fails ? "FAIL" : "PASS", checks - fails, checks, fields, packets);
	delete t;
	return fails ? 1 : 0;
}

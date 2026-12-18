// tb_bias.cpp: rtl/bg_bias.sv against max(d - 1e-6f, 1e-11f) in C (round to nearest even) for edge cases and 4 million
// random depths (all exponents, and many near 1e-6). Build and run: run_bias.sh
#include "Vbg_bias.h"
#include "verilated.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
static Vbg_bias *t;
static uint32_t rng = 5;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static uint32_t run(uint32_t d)
{
	t->d = d; t->go = 1;
	t->clk = 0; t->eval(); t->clk = 1; t->eval();
	t->go = 0;
	for (int i = 0; i < 40; i++) { t->clk = 0; t->eval(); t->clk = 1; t->eval(); if (t->done) break; }   // (4 to 30 clocks)
	return t->q;
}
int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	t = new Vbg_bias;
	long checks = 0, fails = 0;
	auto one = [&](uint32_t d) {
		float f; memcpy(&f, &d, 4);
		if (std::isnan(f)) return;
		float r = std::max(f - 1e-6f, 1e-11f);
		uint32_t w; memcpy(&w, &r, 4);
		uint32_t g = run(d);
		checks++;
		if (g != w && fails++ < 10) printf("  FAIL %08X (%g): %08X (want %08X)\n", d, f, g, w);
	};
	const uint32_t edge[] = { 0, 0x80000000, 0x358637BD, 0x358637BE, 0x358637BC, 0x3F800000, 0x7F7FFFFF, 0x00000001,
		0x00800000, 0x2D2FEBFF, 0x3586380E, 0x36000000, 0x35800000, 0xBF800000, 0x7F800000 };
	for (uint32_t d : edge) one(d);
	for (int i = 0; i < 4000000; i++)
	{
		uint32_t d = rnd();
		if (i % 2) d = (d & 0x807FFFFF) | ((0x6B + (int)(rnd() % 12) - 3) << 23);   // near 1e-6
		if (i % 7 == 0) d &= 0x7FFFFFFF;
		one(d);
	}
	printf("%s: %ld of %ld\n", fails ? "FAIL" : "PASS", checks - fails, checks);
	return fails ? 1 : 0;
}

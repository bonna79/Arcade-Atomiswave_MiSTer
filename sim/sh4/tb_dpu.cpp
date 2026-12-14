// tb_dpu.cpp: rtl/sh4_dpu.sv (the double-precision FADD, FSUB, FMUL, FLOAT, FCMP/EQ, FCMP/GT, FTRC) against the PC's
// SSE2 doubles in the SH-4's mode with FPSCR.DN = 1: MXCSR with DAZ and FTZ (denormal operands are zero, a result too
// small for a normal number zero of its sign, tininess after rounding as the SH-4 judges it), round to nearest even or
// toward zero (RM). A NaN result only has to be a NaN (the unit gives the SH-4's 0x7fffffff_ffffffff, the PC its own).
// FTRC as Flycast and the chip: toward zero, NaN 0x80000000, out of range 0x7fffffff or 0x80000000. FCMP as the PC's
// compare with DAZ (a NaN: false; a denormal is zero).
// usage: tb_dpu [n random cases a kind, default 200000] [seed]
#include "Vsh4_dpu.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <random>
#include <xmmintrin.h>

static Vsh4_dpu *top;
static uint64_t clocks;
static void tick() { top->clk = 0; top->eval(); top->clk = 1; top->eval(); clocks++; }
static uint64_t bits(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }
static double dbl(uint64_t u) { double d; memcpy(&d, &u, 8); return d; }
static bool isnan64(uint64_t u) { return (u & 0x7FF0000000000000ull) == 0x7FF0000000000000ull && (u & 0xFFFFFFFFFFFFFull); }

// one operation on the unit: start, wait for fin, ack; returns res (an FCMP: t) and the clocks it took. The operands
// are there in start's clock and the one after (int_pipe.sv's registered pairs), then something else, and op changes
// after start.
static uint64_t run(int op, int rm, uint64_t a, uint64_t b, uint32_t i, int *clk)
{
	top->op = op; top->rm = rm; top->a = a; top->b = b; top->i = i;
	top->start = 1; tick(); top->start = 0;
	top->op = (op + 3) & 7;
	tick();
	top->a = ~a; top->b = a ^ b ^ 0x5555555555555555ull; top->i = ~i;
	int n = 2;
	while (!top->fin) { tick(); if (++n > 200) { printf("FAIL: no fin (op %d a %016llx b %016llx)\n", op, (unsigned long long)a, (unsigned long long)b); exit(1); } }
	uint64_t r = (op == 4 || op == 5) ? top->t : top->res;
	top->ack = 1; tick(); top->ack = 0;
	if (top->fin) { printf("FAIL: fin after ack\n"); exit(1); }
	*clk = n;
	return r;
}

static volatile double va, vb, vr;
static uint64_t ref(int op, int rm, uint64_t a, uint64_t b, uint32_t i)
{
	_mm_setcsr(0x1F80 | 0x8040 | (rm ? 0x6000 : 0));   // masked exceptions, FTZ, DAZ, RC
	va = dbl(a); vb = dbl(b);
	uint64_t r = 0;
	switch (op)
	{
	case 0: vr = vb + va; r = bits(vr); break;
	case 1: vr = vb - va; r = bits(vr); break;
	case 2: vr = vb * va; r = bits(vr); break;
	case 3: vr = (double)(int32_t)i; r = bits(vr); break;
	case 4: r = vb == va; break;
	case 5: r = vb > va; break;
	case 6:
	{
		double f = vb;
		if (std::isnan(f)) r = 0x80000000u;
		else
		{
			uint32_t v = (uint32_t)_mm_cvttsd_si32(_mm_set_sd(f));
			if (v == 0x80000000u && f > 0) v = 0x7FFFFFFFu;
			r = v;
		}
		break;
	}
	}
	_mm_setcsr(0x1F80);
	return r;
}

static std::mt19937_64 rng;
// a double of some kind: a normal one with an exponent near e0 (so that additions cancel), or a special value
static uint64_t pick(int e0, int spread)
{
	uint64_t s = rng() & 1, f = rng() & 0xFFFFFFFFFFFFFull;
	switch (rng() % 40)
	{
	case 0: return s << 63;                                             // zero
	case 1: return (s << 63) | 0x7FF0000000000000ull;                   // infinity
	case 2: return (s << 63) | 0x7FF0000000000000ull | (f | 1);         // NaN
	case 3: return (s << 63) | (f | 1);                                 // denormal
	case 4: return (s << 63) | 0x7FEFFFFFFFFFFFFFull;                   // the largest
	case 5: return (s << 63) | 0x0010000000000000ull | (f & 0xFF);      // near the smallest normal
	case 6: f &= 0xFFFFFFFFFFFFF000ull | (rng() & 0xFFF); f |= 0xFFFFFFF000000ull; break;   // many ones
	case 7: f &= 0xFF00000000000ull; break;                             // few bits
	default: break;
	}
	int e = e0 + (int)(rng() % (2 * spread + 1)) - spread;
	if (e < 1) e = 1;
	if (e > 2046) e = 2046;
	return (s << 63) | ((uint64_t)e << 52) | f;
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	const long N = argc > 1 ? atol(argv[1]) : 200000;
	rng.seed(argc > 2 ? atoll(argv[2]) : 1);
	top = new Vsh4_dpu;
	top->rst = 1; tick(); tick(); top->rst = 0; tick();
	const char *name[7] = { "FADD", "FSUB", "FMUL", "FLOAT", "FCMPEQ", "FCMPGT", "FTRC" };
	long bad = 0;
	for (int op = 0; op < 7; op++)
	{
		long cases = 0, nan = 0, worst = 0;
		for (long k = 0; k < N; k++)
		{
			const int rm = (k & 7) == 7;             // an eighth toward zero
			uint64_t a, b; uint32_t i = (uint32_t)rng();
			int e0 = 1 + (int)(rng() % 2046);
			const int spread = (k & 3) == 0 ? 2046 : (k & 3) == 1 ? 60 : 2;
			a = pick(e0, spread);
			b = pick(e0, spread);
			if (op == 2 && (k & 1))
			{
				// products near both ends of the exponent range: b's exponent so that ea + eb - 1023 is near 0 or 2047
				const int ea = (int)((a >> 52) & 0x7FF);
				b = pick(((k & 2) ? 2047 + 1023 : 1023) - ea + (int)(rng() % 5) - 2, 1);
			}
			if ((op == 4 || op == 5) && (k & 3) == 1)
			{
				// FCMP: equal, equal but the sign, a ulp apart, both zero or denormal
				const int w = (int)(rng() % 4);
				a = w == 0 ? b : w == 1 ? b ^ (1ull << 63) : w == 2 ? b ^ 1 : (rng() & (1ull << 63)) | (rng() & 0xFFFFFFFFFFFFFull) * (rng() & 1);
			}
			if (op == 6)
			{
				// FTRC: mostly within or near the integer range
				if (k & 1) b = pick(1023 + (int)(rng() % 40) - 4, 4);
				if ((k % 50) == 0) b = bits((double)(int32_t)rng() + ((rng() & 1) ? 0.5 : 0.0));
			}
			if (op == 3 && (k % 20) == 0) i = (k % 40) == 0 ? 0x80000000u : 0;
			if (op == 1 && (k & 7) == 3) a = b ^ ((rng() & 1) ? 0 : 1);            // x - x, x - (x + 1 ulp)
			int clk;
			const uint64_t got = run(op, rm, a, b, i, &clk), want = ref(op, rm, a, b, i);
			if (clk > worst) worst = clk;
			cases++;
			if (op < 4 && isnan64(want)) { nan++; if (!isnan64(got)) goto mismatch; continue; }
			if (got != want)
			{
			mismatch:
				if (++bad <= 20)
					printf("DIFF %s rm %d: a %016llx b %016llx i %08x: unit %016llx, PC %016llx\n", name[op], rm,
						   (unsigned long long)a, (unsigned long long)b, i, (unsigned long long)got, (unsigned long long)want);
			}
		}
		printf("%-6s %ld cases (%ld NaN results), at most %ld clocks\n", name[op], cases, nan, worst);
	}
	// cancel in the middle, then a clean operation
	top->op = 2; top->a = bits(3.0); top->b = bits(5.0); top->rm = 0; top->start = 1; tick(); top->start = 0;
	for (int k = 0; k < 10; k++) tick();
	top->cancel = 1; tick(); top->cancel = 0; tick();
	if (top->fin || top->busy) { printf("FAIL: cancel left the unit busy\n"); bad++; }
	int clk;
	if (run(2, 0, bits(3.0), bits(5.0), 0, &clk) != bits(15.0)) { printf("FAIL: 5 * 3 after a cancel\n"); bad++; }
	if (bad) printf("FAIL: %ld differ\n", bad);
	else printf("PASS: every case as the PC computes it (%llu clocks)\n", (unsigned long long)clocks);
	delete top;
	return bad != 0;
}

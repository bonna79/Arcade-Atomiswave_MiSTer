// tb_track.cpp: rtl/aw_track.sv (Sega Bass Fishing Challenge's two trackballs) against a model: random fields with
// the left sticks (past their dead zone, / 8), the d-pads (4 counts a field, one more every 4 fields held, up to 15),
// mouse packets for the player the OSD gives the mouse (X right positive, PS/2's Y up positive turned to down
// positive) and the game's reads (take: the motion so far, then empty), each axis held to -511..511. Each read's two
// axes must be the model's. Build and run: run_track.sh [fields]
#include "Vaw_track.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>

static uint32_t rng = 777;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static int checks, fails;
static void expect(bool ok, const char *what, int got, int want)
{
	checks++;
	if (!ok) { fails++; if (fails < 20) printf("  FAIL %s: %d (want %d)\n", what, got, want); }
}
static int clampa(int v) { return v > 511 ? 511 : v < -511 ? -511 : v; }
static int stk(int v)                   // v: the stick's signed 8-bit axis
{
	const int m = v < 0 ? -v : v;
	if (m < 8) return 0;
	return v < 0 ? -(m >> 3) : (m >> 3);
}
static int dpc(bool pos, bool neg, int h)
{
	int v = 4 + (h >> 2); if (v > 15) v = 15;
	return pos ? v : neg ? -v : 0;
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	const int fields = argc > 1 ? atoi(argv[1]) : 20000;
	Vaw_track *t = new Vaw_track;
	auto tick = [&]() { t->clk = 1; t->eval(); t->clk = 0; t->eval(); };
	t->rst = 1; t->ana0 = t->ana1 = 0; t->dp0 = t->dp1 = 0; t->mouse = 0; t->ms_who = 0; t->vblank = 0; t->take = 0;
	for (int i = 0; i < 8; i++) tick();
	t->rst = 0; tick();
	int mx[2] = {0, 0}, my[2] = {0, 0}, hold[2] = {0, 0}, reads = 0, packets = 0;
	uint32_t ms = 0;
	int dpHeld = 0;                     // fields with a d-pad held (to show the bench reaches full speed)
	for (int f = 0; f < fields; f++)
	{
		// this field's inputs: sticks, d-pads (held for runs of fields), the mouse's player
		int ax[2], ay[2]; unsigned dp[2] = {t->dp0, t->dp1};
		for (int p = 0; p < 2; p++)
		{
			const int r = rnd() % 4;
			ax[p] = r == 0 ? 0 : (int)(rnd() % 256) - 128; ay[p] = r == 0 ? 0 : (int)(rnd() % 256) - 128;
			if (rnd() % 20 == 0) dp[p] = (rnd() % 3 == 0) ? 0 : (rnd() % 16);
		}
		if (f % 200 == 0) t->ms_who = rnd() % 3;
		t->ana0 = (uint16_t)(((ay[0] & 0xff) << 8) | (ax[0] & 0xff)); t->ana1 = (uint16_t)(((ay[1] & 0xff) << 8) | (ax[1] & 0xff));
		t->dp0 = dp[0]; t->dp1 = dp[1];
		for (int c = 0; c < 100; c++) tick();
		// the field's start: vblank
		t->vblank = 1;
		tick();                         // (the inputs registered a clock before; the edge seen this clock)
		for (int p = 0; p < 2; p++)
		{
			const bool r = dp[p] & 1, l = dp[p] & 2, d = dp[p] & 4, u = dp[p] & 8;
			mx[p] = clampa(mx[p] + stk(ax[p]) + dpc(r, l, hold[p]));
			my[p] = clampa(my[p] + stk(ay[p]) + dpc(d, u, hold[p]));
			hold[p] = dp[p] == 0 ? 0 : hold[p] < 44 ? hold[p] + 1 : hold[p];
			if (dp[p]) dpHeld++;
		}
		for (int c = 0; c < 49; c++) tick();
		t->vblank = 0;
		// mouse packets in the field
		const int np = rnd() % 4;
		for (int k = 0; k < np; k++)
		{
			for (int c = 0; c < 50; c++) tick();
			const int dx = (int)(rnd() % 511) - 255, dyUp = (int)(rnd() % 511) - 255;
			ms = ((ms ^ (1u << 24)) & (1u << 24)) | ((uint32_t)(dyUp & 0xff) << 16) | ((uint32_t)(dx & 0xff) << 8)
			     | ((dyUp < 0) ? 0x20u : 0) | ((dx < 0) ? 0x10u : 0) | (rnd() & 7);
			t->mouse = ms;
			if (t->ms_who < 2) { const int p = t->ms_who; mx[p] = clampa(mx[p] + dx); my[p] = clampa(my[p] - dyUp); }
			packets++;
		}
		for (int c = 0; c < 50; c++) tick();
		// the game's reads
		for (int p = 0; p < 2; p++)
			if (rnd() % 3 == 0)
			{
				const uint32_t xy = p ? t->xy1 : t->xy0;
				const int gx = (int)(xy & 0xffff) - 0x200, gy = (int)(xy >> 16) - 0x200;
				expect(gx == mx[p], p ? "P2 X" : "P1 X", gx, mx[p]);
				expect(gy == my[p], p ? "P2 Y" : "P1 Y", gy, my[p]);
				t->take = 1 << p; tick(); t->take = 0; tick();
				mx[p] = my[p] = 0; reads++;
			}
	}
	printf("%s: %d of %d checks; %d fields, %d reads, %d mouse packets, %d player-fields with the d-pad held\n",
	       fails ? "FAIL" : "PASS", checks - fails, checks, fields, reads, packets, dpHeld);
	delete t;
	return fails ? 1 : 0;
}

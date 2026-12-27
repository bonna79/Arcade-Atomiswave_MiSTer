// tb_dma.cpp: Holly's Maple DMA with the Atomiswave controllers (rtl/holly_maple.sv), the G2 DMA (rtl/holly_g2dma.sv) and
// the I/O registers (rtl/aw_io.sv) against Flycast's maple_DoDma / maple_atomiswave_controller, Write_SB_ADST and
// atomiswave.cpp. Random command lists (buses, patterns, commands, recipients, SB_MMSEL, which buses have a controller,
// the pads) with every answer checked in main RAM; random G2 copies both ways between main RAM and sound RAM; the coin
// register's RAM-test skip and 100 ms limit. Mice (Flycast's maple_mouse) on some buses: their answers, and a motion
// read (mou_take) for each get condition answered. Build and run: run_dma.sh [rounds]
#include "Vtb_dma_top.h"
#include "verilated.h"
#include "ddr3port.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
static Vtb_dma_top *t;
static Ddr3Port ddr;
static int checks, fails;
static u64 clocks;
static const u64 MAIN = 0x38100000, SND = 0x39900000;
static uint32_t rng = 31337;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static int occSets, occBus;     // holly_maple's occ_set pulses and the last one's bus
static int takes[4];            // mou_take's clocks, per bus
static void tick()
{
	ddr.before();
	t->ddr_busy = ddr.busy; t->ddr_dout_ready = ddr.doutReady; t->ddr_dout = ddr.dout;
	t->clk = 0; t->eval();
	ddr.after(t->ddr_rd, t->ddr_we, t->ddr_addr, t->ddr_burst, t->ddr_din, t->ddr_be);
	t->clk = 1; t->eval();
	t->md_start = 0; t->ad_start = 0; t->r_req = 0; t->occ_end = 0;
	if (t->occ_set) { occSets++; occBus = t->occ_bus; }
	for (int b = 0; b < 4; b++) if ((t->mou_take >> b) & 1) takes[b]++;
	clocks++;
}
static void expect(bool ok, const char *what, u32 got, u32 want)
{
	checks++;
	if (!ok) { fails++; if (fails < 30) printf("  FAIL %s: %08X (want %08X)\n", what, got, want); }
}
static u32 swap32(u32 w) { return (w >> 24) | ((w >> 8) & 0xff00) | ((w << 8) & 0xff0000) | (w << 24); }

// Flycast's controller answer (outbuf words) to a frame
static std::vector<u32> status, gstatus, mstatus;
// Flycast's maple_mouse: device request and all-status alike
static void mkMouseStatus()
{
	std::string b;
	auto w32 = [&](u32 v) { for (int i = 0; i < 4; i++) b += (char)(v >> (8 * i)); };
	auto wstr = [&](const char *s, size_t n) { size_t l = strlen(s); b.append(s, l); b.append(n - l, ' '); };
	w32(0x00020000); w32(0x00070E00); w32(0); w32(0); b += (char)0xFF; b += (char)0;
	wstr("Emulated Dreamcast Mouse", 30); wstr("Produced By or Under License From SEGA ENTERPRISES,LTD.", 60);
	b += (char)0x90; b += (char)0x01; b += (char)0xF4; b += (char)0x01;
	mstatus.resize(b.size() / 4);
	memcpy(mstatus.data(), b.data(), b.size());
}
// Flycast's maple_lightgun: device request and all-status alike
static void mkGunStatus()
{
	std::string b;
	auto w32 = [&](u32 v) { for (int i = 0; i < 4; i++) b += (char)(v >> (8 * i)); };
	auto wstr = [&](const char *s, size_t n) { size_t l = strlen(s); b.append(s, l); b.append(n - l, ' '); };
	w32(0x81000000); w32(0); w32(0xFE000000); w32(0); b += (char)1; b += (char)0;
	wstr("Dreamcast Gun", 30); wstr("Produced By or Under License From SEGA ENTERPRISES,LTD.", 60);
	b += (char)0x69; b += (char)0x00; b += (char)0x20; b += (char)0x01;
	gstatus.resize(b.size() / 4);
	memcpy(gstatus.data(), b.data(), b.size());
}
static void mkStatus()
{
	std::string b;
	auto w32 = [&](u32 v) { for (int i = 0; i < 4; i++) b += (char)(v >> (8 * i)); };
	auto wstr = [&](const char *s, size_t n) { size_t l = strlen(s); b.append(s, l); b.append(n - l, ' '); };
	w32(0x01000000); w32(0xff663f00); w32(0); w32(0); b += (char)0xFF; b += (char)0;
	wstr("Dreamcast Controller", 30); wstr("Produced By or Under License From SEGA ENTERPRISES,LTD.", 60);
	b += (char)0xAE; b += (char)0x01; b += (char)0xF4; b += (char)0x01;
	b += "Version 1.010,1998/09/28,315-6211-AB   ,Analog Module : The 4th Edition.5/8  +DF";
	status.resize(b.size() / 4);
	memcpy(status.data(), b.data(), b.size());
}
static u16 buttons(u16 pressed)
{
	u32 k = ~(u32)pressed & 0xffff;
	if ((k & 0x30) == 0) k |= 0x30;
	if ((k & 0xc0) == 0) k |= 0xc0;
	return (u16)k;
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	const int rounds = argc > 1 ? atoi(argv[1]) : 300;
	t = new Vtb_dma_top;
	mkStatus(); mkGunStatus(); mkMouseStatus();
	bool occ = false;           // Flycast's SDCKBOccupied
	t->rst = 1; tick(); tick(); t->rst = 0; tick();
	u64 frames = 0, g2s = 0;
	for (int r = 0; r < rounds; r++)
	{
		ddr.lat = 4 + rnd() % 30; ddr.busyPct = rnd() % 30;
		// ---------------------------------------------------------------- Maple
		const bool mmsel = rnd() & 1;
		const u32 present = rnd() & 15;
		u16 pads[4];
		for (int b = 0; b < 4; b++) pads[b] = (u16)(rnd() & 0x66ff);
		// guns on some buses, in one round of four (the gun games have theirs on 2 and 3)
		const u32 gun = (rnd() % 4 == 0) ? (rnd() & 15) & present : 0, trig = rnd() & 15;
		t->gun = gun; t->gun_trig = trig;
		// mice on some buses, in another round of four (Sega Bass Fishing Challenge has its on 2 and 3)
		const u32 mou = (rnd() % 4 == 1) ? (rnd() & 15) & present & ~gun : 0;
		t->mouse = mou;
		int wantTakes[4] = { 0, 0, 0, 0 };
		for (int b = 0; b < 4; b++) takes[b] = 0;
		const u32 axes[4] = { rnd(), rnd(), rnd(), rnd() };
		t->axis0 = axes[0]; t->axis1 = axes[1]; t->axis2 = axes[2]; t->axis3 = axes[3];
		t->mmsel = mmsel; t->present = present;
		int wantSets = 0, wantBus = -1;
		t->pad0 = pads[0]; t->pad1 = pads[1]; t->pad2 = pads[2]; t->pad3 = pads[3];
		const u32 list = 0x0C100000 + (rnd() % 0x1000) * 32;
		u32 a = list & 0xffffff;
		struct Want { u32 addr; std::vector<u32> w; };
		std::vector<Want> wants;
		const int nt = 1 + rnd() % 6;
		u32 rbuf = 0x200000 + (rnd() % 0x1000) * 0x400;
		for (int k = 0; k < nt; k++)
		{
			const bool last = k == nt - 1;
			const u32 bus = rnd() % 4;
			const int pk = rnd() % 8;
			const u32 pat = pk < 6 ? 0 : (pk == 6 ? 7 : gun ? (rnd() % 3 ? 2 : 4) : 3);
			if (pat == 2 && ((gun >> bus) & 1)) { occ = true; wantSets++; wantBus = bus; }
			if (pat == 4) occ = false;
			const u32 plen = 1 + rnd() % 3;
			const u32 h1 = (last ? 0x80000000u : 0) | (bus << 16) | (pat << 8) | (plen - 1);
			ddr.wr32(MAIN + a, h1);
			if (pat != 0) { a += 4; continue; }
			static const u32 cmds[] = { 1, 2, 9, 9, 9, 3, 4, 10 };
			static const u32 recis[] = { 0x20, 0x20, 0x20, 0x01, 0x00, 0x21 };
			const u32 cmd = cmds[rnd() % 8], reci = recis[rnd() % 6], send = (bus << 6) | 0;
			const u32 fh = cmd | (reci << 8) | (send << 16) | ((plen - 1) << 24);
			ddr.wr32(MAIN + a + 4, 0x0C000000 | rbuf);
			ddr.wr32(MAIN + a + 8, mmsel ? fh : swap32(fh));
			for (u32 i = 1; i < plen; i++) ddr.wr32(MAIN + a + 8 + 4 * i, rnd());
			// the answer
			std::vector<u32> out;
			const bool dev = ((present >> bus) & 1) && (reci & 0x1f) == 0;
			if (!dev) out.push_back(0xFFFFFFFF);
			else
			{
				u32 resp, n = 0;
				std::vector<u32> pay;
				switch (cmd)
				{
				case 1: resp = 5; pay.assign(status.begin(), status.begin() + 28); if ((gun >> bus) & 1) pay = gstatus;
					if ((mou >> bus) & 1) pay = mstatus; break;
				case 2: resp = 6; pay = ((gun >> bus) & 1) ? gstatus : ((mou >> bus) & 1) ? mstatus : status; break;
				case 9: resp = 8; pay = { 0x01000000, 0x80800000u | buttons(pads[bus]), axes[bus] };
					if ((gun >> bus) & 1) { pay[1] = ((trig >> bus) & 1) ? 0x0000FFFB : 0x0000FFFF; pay[2] = 0x80808080; }
					if ((mou >> bus) & 1) { pay = { 0x00020000, 0x000000FF, axes[bus], 0x02000200, 0x02000200, 0x02000200 }; wantTakes[bus]++; }
					break;
				case 3: case 4: resp = 7; break;
				default: resp = 0xFD; break;
				}
				n = (u32)pay.size();
				out.push_back(resp | (send << 8) | (reci << 16) | (n << 24));
				out.insert(out.end(), pay.begin(), pay.end());
				if (!mmsel) for (auto &w : out) w = swap32(w);
			}
			for (u32 i = 0; i < out.size() + 2; i++) ddr.wr32(MAIN + rbuf + 4 * i, 0xDEADBEEF);
			wants.push_back({ rbuf, out });
			rbuf += 0x400;
			a += (2 + plen) * 4;
		}
		occSets = 0;
		t->mdstar = list; t->md_start = 1; tick();
		int n = 0;
		if (occ)
		{
			// a gun holds the bus: no end until vblank-out
			while (n < 30000) { tick(); n++; if (t->md_done) break; }
			expect(!t->md_done, "Maple held by a gun", t->md_done, 0);
			t->occ_end = 1; tick();
			occ = false;
		}
		else
			while (!t->md_done && n < 200000) { tick(); n++; }
		expect(t->md_done, "Maple done", t->md_done, 1);
		expect(occSets == wantSets, "gun aims", occSets, wantSets);
		if (wantSets) expect(occBus == wantBus, "gun aim's bus", occBus, wantBus);
		for (int b = 0; b < 4; b++) expect(takes[b] == wantTakes[b], "mouse motion reads", takes[b], wantTakes[b]);
		for (int w = 0; w < 64; w++) tick();
		for (auto &wt : wants)
		{
			int bad = 0;
			for (u32 i = 0; i < wt.w.size(); i++)
			{
				const u32 g = ddr.rd32(MAIN + wt.addr + 4 * i);
				if (g != wt.w[i] && bad++ < 2) printf("  FAIL Maple answer at %06X word %u: %08X (want %08X)\n", wt.addr, i, g, wt.w[i]);
			}
			const u32 after = ddr.rd32(MAIN + wt.addr + 4 * (u32)wt.w.size());
			if (after != 0xDEADBEEF && bad++ < 2) printf("  FAIL Maple answer at %06X: wrote past its end\n", wt.addr);
			checks++; if (bad) fails++;
			frames++;
		}
		// ---------------------------------------------------------------- G2
		{
			const bool dir = rnd() & 1;
			const u32 len = 32 * (1 + rnd() % 128);
			const u32 sys = 0x0C000000 | (0x400000 + (rnd() % 0x10000) * 32);
			const u32 snd = 0x00800000 | ((rnd() % 0x8000) * 32);
			const u64 from = dir ? SND + (snd & 0x1fffff) : MAIN + (sys & 0xffffff);
			const u64 to = dir ? MAIN + (sys & 0xffffff) : SND + (snd & 0x1fffff);
			std::vector<u8> src(len);
			for (u32 i = 0; i < len; i++) { src[i] = (u8)rnd(); ddr.wr8(from + i, src[i]); }
			ddr.wr32(to + len, 0x5EA5EA5E);
			t->adstag = snd; t->adstar = sys; t->adlen = len; t->addir = dir; t->ad_start = 1; tick();
			int m = 0;
			while (!t->ad_done && m < 200000) { tick(); m++; }
			expect(t->ad_done, "G2 done", t->ad_done, 1);
			// not before the G2 bus's time (52 clocks a 32 bytes), nor long after it when the copy is quicker
#ifdef AW_DBGG2
			const int busT = 240 * (int)(len / 32);   // the debug build's slow G2 bus (holly_g2dma.sv, AW_DBGG2)
#else
			const int busT = 52 * (int)(len / 32);
#endif
			expect(m + 1 >= busT && m + 1 <= busT + 4 + (int)len, "G2 done after the bus's time", m + 1, busT);
			for (int w = 0; w < 64; w++) tick();
			int bad = 0;
			for (u32 i = 0; i < len; i++)
				if (ddr.rd8(to + i) != src[i] && bad++ < 2) printf("  FAIL G2 byte %u (%s): %02X (want %02X)\n", i,
					dir ? "to main RAM" : "to sound RAM", ddr.rd8(to + i), src[i]);
			if (ddr.rd32(to + len) != 0x5EA5EA5E && bad++ < 2) printf("  FAIL G2 wrote past its end\n");
			checks++; if (bad) fails++;
			g2s++;
		}
	}
	// ---------------------------------------------------------------- the coin register (CLK_HZ 10,000: 100 ms = 1,000 clocks)
	auto rd = [&](u32 a) { t->r_req = 1; t->r_we = 0; t->r_addr = a; tick(); tick(); return (u32)t->r_rdata; };
	t->rst = 1; tick(); t->rst = 0; tick();
	t->coin = 0;
	{ const u32 v = rd(0x280); expect(v == 0, "first coin read: 0 (skip the RAM test)", v, 0); }
	t->rst = 1; tick(); t->rst = 0; tick();
	rd(0x280);
	{ const u32 v = rd(0x280); expect(v == 0xF, "coins up", v, 0xF); }
	t->coin = 2; for (int i = 0; i < 10; i++) tick();
	{ const u32 v = rd(0x280); expect(v == 0xD, "coin 2 down", v, 0xD); }
	for (int i = 0; i < 1100; i++) tick();
	{ const u32 v = rd(0x280); expect(v == 0xF, "coin 2 held past 100 ms: up", v, 0xF); }
	t->coin = 0; for (int i = 0; i < 10; i++) tick();
	t->coin = 2; for (int i = 0; i < 10; i++) tick();
	{ const u32 v = rd(0x280); expect(v == 0xD, "coin 2 again", v, 0xD); }
	t->r_req = 1; t->r_we = 1; t->r_addr = 0x284; t->r_wdata = 0x1234; tick(); tick();
	expect(rd(0x284) == 0x30, "0x284 keeps bits 7:4", rd(0x284), 0x30);
	expect(rd(0x288) == 0, "0x288", rd(0x288), 0);
	expect(rd(0x100) == 0xFF, "elsewhere 0xFF", rd(0x100), 0xFF);

	printf("%s: %d of %d checks; %llu Maple transfers, %llu G2 copies, %llu clocks\n", fails ? "FAIL" : "PASS",
		checks - fails, checks, (unsigned long long)frames, (unsigned long long)g2s, (unsigned long long)clocks);
	delete t;
	return fails ? 1 : 0;
}

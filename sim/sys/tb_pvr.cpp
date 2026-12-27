// tb_pvr.cpp <dump.bin> <out.ppm> [-ref ref.ppm] [-cpu] [-p240] [-busy pct] [-lat clocks]: a captured frame (the
// profiler's AWD2 dump: registers, palette, video memory, the polygon stream) played through rtl/holly_pvr.sv as a game
// does it: video memory in DDR3, the palette and the registers written through the register port, TA_LIST_INIT, the
// stream (as the CH2 DMA's, or with -cpu as the CPU's 32-byte blocks), STARTRENDER; then two fields are drawn (480i: both
// row parities) and the frame buffer is written out and compared with the tile core bench's picture of the same dump.
// Also checked: the end-of-list and render-done interrupts, and the background colour fetched from video memory against
// the dump's first vertex. -again: a second picture right behind the first; -loop, -ahead, -pace: pictures a field (see below).
// -rtt: then a render to texture (FB_W_SOF1 bit 24): its render done raised, the game's picture still the one shown, and
// (with -ref) the picture drawn into video memory: 565 whole at 0x400000, rows 2048 bytes apart, then 4444 clipped to
// 512 x 401, every pixel against the reference picture, those outside the clip untouched; the frame buffer kept.
#include "Vtb_pvr_top.h"
#include "verilated.h"
#include "ddr3port.h"
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>

typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
static Vtb_pvr_top *t;
static Ddr3Port ddr;
static u64 clocks;
static const u64 VRAM = 0x39100000, FB = 0x3A000000;
static u32 evSeen[22];
static u64 evAt[22];                    // the clock each event was last seen in
static std::vector<u32> pendSeq;
static u32 parFields, parPic[2], parDrawn[2], parApart;

static unsigned long long buildClocks = 0;   // clocks with a picture's words not yet through the list builder (dbg[0] bit 9)
static void tick()
{
	ddr.before();
	t->ddr_busy = ddr.busy; t->ddr_dout_ready = ddr.doutReady; t->ddr_dout = ddr.dout;
	t->clk = 0; t->eval();
	ddr.after(t->ddr_rd, t->ddr_we, t->ddr_addr, t->ddr_burst, t->ddr_din, t->ddr_be);
	t->clk = 1; t->eval();
	for (int b = 0; b < 22; b++) if ((t->nrm_ev >> b) & 1) { evSeen[b]++; evAt[b] = clocks; }
	if ((t->dbg[0] >> 9) & 1) buildClocks++;
	// the buffers pictures are shown from, in turn (dbg[1]: have_shown bit 3, shown bits 13:12)
	if ((t->dbg[1] >> 3) & 1)
	{
		const u32 s = (t->dbg[1] >> 12) & 3;
		if (pendSeq.empty() || pendSeq.back() != s) pendSeq.push_back(s);
	}
	// 480i: the picture each row parity was last drawn from (a draw's start: fields drawn dbg[127:120] one on, its
	// parity dbg[8], the shown picture's number dbg[7:0]); how far apart the two parities' pictures get
	{
		const u32 fn = (t->dbg[3] >> 24) & 0xff;
		if (fn != parFields)
		{
			parFields = fn;
			const u32 p = (t->dbg[0] >> 8) & 1;
			parPic[p] = t->dbg[0] & 0xff; parDrawn[p]++;  // a parity not drawn yet holds picture 0 (none)
			const int d = (int)(int8_t)(u8)(parPic[0] - parPic[1]);
			const u32 a = (u32)(d < 0 ? -d : d);
			if (a > parApart) parApart = a;
		}
	}
	t->r_req = 0;
	clocks++;
}
static u32 reg(bool we, u32 off, u32 d)
{
	t->r_req = 1; t->r_we = we; t->r_addr = off; t->r_wdata = d;
	tick();
	for (int n = 0; n < 1000; n++) { if (t->r_ack) return t->r_rdata; tick(); }
	printf("register %03X never answered\n", off); exit(2);
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	if (argc >= 2 && !strcmp(argv[1], "-spg"))
	{
		// the sync generator against the scan-out's fields, for the three modes the games set: the Atomiswave's own
		// 31 kHz progressive (FB_R_CTRL.vclk_div 1, 525 lines), 480i and 240p: one vertical blank interrupt a field,
		// every line's horizontal blank interrupt (SPG_HBLANK_INT mode 2), SPG_STATUS's line through all of SPG_LOAD
		struct Mode { const char *name; u32 ctrl, fbctrl, load, vblank, vint; u32 lines; };
		const Mode modes[] = {
			{ "31 kHz progressive", 0x00, 0x800005, 0x020C0359, 0x00280208, 0x00150208, 525 },
			{ "480i", 0x10, 0x5, 0x020C0359, 0x00240204, 0x00150204, 525 },
			{ "240p", 0x00, 0x5, 0x01060359, 0x00120102, 0x00150102, 263 },
		};
		int fails = 0;
		for (const Mode &m : modes)
		{
			t = new Vtb_pvr_top;
			t->p240 = 0; t->swap = 0; t->filt = 0;
			t->rst = 1; for (int i = 0; i < 10; i++) tick(); t->rst = 0; tick();
			reg(true, 0x044, m.fbctrl); reg(true, 0x0D0, m.ctrl); reg(true, 0x0D8, m.load); reg(true, 0x0DC, m.vblank);
			reg(true, 0x0CC, m.vint); reg(true, 0x0C8, 0x2000);
			auto edge = [] { while (!t->vblank) tick(); while (t->vblank) tick(); };
			for (int f = 0; f < 3; f++) edge();
			memset(evSeen, 0, sizeof evSeen);
			u32 maxLine = 0;
			for (int f = 0; f < 4; f++)
			{
				while (!t->vblank) { tick(); if (clocks % 97 == 0) { const u32 l = reg(false, 0x10C, 0) & 0x3FF; if (l > maxLine) maxLine = l; } }
				while (t->vblank) { tick(); if (clocks % 97 == 0) { const u32 l = reg(false, 0x10C, 0) & 0x3FF; if (l > maxLine) maxLine = l; } }
			}
			const bool ok = evSeen[3] == 4 && evSeen[5] >= 4 * (m.lines - 2) && evSeen[5] <= 4 * (m.lines + 2) && maxLine + 3 >= m.lines - 1;
			printf("  %-19s 4 fields: %u vertical blank interrupts, %u horizontal (%u a field), lines up to %u: %s\n", m.name,
				evSeen[3], evSeen[5], evSeen[5] / 4, maxLine, ok ? "ok" : "WRONG");
			fails += !ok;
			delete t;
		}
		printf("%s: sync generator, %d of 3 modes wrong\n", fails ? "FAIL" : "PASS", fails);
		return fails ? 1 : 0;
	}
	if (argc >= 2 && !strcmp(argv[1], "-gun"))
	{
		// the light gun's line (Flycast's spg_line_sched): an aim at a random moment, then SB_MDST's clear at the aimed
		// line with SPG_TRIGGER_POS = {line, dot} from the games' gun tables (holly_pvr.sv: the 31 kHz table, or the
		// 15 kHz one when interlaced or for an older library's game, or Sega Clay Challenge's own default calibration:
		// one dot and one line a pixel from dot 531, line 295), the lowest bits changing from aim to aim; off the
		// screen, or a line the counter never reaches, the clear comes with vblank-in and the register stays
		struct Mode { const char *name; u32 ctrl, fbctrl, load, vblank, vint; };
		const Mode modes[] = {
			{ "31 kHz progressive", 0x00, 0x800005, 0x020C0359, 0x00280208, 0x00150208 },
			{ "480i", 0x10, 0x5, 0x020C0359, 0x00240204, 0x00150204 },
			{ "240p", 0x00, 0x5, 0x01060359, 0x00120102, 0x00150102 },
		};
		int fails = 0, aims = 0, hits = 0;
		u32 rng = 4711;
		auto rnd = [&] { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; };
		for (const Mode &m : modes)
		{
			t = new Vtb_pvr_top;
			t->p240 = 0; t->swap = 0; t->filt = 0;
			t->rst = 1; for (int i = 0; i < 10; i++) tick(); t->rst = 0; tick();
			reg(true, 0x044, m.fbctrl); reg(true, 0x0D0, m.ctrl); reg(true, 0x0D8, m.load); reg(true, 0x0DC, m.vblank);
			reg(true, 0x0CC, m.vint); reg(true, 0x0C8, 0x2000);
			for (int f = 0; f < 3; f++) { while (!t->vblank) tick(); while (t->vblank) tick(); }
			u32 flip = 0, pos = reg(false, 0x0C4, 0);
			const u32 total = (m.load >> 16) + 1;
			for (int k = 0; k < 40; k++)
			{
				for (u32 w = rnd() % 900000; w; w--) tick();
				const bool off = rnd() % 5 == 0;
				const u32 x = rnd() % 640, y = rnd() % 480;
				const u32 tab = rnd() % 3;
				const bool t15 = tab == 1, tc = tab == 2;
				u32 line = 0, hpos = 0;
				if (!off)
				{
					const bool t = !tc && ((m.ctrl & 0x10) || t15), xl = x < 320, yl = y < 240;
					const u32 ox = ((xl ? 320 - x : x - 320) * (tc ? 1024 : t ? (xl ? 1067 : 889) : (xl ? 915 : 1018))) >> 10;
					const u32 oy = ((yl ? 240 - y : y - 240) * (tc ? 1024 : t ? (yl ? 527 : 502) : (yl ? 930 : 934))) >> 10;
					line = ((tc ? 295 : t ? 152 : 300) + (yl ? -(int)oy : (int)oy)) ^ ((flip >> 1) & 1);
					hpos = ((tc ? 531 : t ? 620 : 695) + (xl ? -(int)ox : (int)ox)) ^ (flip & 1);
					flip++;
				}
				const bool reach = !off && line < total;
				t->lg_set = 1; t->lg_off = off; t->lg_x = x; t->lg_y = y; t->lg_t15 = t15; t->lg_tc = tc; tick(); t->lg_set = 0;
				u64 vbi = evSeen[3];
				int n = 0;
				bool atVbi = false, ok0 = true;
				while (!t->lg_mdclr && n < 4000000) { tick(); n++; }
				atVbi = evSeen[3] != vbi;
				// the aimed line already passed in this field: vblank-in's clear first (the register as it was), the
				// line's in the next field
				if (reach && atVbi && (reg(false, 0x10C, 0) & 0x3FF) != line)
				{
					if (reg(false, 0x0C4, 0) != pos) { ok0 = false; }
					tick();
					while (!t->lg_mdclr && n < 4000000) { tick(); n++; }
				}
				const u32 cur = reg(false, 0x10C, 0) & 0x3FF, got = reg(false, 0x0C4, 0);
				aims++;
				bool ok = ok0 && n < 4000000;
				if (reach) { ok = ok && got == ((line << 16) | hpos) && cur == line; pos = (line << 16) | hpos; hits++; }
				else ok = ok && got == pos && atVbi;
				if (!ok && fails++ < 10)
					printf("  FAIL %s aim %d (%u, %u)%s: SPG_TRIGGER_POS %08X (want %08X), line %u, %d clocks, vblank-in %d\n", m.name, k, x, y,
						off ? " off the screen" : "", got, reach ? (line << 16) | hpos : pos, cur, n, atVbi);
			}
			delete t;
		}
		printf("%s: light gun, %d aims (%d on a line), %d wrong\n", fails ? "FAIL" : "PASS", aims, hits, fails);
		return fails ? 1 : 0;
	}
	if (argc >= 2 && (!strcmp(argv[1], "-fbcopy") || !strcmp(argv[1], "-fbcopy-vga")))
	{
		// the CPU's own frame buffer: a 565 picture over the 32-bit path, 640 x 480 interlaced (SOF2 the odd lines), or
		// with -fbcopy-vga 640 x 480 progressive as the BIOS sets it (31 kHz, the lines one after the other), no
		// STARTRENDER: after three fields the scan-out's frame buffer must hold it, every pixel
		const bool vga = !strcmp(argv[1], "-fbcopy-vga");
		t = new Vtb_pvr_top;
		t->p240 = 0; t->swap = 0; t->filt = 0;
		auto map32 = [](u32 o) { o &= 0x7fffff; return (o & 3) | ((o & 0x3ffffc) << 1) | (((o >> 22) & 1) << 2); };
		const u32 sof1 = 0x200000, sof2 = sof1 + 1280;     // a line of 640 x 2 bytes; the fields interleaved
		auto pix = [](int x, int y) { return (uint16_t)((x * 31 / 639) << 11 | (y * 63 / 479) << 5 | ((x ^ y) & 31)); };
		for (int y = 0; y < 480; y++)
			for (int x = 0; x < 640; x += 2)
			{
				const u32 o = vga ? sof1 + (u32)y * 1280 + 2 * x : ((y & 1) ? sof2 : sof1) + (u32)(y >> 1) * 2560 + 2 * x;
				const u32 w = pix(x, y) | (u32)pix(x + 1, y) << 16;
				for (int b = 0; b < 4; b++) ddr.wr8(VRAM + map32(o) + b, (uint8_t)(w >> (8 * b)));
			}
		t->rst = 1; for (int i = 0; i < 10; i++) tick(); t->rst = 0; tick();
		reg(true, 0x0D0, vga ? 0x00 : 0x10);             // SPG_CONTROL: interlace (or not)
		reg(true, 0x0D8, 0x020C0359);                    // SPG_LOAD 525 lines
		reg(true, 0x0DC, 0x00240204);                    // SPG_VBLANK
		reg(true, 0x050, sof1); reg(true, 0x054, sof2);  // FB_R_SOF1/2
		if (vga) reg(true, 0x05C, (1 << 20) | (479 << 10) | 319);   // FB_R_SIZE: 320 longwords, 480 lines, modulus 1
		else reg(true, 0x05C, (321 << 20) | (239 << 10) | 319); // 240 lines, the other field between (modulus 320 + 1)
		reg(true, 0x044, vga ? 0x800005 : 0x5);          // FB_R_CTRL: on, 565 (VGA: the pixel clock undivided)
		for (int f = 0; f < 4; f++) { while (!t->vblank) tick(); while (t->vblank) tick(); }
		for (int i = 0; i < 400000; i++) tick();
		int bad = 0;
		for (int y = 0; y < 480; y++)
			for (int x = 0; x < 640; x++)
			{
				const uint16_t p = pix(x, y);
				const u32 want = (u32)((p >> 11) << 3 | (p >> 13)) << 16 | (u32)(((p >> 5) & 63) << 2 | ((p >> 9) & 3)) << 8
					| ((p & 31) << 3 | ((p >> 2) & 7));
				const u32 got = ddr.rd32(FB + (u64)y * 4096 + 4 * x) & 0xffffff;
				if (got != want && bad++ < 5) printf("  FAIL pixel %d,%d: %06X (want %06X)\n", x, y, got, want);
			}
		printf("%s: frame buffer copy (%s), %d pixels differ\n", bad ? "FAIL" : "PASS", vga ? "progressive" : "interlaced", bad);
		return bad ? 1 : 0;
	}
	if (argc < 3) { printf("usage: tb_pvr dump.bin out.ppm [-ref ref.ppm] [-cpu] [-p240]\n"); return 2; }
	const char *ref = nullptr;
	bool viaCpu = false, p240 = false, again = false, idle = false, palAfter = false, srLate = false, rtt = false;
	int elasticT = 0;
	int loopN = 0, loopHalf = 0, aheadN = 0, pipeN = 0, paceN = 0, pacePct = 100;
	for (int i = 3; i < argc; i++)
	{
		if (!strcmp(argv[i], "-ref")) ref = argv[++i];
		else if (!strcmp(argv[i], "-again")) again = true;
		else if (!strcmp(argv[i], "-rtt")) rtt = true;
		else if (!strcmp(argv[i], "-palafter")) palAfter = true;
		else if (!strcmp(argv[i], "-srlate")) srLate = true;
		else if (!strcmp(argv[i], "-idle")) idle = true;
		else if (!strcmp(argv[i], "-loop")) loopN = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-ahead")) aheadN = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-pipe")) pipeN = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-pace")) { paceN = atoi(argv[++i]); pacePct = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-loop2")) { loopN = atoi(argv[++i]); loopHalf = 1; }
		else if (!strcmp(argv[i], "-cpu")) viaCpu = true;
		else if (!strcmp(argv[i], "-p240")) p240 = true;
		else if (!strcmp(argv[i], "-elastic")) elasticT = 1;
		else if (!strcmp(argv[i], "-elastic0")) elasticT = 2;
		else if (!strcmp(argv[i], "-busy")) ddr.busyPct = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-lat")) ddr.lat = atoi(argv[++i]);
	}
	FILE *f = fopen(argv[1], "rb");
	if (!f) { printf("cannot open %s\n", argv[1]); return 2; }
	std::vector<u8> d;
	{ u8 b[65536]; size_t n; while ((n = fread(b, 1, sizeof b, f)) > 0) d.insert(d.end(), b, b + n); }
	fclose(f);
	auto rd32 = [&](size_t o) { u32 v; memcpy(&v, &d[o], 4); return v; };
	if (rd32(0) != 0x32445741) { printf("%s: not an AWD2 dump\n", argv[1]); return 2; }
	u32 head[11]; for (int i = 0; i < 11; i++) head[i] = rd32(4 * i);
	size_t o = 44;
	const size_t palAt = o; o += 4096;
	const u32 nstrips = head[6] + head[7] + head[8];
	const size_t stripsAt = o; o += 28 * nstrips;
	const size_t vertsAt = o; o += 28 * head[9];
	const size_t vramAt = o; o += head[10];
	const u32 nreg = rd32(o); const size_t regAt = o + 4; o += 4 + nreg;
	const u32 nta = rd32(o); const size_t taAt = o + 4;
	auto preg = [&](u32 off) { return rd32(regAt + off); };
	// the dump's background (as mkimg.py: the first opaque strip's first vertex)
	u32 wantBg = 0;
	if (head[6] > 0 && rd32(stripsAt + 24) >= 3)
	{
		const size_t v = vertsAt + 28 * rd32(stripsAt + 20);
		wantBg = (u32)d[v + 15] << 24 | (u32)d[v + 12] << 16 | (u32)d[v + 13] << 8 | d[v + 14];
	}
	t = new Vtb_pvr_top;
	t->p240 = p240; t->swap = 0; t->filt = 0;
	// video memory
	for (u32 a = 0; a < head[10]; a += 8) { u64 w; memcpy(&w, &d[vramAt + a], 8); ddr.word((u32)((VRAM + a) >> 3)) = w; }
	t->rst = 1; for (int i = 0; i < 10; i++) tick(); t->rst = 0; tick();
	// the registers the logic uses, then the palette
	static const u32 regs[] = { 0x02C, 0x07C, 0x098, 0x020, 0x088, 0x08C, 0x074, 0x0C8, 0x0CC, 0x0D0, 0x0D8, 0x0DC, 0x108, 0x0E4 };
	for (u32 r : regs) reg(true, r, preg(r));

	for (u32 i = 0; i < 1024; i++) reg(true, 0x1000 + 4 * i, rd32(palAt + 4 * i));
	reg(true, 0x0B0, preg(0x0B0)); reg(true, 0x0B8, preg(0x0B8));     // the fog: FOG_COL_RAM, FOG_DENSITY, FOG_TABLE
	for (u32 i = 0; i < 128; i++) reg(true, 0x200 + 4 * i, preg(0x200 + 4 * i));
	reg(true, 0x128, preg(0x020));               // TA_ISP_BASE: the picture STARTRENDER will ask for
	reg(true, 0x144, 0x80000000);                // TA_LIST_INIT
	tick(); tick();
	// the stream
	const u32 nw = nta / 4;
	auto stream = [&]() {
		u32 sent = 0;
		const u64 t0 = clocks;
		while (sent < nw && clocks - t0 < 50000000)
		{
			const u32 w = rd32(taAt + 4 * sent);
			if (viaCpu) { t->tw_valid = 1; t->tw_data = w; t->tw_last = ((sent & 7) == 7) || sent + 1 == nw; t->c2_valid = 0; }
			else { t->c2_valid = 1; t->c2_data = w; t->tw_valid = 0; }
			t->clk = 0; t->eval();
			const bool took = viaCpu ? t->tw_ready : t->c2_ready;
			tick();
			if (took) sent++;
		}
		t->tw_valid = 0; t->c2_valid = 0;
		return clocks - t0;
	};
	int elasticBad = 0;
	if (elasticT)
	{
		// -elastic: the elastic vblank. The scene is sent a block at a time from 1,000,000 clocks after a vblank-in
		// interrupt, so that it is still being sent at the next vblank-in line: the interrupt must wait for the scene's
		// end (and no more than the 32,768 clocks of quiet and the list builder's last words after it), the vblank-out
		// after it (on its own line if that comes later, else 16,383 clocks behind). -elastic0: the same with the option off: the interrupt on its line, a field after the last.
		t->elastic = (elasticT == 1);
		const u32 v0 = evSeen[3];
		while (evSeen[3] < v0 + 3) tick();        // the third: the counter is in step with the scan-out by then
		const u64 tv = clocks;
		for (int i = 0; i < 1000000; i++) tick();
		const u32 v1 = evSeen[3], o1 = evSeen[4];
		u32 gap = 700000 / (nw / 8 + 1); if (gap > 20000) gap = 20000;
		u32 sent = 0;
		while (sent < nw)
		{
			const u32 w = rd32(taAt + 4 * sent);
			t->tw_valid = 1; t->tw_data = w; t->tw_last = ((sent & 7) == 7) || sent + 1 == nw; t->c2_valid = 0;
			t->clk = 0; t->eval();
			const bool took = t->tw_ready;
			tick();
			if (took) { sent++; if ((sent & 7) == 0) { t->tw_valid = 0; for (u32 i = 0; i < gap; i++) tick(); } }
		}
		t->tw_valid = 0;
		const u64 te = clocks;
		const u32 during = evSeen[3] - v1;
		while (evSeen[3] == v1 && clocks - te < 3000000) tick();
		const u64 ti = evAt[3];
		while (evSeen[4] == o1 && clocks - te < 3000000) tick();
		printf("  elastic %s: scene sent from %llu to %llu clocks after a vblank-in; the next vblank-in at %llu (%lld after the scene's end), "
			"vblank-out %lld after it, %u while it was sent\n", elasticT == 1 ? "on" : "off", (unsigned long long)1000000,
			(unsigned long long)(te - tv), (unsigned long long)(ti - tv), (long long)(ti - te), (long long)(evAt[4] - ti), during);
		if (elasticT == 1) elasticBad = !(during == 0 && ti > te && ti - te < 200000 && evAt[4] > ti);
		else elasticBad = !(during == 1 && ti - tv > 1300000 && ti - tv < 1400000);
		printf("  elastic: %s\n", elasticBad ? "WRONG" : "ok");
		for (int i = 0; i < 1000; i++) tick();
	}
	const u64 streamClocks = elasticT ? 0 : stream();
	for (int i = 0; i < 1000; i++) tick();
	auto eols = [] { return evSeen[7] + evSeen[8] + evSeen[9] + evSeen[10] + evSeen[21]; };
	u32 eolSeen = eols();
	const u32 wsof = 0x0CA000;
	if (loopN)
	{
		// -loop n: n pictures the way a game that draws every field sends them (Metal Slug 6's title and rankings):
		// at a vertical blank the display moves to the frame buffer drawn last, STARTRENDER for the list sent before;
		// at render done the TA is set up again and the next list sent. -loop2: a picture every second blank.
		// Counted: pictures whose render done or end-of-list interrupts did not come, and the fields drawn.
		reg(true, 0x044, 0x800005);
		u32 noDone = 0, noEol = 0, slowStream = 0;
		const u32 f0 = (u32)((t->dbg[3] >> 24) & 0xff);
		u32 fprev = f0, total = 0, gaps = 0, gapMax = 0, gapRun = 0;
		for (int f = 0; f < loopN; f++)
		{
			for (int k = 0; k <= loopHalf; k++) { while (t->vblank) tick(); while (!t->vblank) tick(); }
			// -srlate: STARTRENDER about 300 clocks before the next blank begins, as a game that sends it late in the
			// field (the field's length taken from the last two blanks)
			static u64 fieldLen = 0;
			if (srLate && !fieldLen) {      // a field's length: from this blank's start to the next one's
				const u64 b0 = clocks; while (t->vblank) tick(); while (!t->vblank) tick(); fieldLen = clocks - b0;
			}
			const u64 lastBlank = clocks;
			if (srLate && fieldLen > 40000) { while (clocks - lastBlank < fieldLen - 300 - 60) tick(); }
			else for (int i = 0; i < 20000; i++) tick();
			reg(true, 0x050, (f & 1) ? 0x06A000 : 0x46A000);
			reg(true, 0x054, ((f & 1) ? 0x06A000 : 0x46A000) + 0x500);
			reg(true, 0x060, (f & 1) ? 0x46A000 : 0x06A000);
			const u32 d0 = evSeen[2];
			reg(true, 0x014, 1);
			u64 t1 = clocks;
			while (evSeen[2] == d0 && clocks - t1 < 3000000) tick();
			if (evSeen[2] == d0) noDone++;
			for (int i = 0; i < 30000; i++) tick();
			const u32 e0 = eols();
			reg(true, 0x008, 1); reg(true, 0x008, 0);
			reg(true, 0x128, preg(0x020));
			reg(true, 0x144, 0x80000000);
			const u64 sc = stream();
			if (sc >= 50000000) slowStream++;
			t1 = clocks;
			while (eols() - e0 < eolSeen && clocks - t1 < 3000000) tick();
			if (eols() - e0 < eolSeen) noEol++;
			const u32 fn = (u32)((t->dbg[3] >> 24) & 0xff);
			const u32 df = (fn - fprev) & 0xff;
			total += df; fprev = fn;
			if (df == 0) { gaps++; gapRun++; if (gapRun > gapMax) gapMax = gapRun; } else gapRun = 0;
		}
		printf("%s: -loop%s %d pictures: fields drawn %u, pictures with no field drawn %u (longest run %u), no render done %u,"
			" no end of list %u, stream stuck %u, late %u; parities drawn %u + %u, their pictures apart up to %u\n", argv[1],
			loopHalf ? "2" : "", loopN, total, gaps, gapMax, noDone, noEol, slowStream, (t->dbg[3] >> 16) & 0xff, parDrawn[0],
			parDrawn[1], parApart);
		return (noDone || noEol || slowStream || gapMax > 2 || parApart > 2) ? 1 : 0;
	}
	if (pipeN)
	{
		// -pipe n: a game that sends the next picture at once (Dolphin Blue): STARTRENDER for the list that is in,
		// TA_LIST_INIT and the stream again right behind it, then the wait for render done. Counted: the clocks a
		// picture takes from one STARTRENDER to the next, the streams' clocks, and as in -loop the pictures whose
		// interrupts did not come and the fields drawn.
		reg(true, 0x044, 0x800005);
		u32 noDone = 0, noEol = 0, slowStream = 0;
		u64 scSum = 0, scMax = 0;
		u32 fprev = (u32)((t->dbg[3] >> 24) & 0xff), total = 0, gaps = 0, gapMax = 0, gapRun = 0;
		const u64 c0 = clocks;
		for (int f = 0; f < pipeN; f++)
		{
			reg(true, 0x050, (f & 1) ? 0x06A000 : 0x46A000);
			reg(true, 0x054, ((f & 1) ? 0x06A000 : 0x46A000) + 0x500);
			reg(true, 0x060, (f & 1) ? 0x46A000 : 0x06A000);
			const u32 d0 = evSeen[2], e0 = eols();
			reg(true, 0x014, 1);
			u64 t1 = clocks;
			reg(true, 0x144, 0x80000000);
			const u64 sc = stream();
			if (sc >= 50000000) slowStream++;
			scSum += sc; if (sc > scMax) scMax = sc;
			while (evSeen[2] == d0 && clocks - t1 < 8000000) tick();
			if (evSeen[2] == d0) noDone++;
			while (eols() - e0 < eolSeen && clocks - t1 < 8000000) tick();
			if (eols() - e0 < eolSeen) noEol++;
			const u32 fn = (u32)((t->dbg[3] >> 24) & 0xff);
			const u32 df = (fn - fprev) & 0xff;
			total += df; fprev = fn;
			if (df == 0) { gaps++; gapRun++; if (gapRun > gapMax) gapMax = gapRun; } else gapRun = 0;
		}
		printf("  -pipe: %llu clocks a picture; streams: alone %llu clocks, behind a STARTRENDER %llu on average, %llu at most\n",
			(unsigned long long)((clocks - c0) / pipeN), (unsigned long long)streamClocks, (unsigned long long)(scSum / pipeN),
			(unsigned long long)scMax);
		printf("%s: -pipe %d pictures: fields drawn %u, pictures with no field drawn %u (longest run %u), no render done %u,"
			" no end of list %u, stream stuck %u, late %u; parities drawn %u + %u, their pictures apart up to %u\n", argv[1],
			pipeN, total, gaps, gapMax, noDone, noEol, slowStream, (t->dbg[3] >> 16) & 0xff, parDrawn[0], parDrawn[1], parApart);
		return (noDone || noEol || slowStream) ? 1 : 0;
	}
	if (paceN)
	{
		// -pace n pct: n pictures from a game whose own work on one takes pct% of a field, give or take a quarter, and
		// which goes on once the last one is shown (its STARTRENDER falls anywhere in the field: Dolphin Blue).
		// Counted: the fields a picture stays, and the drawings that ran over a blank.
		reg(true, 0x044, 0x800005);
		u32 rng = 4711, noDone = 0;
		auto pic = [] { return t->dbg[0] & 0xff; };
		auto lateN = [] { return (t->dbg[3] >> 16) & 0xff; };
		u64 c0 = 0, wait = 0; u32 l0 = 0;
		for (int f = 0; f < paceN; f++)
		{
			const u64 t0 = clocks;
			const u32 p0 = pic(), d0 = evSeen[2];
			reg(true, 0x050, (f & 1) ? 0x06A000 : 0x46A000);
			reg(true, 0x054, ((f & 1) ? 0x06A000 : 0x46A000) + 0x500);
			reg(true, 0x060, (f & 1) ? 0x46A000 : 0x06A000);
			reg(true, 0x014, 1);
			reg(true, 0x144, 0x80000000);
			stream();
			while (pic() == p0 && clocks - t0 < 8000000) tick();
			if (f >= 2) wait += clocks - t0;
			if (pic() == p0 || evSeen[2] == d0) noDone++;
			if (f == 1) { c0 = clocks; l0 = lateN(); }
			rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
			const u64 work = (u64)1351350 * pacePct / 100 * (75 + rng % 51) / 100;
			while (clocks - t0 < work) tick();
		}
		printf("%s: -pace %d pictures at %d%%: %.2f fields a picture, shown %.2f fields after its STARTRENDER, %u ran over a blank, not shown %u;"
			" the parities' pictures apart up to %u\n", argv[1], paceN, pacePct, (double)(clocks - c0) / 1351350 / (paceN - 2),
			(double)wait / 1351350 / (paceN - 2),
			(lateN() - l0) & 0xff, noDone, parApart);
		return noDone ? 1 : 0;
	}
	if (aheadN)
	{
		// -ahead n: Metal Slug 6's way: two TA regions, a picture built a field ahead of its render. The first list
		// (region A, TA_ISP_BASE = the dump's PARAM_BASE) is in; region B's list (bit 23 flipped: another region to the
		// list buffers' keys, the same background in video memory) is begun and sent. Then each field: STARTRENDER of
		// the region built two fields back, and after its render done SOFTRESET + TA_LIST_INIT of that same region
		// twice and the stream. Every picture must be drawn: counted are pictures with no field drawn.
		const u32 rA = preg(0x020), rB = rA ^ 0x800000;
		reg(true, 0x044, 0x800005);
		reg(true, 0x008, 1); reg(true, 0x008, 0);
		reg(true, 0x128, rB);
		reg(true, 0x144, 0x80000000);
		stream();
		for (int i = 0; i < 1000; i++) tick();
		u32 noDone = 0, noEol = 0, slowStream = 0;
		u64 scSum = 0, scMax = 0;	// the streams' clocks, each sent while the picture before is drawn
		u32 fprev = (u32)((t->dbg[3] >> 24) & 0xff), total = 0, gaps = 0, gapMax = 0, gapRun = 0;
		const u64 b0 = buildClocks;
		for (int f = 0; f < aheadN; f++)
		{
			while (t->vblank) tick(); while (!t->vblank) tick();
			for (int i = 0; i < 20000; i++) tick();
			const u32 r = (f & 1) ? rB : rA;
			reg(true, 0x050, (f & 1) ? 0x06A000 : 0x46A000);
			reg(true, 0x054, ((f & 1) ? 0x06A000 : 0x46A000) + 0x500);
			reg(true, 0x060, (f & 1) ? 0x46A000 : 0x06A000);
			reg(true, 0x020, r);
			const u32 d0 = evSeen[2];
			reg(true, 0x014, 1);
			u64 t1 = clocks;
			while (evSeen[2] == d0 && clocks - t1 < 3000000) tick();
			if (evSeen[2] == d0) noDone++;
			const u32 e0 = eols();
			for (int k = 0; k < 2; k++)
			{
				reg(true, 0x008, 1); reg(true, 0x008, 0);
				reg(true, 0x128, r);
				reg(true, 0x144, 0x80000000);
			}
			const u64 sc = stream();
			if (sc >= 50000000) slowStream++;
			scSum += sc; if (sc > scMax) scMax = sc;
			t1 = clocks;
			while (eols() - e0 < eolSeen && clocks - t1 < 3000000) tick();
			if (eols() - e0 < eolSeen) noEol++;
			const u32 fn = (u32)((t->dbg[3] >> 24) & 0xff);
			const u32 df = (fn - fprev) & 0xff;
			total += df; fprev = fn;
			if (df == 0) { gaps++; gapRun++; if (gapRun > gapMax) gapMax = gapRun; } else gapRun = 0;
		}
		for (int i = 0; i < 3000000 && ((t->dbg[0] >> 9) & 1); i++) tick();
		printf("  -ahead: a picture's words are through the list builder %llu clocks after its first, on average, the one before being drawn\n",
			(unsigned long long)((buildClocks - b0) / (aheadN ? aheadN : 1)));
		printf("  -ahead streams: alone %llu clocks, while drawing %llu on average, %llu at most\n",
			(unsigned long long)streamClocks, (unsigned long long)(scSum / (aheadN ? aheadN : 1)), (unsigned long long)scMax);
		printf("%s: -ahead %d pictures: fields drawn %u, pictures with no field drawn %u (longest run %u), no render done %u,"
			" no end of list %u, stream stuck %u, late %u; parities drawn %u + %u, their pictures apart up to %u\n", argv[1],
			aheadN, total, gaps, gapMax, noDone, noEol, slowStream, (t->dbg[3] >> 16) & 0xff, parDrawn[0], parDrawn[1], parApart);
		return (noDone || noEol || slowStream || gapMax > 1 || gaps * 8 > (u32)aheadN || parApart > 2) ? 1 : 0;
	}
	if (idle)
	{
		// the display on, reading the frame buffer the picture is drawn into, as a game sets it
		reg(true, 0x060, wsof);                  // FB_W_SOF1
		reg(true, 0x050, wsof);                  // FB_R_SOF1
		reg(true, 0x044, 0x800005);              // FB_R_CTRL: on, 565, 31 kHz
	}
	reg(true, 0x014, 1);                         // STARTRENDER
	u32 eolAgain = 0;
	if (again)
	{
		// the next picture at once, as a game does it: TA_LIST_INIT at the same TA_ISP_BASE while the first picture is
		// still being finished, the stream again, STARTRENDER: the same end-of-list interrupts, the same picture, shown
		// from the new buffer
		reg(true, 0x144, 0x80000000);
		const u64 s2 = stream();
		printf("  again: the second stream took %llu clocks (the first %llu)\n", (unsigned long long)s2,
			(unsigned long long)streamClocks);
		for (int i = 0; i < 1000; i++) tick();
		eolAgain = eols() - eolSeen;
		// -palafter: the second STARTRENDER while the first picture is being drawn, as in a game's busy scene
		if (palAfter) { const u64 tw = clocks; while (!(t->dbg[1] & 1) && clocks - tw < 4000000) tick(); }
		reg(true, 0x014, 1);
	}
	if (palAfter)
	{
		// -palafter: the palette written over soon after the last STARTRENDER, as a game writes its next frame's colours
		// (the picture must keep the palette of its STARTRENDER: with -again its hand-over waits for the first drawing)
		for (int i = 0; i < 1200; i++) tick();
		for (u32 i = 0; i < 1024; i++) reg(true, 0x1000 + 4 * i, ~rd32(palAt + 4 * i) ^ (i * 0x9E3779B9u));
	}
	// render done, then the next two fields drawn
	u64 t1 = clocks;
	// (a STARTRENDER before the last one's render done moves that one's time on, as Flycast's scheduler does: one)
	while (!evSeen[2] && clocks - t1 < 2000000) tick();
	const u64 rdClocks = clocks - t1;
	const u32 f0 = (u32)((t->dbg[3] >> 24) & 0xff);   // fields drawn (dbg[127:120])
	u64 t2 = clocks;
	while (((t->dbg[3] >> 24) & 0xff) < f0 + 2 && clocks - t2 < 6000000) tick();
	// wait for the last field's drawing to end
	while ((t->dbg[1] & 1) && clocks - t2 < 8000000) tick();
	for (int i = 0; i < 200000; i++) tick();
	if (again)
	{
		// the second picture's lists may be finished a field and more after its STARTRENDER: wait until it is shown
		// and drawn
		const u64 t3 = clocks;
		while ((pendSeq.empty() || pendSeq.back() == 0) && clocks - t3 < 8000000) tick();
		const u32 f1 = (u32)((t->dbg[3] >> 24) & 0xff);
		while (((t->dbg[3] >> 24) & 0xff) < f1 + 2 && clocks - t3 < 16000000) tick();
		while ((t->dbg[1] & 1) && clocks - t3 < 20000000) tick();
		for (int i = 0; i < 200000; i++) tick();
	}
	auto edge = [] { while (!t->vblank) tick(); while (t->vblank) tick(); };
	auto drawn = [] { return (u32)((t->dbg[3] >> 24) & 0xff); };
	u32 idleKept = 0, idleCopy = 0;
	// -rtt: the next picture rendered into texture memory, as Demolish Fist's character select does every other frame
	// (its render to texture after its picture): render done comes, and the picture shown stays the game's
	bool rttDone = false; size_t rttShown = 0, rttShownBefore = 0;
	if (rtt)
	{
		rttShownBefore = pendSeq.size();
		const u32 rd0 = evSeen[2];
		reg(true, 0x144, 0x80000000);
		stream();
		reg(true, 0x060, 0x01000000 | 0x200000);   // FB_W_SOF1: texture memory
		reg(true, 0x014, 1);
		const u64 tr = clocks;
		while (evSeen[2] == rd0 && clocks - tr < 4000000) tick();
		rttDone = evSeen[2] != rd0;
		for (int f = 0; f < 3; f++) edge();
		while ((t->dbg[1] & 1)) tick();
		for (int i = 0; i < 200000; i++) tick();
		rttShown = pendSeq.size();
	}
	if (idle)
	{
		// eight fields with no STARTRENDER: the picture stays (drawn once, two fields; nothing more is drawn), also
		// with video memory written over meanwhile, as a game loading the next scene's textures does
		for (u32 a = 0; a < head[10]; a += 8) ddr.word((u32)((VRAM + a) >> 3)) = 0x5A5AA5A5F00F0FF0ull ^ a;
		const u32 d0 = drawn();
		for (int f = 0; f < 8; f++) edge();
		while ((t->dbg[1] & 1)) tick();
		for (int i = 0; i < 200000; i++) tick();
		idleKept = (drawn() - d0) & 0xff;
	}
	// the frame buffer
	FILE *of = fopen(argv[2], "wb");
	fprintf(of, "P6\n640 480\n255\n");
	std::vector<u8> pic(640 * 480 * 3);
	for (int y = 0; y < 480; y++)
		for (int x = 0; x < 640; x++)
		{
			const u32 p = ddr.rd32(FB + (u64)y * 4096 + 4 * x);
			u8 *q = &pic[3 * (y * 640 + x)];
			q[0] = (u8)(p >> 16); q[1] = (u8)(p >> 8); q[2] = (u8)p;
		}
	fwrite(pic.data(), 1, pic.size(), of);
	fclose(of);
	const u32 dbg0 = t->dbg[0], dbg3 = t->dbg[3];
	printf("%s: %u stream words in %llu clocks (%s), end-of-list interrupts %u, render done after %llu clocks, fields %u,"
		" late %u, dropped %u", argv[1], nw, (unsigned long long)streamClocks, viaCpu ? "CPU" : "CH2", eolSeen,
		(unsigned long long)rdClocks, (dbg3 >> 24) & 0xff, (dbg3 >> 16) & 0xff, (u32)((t->dbg[1] >> 16) & 0xffff));
	(void)dbg0;
	int rc = 0;
	if (idle)
	{
		// the display moved to a buffer the CPU fills: drawing stops, the copy takes over
		reg(true, 0x050, 0x400000);
		const u32 d0 = drawn();
		for (int f = 0; f < 8; f++) edge();
		idleCopy = (drawn() - d0) & 0xff;
		const bool ok = idleKept == 0 && idleCopy == 0;
		printf(", idle: %u fields drawn after the picture's two, %u with the display elsewhere%s", idleKept, idleCopy, ok ? "" : " WRONG");
		if (!ok) rc = 1;
	}
	if (again)
	{
		// the first picture is built in buffer 0 (none shown or waiting then), the second must be shown from another
		const bool ok = eolAgain == eolSeen && !pendSeq.empty() && pendSeq.back() != 0;
		printf(", again: end-of-list interrupts %u, shown from buffers", eolAgain);
		for (u32 b : pendSeq) printf(" %u", b);
		if (!ok) { printf(" WRONG"); rc = 1; }
	}
	if (rtt)
	{
		const bool ok = rttDone && rttShown == rttShownBefore;
		printf(", rtt: render done %s, buffers shown %zu -> %zu%s", rttDone ? "yes" : "no", rttShownBefore, rttShown, ok ? "" : " WRONG");
		if (!ok) rc = 1;
	}
	if (ref)
	{
		FILE *rf = fopen(ref, "rb");
		if (!rf) { printf("\ncannot open %s\n", ref); return 2; }
		char hdr[64]; int w, h, mx;
		if (fscanf(rf, "%2s %d %d %d", hdr, &w, &h, &mx) != 4) return 2;
		fgetc(rf);
		std::vector<u8> rp(w * h * 3);
		if (fread(rp.data(), 1, rp.size(), rf) != rp.size()) return 2;
		fclose(rf);
		int diff = 0;
		for (int i = 0; i < 640 * 480; i++)
			if (memcmp(&pic[3 * i], &rp[3 * i], 3)) diff++;
		printf(", against the reference: %d pixels differ", diff);
		if (diff) rc = 1;
		if (rtt)
		{
			// the picture as a render to texture into video memory, as Maximum Speed (565, 640 x 480 into a 1024-wide
			// texture) and Demolish Fist (4444, clipped to 512 columns) ask; video memory there filled first
			const u32 at = 0x400000, stride = 2048;
			struct Case { u32 fmt, xmax, ymax; } cases[2] = { { 1, 639, 479 }, { 2, 511, 400 } };
			for (const Case& c : cases)
			{
				for (u32 y = 0; y < 482; y++)
					for (u32 x = 0; x < stride; x += 8) ddr.word((u32)((VRAM + at + y * stride + x) >> 3)) = 0xA5A55A5A0FF0F00Full ^ (y * 977 + x);
				const u32 r0 = (t->dbg[0] >> 24) & 15;
				reg(true, 0x048, c.fmt);                   // FB_W_CTRL: the pack mode
				reg(true, 0x04C, stride / 8);              // FB_W_LINESTRIDE
				reg(true, 0x068, c.xmax << 16);            // FB_X_CLIP
				reg(true, 0x06C, c.ymax << 16);            // FB_Y_CLIP
				reg(true, 0x060, 0x01000000 | at);         // FB_W_SOF1: texture memory
				reg(true, 0x144, 0x80000000);
				stream();
				reg(true, 0x014, 1);
				const u64 tr = clocks;
				while ((((t->dbg[0] >> 24) & 15) - r0) % 16 < 2 && clocks - tr < 8000000) tick();
				while ((t->dbg[1] & 1) && clocks - tr < 9000000) tick();
				for (int i = 0; i < 20000; i++) tick();
				const u32 drawn = (((t->dbg[0] >> 24) & 15) - r0) % 16;
				int bad = 0, outside = 0, seen = 0;
				for (u32 y = 0; y < 482; y++)
					for (u32 x = 0; x < 1024; x++)
					{
						const u64 a = VRAM + at + y * stride + 2 * x;
						const u64 wd = ddr.word((u32)(a >> 3));
						const u32 got = (u32)(wd >> (8 * (a & 7))) & 0xffff;
						const u64 pat = 0xA5A55A5A0FF0F00Full ^ (y * 977 + (2 * x & ~7u));
						const u32 old = (u32)(pat >> (8 * (a & 7))) & 0xffff;
						if (x > c.xmax || y > c.ymax || x >= 640 || y >= 480) { if (got != old) outside++; continue; }
						// 240p: the lists hold 240 rows and the texture gets each twice, as the frame buffer does
						const u8 *q = p240 ? &pic[3 * (y * 640 + x)] : &rp[3 * (y * 640 + x)];
						const u32 want = c.fmt == 1 ? (u32)((q[0] >> 3) << 11 | (q[1] >> 2) << 5 | q[2] >> 3)
						                            : (u32)((q[0] >> 4) << 8 | (q[1] >> 4) << 4 | q[2] >> 4);
						const u32 mask = c.fmt == 1 ? 0xffff : 0x0fff;
						seen++;
						if ((got & mask) != want) { if (bad < 3) printf("\n  rtt %s (%u,%u): %04X, want %04X", c.fmt == 1 ? "565" : "4444", x, y, got, want); bad++; }
					}
				// the frame buffer still holds the picture
				int fbd = 0;
				for (int y = 0; y < 480; y++)
					for (int x = 0; x < 640; x++)
					{
						const u32 pp = ddr.rd32(FB + (u64)y * 4096 + 4 * x);
						const u8 *q = &pic[3 * (y * 640 + x)];
						if ((u8)(pp >> 16) != q[0] || (u8)(pp >> 8) != q[1] || (u8)pp != q[2]) fbd++;
					}
				const bool ok = drawn == 2 && bad == 0 && outside == 0 && fbd == 0 && seen > 0;
				printf(", rtt %s: parities drawn %u, %d of %d pixels wrong, %d outside the clip changed, frame buffer %d differ%s",
					c.fmt == 1 ? "565" : "4444 clipped", drawn, bad, seen, outside, fbd, ok ? "" : " WRONG");
				if (!ok) rc = 1;
			}
		}
	}
	printf(" (background from the dump %08X)\n", wantBg);
	delete t;
	return (rc || elasticBad) ? 1 : 0;
}

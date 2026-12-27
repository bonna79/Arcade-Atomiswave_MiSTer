// tb_aw.cpp <game.aw> [-fields n] [-ppm prefix] [-every n] [-cpu ps] [-sys ps] [-busy pct] [-lat clocks] [-coin field]
//          [-start field] [-pcs n] [-dumpram field file] [-dumpvram field file] [-logregs from to] [-logta from to] [-trail n]
// The whole machine (rtl/aw_sys.sv) from power-on: the game image (tools/aw_rom/mkgame.py) mapped into the DDR3 model at
// byte 0x24000000 (pages filled from the file as they are touched), the SH-4 starting in the BIOS. Runs for -fields
// vertical blanks of the scan-out, printing the CPU's last retired PC every -pcs fields (default 30), and writes the
// frame buffer as <prefix>_<field>.ppm every -every fields. -coin / -start: press the first player's coin / start for a
// few fields from that field on.
// -portlate n: the DDR3 port takes the commands of the first n system clocks and loses them (as the MiSTer's does until
// Main_MiSTer opens it after the FPGA's configuration); -memhold n: rst_mem is held for n system clocks (Atomiswave.sv
// holds it with RESET and 1,024 clocks after); -nomemrst: rst_mem is never up (the PLL locked before the FPGA's registers
// started, so ~pll_locked alone gave no reset).
#include "Vtb_aw_top.h"
#include "verilated.h"
#include "ddr3port.h"
#if defined(AW_MAIN_SDRAM) || defined(AW_SND_SDRAM)
#include "sdram_model.h"
static SdramModel sdm;                  // main RAM (rtl/sdram_main.sv) or sound RAM (rtl/aica_sdram.sv)
#define AW_SDRAM_PINS
#endif
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <map>
#include <algorithm>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
static Vtb_aw_top *t;
static Ddr3Port ddr;
static u64 sysClocks, nextCpu, nextSys, pCpu = 13889, pSys = 12346;
static u64 portLate;
static int audioPeak;                  // the largest |sample| since the last -pcs report
static const u64 IMG = 0x24000000, FB = 0x3A000000;
static const u8 *img;
static size_t imgSize;

static void sysEdge()
{
	ddr.before();
	t->ddr_busy = ddr.busy; t->ddr_dout_ready = ddr.doutReady; t->ddr_dout = ddr.dout;
	t->clk = 0; t->eval();
	if (sysClocks >= portLate || ddr.busy) ddr.after(t->ddr_rd, t->ddr_we, t->ddr_addr, t->ddr_burst, t->ddr_din, t->ddr_be);
	t->clk = 1; t->eval();
#ifdef AW_SDRAM_PINS
	t->sd_dq_i = sdm.edge(t->sd_cmd, t->sd_ba, t->sd_a, t->sd_dq_o, t->sd_dq_oe);
#endif
	sysClocks++;
	const int al = abs((int)(int16_t)t->audio_l), ar = abs((int)(int16_t)t->audio_r);
	if (al > audioPeak) audioPeak = al;
	if (ar > audioPeak) audioPeak = ar;
}
static void step()
{
	if (nextCpu < nextSys) { t->clk_cpu = 0; t->eval(); t->clk_cpu = 1; t->eval(); nextCpu += pCpu; }
	else { sysEdge(); nextSys += pSys; }
}
static void writePpm(const std::string &name)
{
	FILE *f = fopen(name.c_str(), "wb");
	if (!f) return;
	fprintf(f, "P6\n640 480\n255\n");
	std::vector<u8> row(640 * 3);
	for (int y = 0; y < 480; y++)
	{
		for (int x = 0; x < 640; x++)
		{
			const u32 p = ddr.rd32(FB + (u64)y * 4096 + 4 * x);
			row[3 * x] = (u8)(p >> 16); row[3 * x + 1] = (u8)(p >> 8); row[3 * x + 2] = (u8)p;
		}
		fwrite(row.data(), 1, row.size(), f);
	}
	fclose(f);
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
#ifdef AW_SND_SDRAM
	sdm.bl = 1; sdm.clear();            // (sound RAM starts as zeros, as the DDR3 model's does)
#endif
	if (argc < 2) { printf("usage: tb_aw game.aw [options]\n"); return 2; }
	int fields = 600, every = 0, pcs = 30, coinAt = -1, startAt = -1; int trail = 0;
	u64 maxClocks = ~0ull, tick = 0;
	bool fastboot = false;
	int resetAt = -1;                      // the machine's reset (as another game's load or the OSD's) at this field
	u64 resetEnd = 0;
	int dumpAt = -1, vdumpAt = -1, logFrom = -1, logTo = -1, taFrom = -1, taTo = -1;
	// -stall n d: once at least d fields have been drawn and none for n fields, log the registers and the TA for three
	// fields (-stalllen: that many), write main RAM (<ppm prefix>_stall.bin) and end
	int stallN = 0, stallMin = 0, stallRun = 0, stallLen = 3; u32 stallDrawn = 0;
	std::string dumpFile, vdumpFile;
	std::string prefix = "frame";
	u64 memHold = 0;
	bool noMemRst = false;
	for (int i = 2; i < argc; i++)
	{
		if (!strcmp(argv[i], "-portlate")) { portLate = strtoull(argv[++i], nullptr, 0); continue; }
		if (!strcmp(argv[i], "-memhold")) { memHold = strtoull(argv[++i], nullptr, 0); continue; }
		if (!strcmp(argv[i], "-nomemrst")) { noMemRst = true; continue; }
		if (!strcmp(argv[i], "-fields")) fields = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-ppm")) prefix = argv[++i];
		else if (!strcmp(argv[i], "-every")) every = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-cpu")) pCpu = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-sys")) pSys = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-busy")) ddr.busyPct = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-lat")) ddr.lat = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-pcs")) pcs = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-coin")) coinAt = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-start")) startAt = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-clocks")) maxClocks = strtoull(argv[++i], nullptr, 0);
		else if (!strcmp(argv[i], "-tick")) tick = strtoull(argv[++i], nullptr, 0);
		else if (!strcmp(argv[i], "-fastboot")) fastboot = true;
		else if (!strcmp(argv[i], "-dumpram")) { dumpAt = atoi(argv[++i]); dumpFile = argv[++i]; }
		else if (!strcmp(argv[i], "-dumpvram")) { vdumpAt = atoi(argv[++i]); vdumpFile = argv[++i]; }
		else if (!strcmp(argv[i], "-logregs")) { logFrom = atoi(argv[++i]); logTo = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-resetat")) resetAt = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-trail")) trail = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-stall")) { stallN = atoi(argv[++i]); stallMin = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-stalllen")) stallLen = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-logta")) { taFrom = atoi(argv[++i]); taTo = atoi(argv[++i]); }
	}
	int fd = open(argv[1], O_RDONLY);
	if (fd < 0) { printf("cannot open %s\n", argv[1]); return 2; }
	struct stat st; fstat(fd, &st); imgSize = st.st_size;
	img = (const u8 *)mmap(nullptr, imgSize, PROT_READ, MAP_PRIVATE, fd, 0);
	ddr.fill = [](u32 w) -> uint64_t {
		const u64 b = (u64)w * 8;
		if (b < IMG || b + 8 > IMG + imgSize) return 0;
		uint64_t v; memcpy(&v, img + (b - IMG), 8); return v;
	};
	t = new Vtb_aw_top;
	t->spg_fast = fastboot;   // until the renderer first draws a field: the BIOS's waits on the sync generator pass
	nextCpu = pCpu; nextSys = pSys;
	t->rst_mem = !noMemRst; t->rst = 1;
	for (int i = 0; i < 40 || sysClocks < memHold; i++) step();
	t->rst_mem = 0;
	for (int i = 0; i < 40 || sysClocks < portLate + 4096; i++) step();
	t->rst = 0;
	bool hdrSeen = false;
	int field = 0;
	std::map<u32, u32> hist;               // PCs sampled every 997 system clocks
	struct RegUse { u32 rd = 0, wr = 0, last = 0; };
	std::map<u32, RegUse> regs;            // register accesses by address
	int aicaLog = 0;
	bool vb = false;
	u32 lastPc = 0, samePc = 0;
	static u32 ring[4096]; u32 rp = 0;
	printf("%s: %zu MB image\n", argv[1], imgSize >> 20);
	while (field < fields && sysClocks < maxClocks)
	{
		const u64 sc = sysClocks;
		step();
		if (resetAt >= 0 && field == resetAt && !resetEnd && !vb && (sysClocks % 1350000) > 400000)
		{	// in the middle of a field's drawing, a third of the way down
			t->rst = 1; resetEnd = sysClocks + 5000;
			printf("field %d, clock %llu: reset, PC %08X\n", field, (unsigned long long)sysClocks, t->dbg[7]);
		}
		if (resetEnd && t->rst && sysClocks >= resetEnd) { t->rst = 0; resetAt = -1; printf("clock %llu: reset released\n", (unsigned long long)sysClocks); }
		if (t->hdr_ok && !hdrSeen) { hdrSeen = true; printf("clock %llu: the header is read\n", (unsigned long long)sysClocks); }
		if (sysClocks != sc && sysClocks % 997 == 0) hist[t->dbg[7] & ~0xFu]++;
		if (trail && t->dbg[7] != ring[(rp - 1) & 4095])
		{	// -trail: the PCs seen just before the CPU leaves main RAM for the BIOS (a restart)
			const u32 pc = t->dbg[7], was = ring[(rp - 1) & 4095];
			if (!t->spg_fast && (was >> 24) == 0x8C && (pc >> 24) != 0x8C && (pc & 0x1FFFFFFF) < 0x00200000)
			{
				printf("field %d, clock %llu: PC %08X after %08X; the PCs before it, oldest first:", field, (unsigned long long)sysClocks, pc, was);
				for (int i = trail; i > 0; i--) printf("%s%08X", (trail - i) % 12 ? " " : "\n  ", ring[(rp - i) & 4095]);
				printf("\n");
			}
			ring[rp++ & 4095] = pc;
		}
		if (t->spg_fast && (t->dbg[7] >> 24) == 0x8C) { t->spg_fast = 0; printf("clock %llu: the CPU is in main RAM (PC %08X): normal sync from here\n", (unsigned long long)sysClocks, t->dbg[7]); }
		if (sysClocks != sc && t->dbg_reg) { RegUse &u = regs[t->dbg_reg_addr]; if (t->dbg_reg_we) { u.wr++; u.last = t->dbg_reg_wdata; } else u.rd++; }
		if (sysClocks != sc && field >= taFrom && field < taTo)
		{
			// the TA's input: every word taken (from the CPU or CH2; "drop" when no picture is being built), list
			// starts (TA_LIST_INIT reaching the list builder) and the list builder's end-of-list events
			const u64 d = t->dbg_ta;
			const u32 w = (u32)d;
			if ((d >> 39) & 1) printf("  f%d c%llu TA list start\n", field, (unsigned long long)sysClocks);
			if ((d >> 38) & 1) printf("  f%d c%llu TA end of list %u\n", field, (unsigned long long)sysClocks, (u32)(d >> 35) & 7);
			if ((d >> 33) & 3)
				printf("  f%d c%llu TA %s %08X%s\n", field, (unsigned long long)sysClocks, ((d >> 34) & 1) ? "cpu" : "ch2", w,
					((d >> 32) & 1) ? "" : " drop");
		}
		if (sysClocks != sc && t->dbg_reg && field >= logFrom && field < logTo)
		{
			// every register access but the frequent ones: the G2 FIFO's status, G2 DMA suspends, the AICA's registers
			const u32 a = t->dbg_reg_addr;
			const bool skip = (!t->dbg_reg_we && a == 0x005F688C) || (t->dbg_reg_we && (a == 0x005F781C || a == 0x005F783C ||
				a == 0x005F785C || a == 0x005F787C)) || (a >> 16) == 0x0070;
			if (!skip)
			{
				if (t->dbg_reg_we) printf("  f%d c%llu PC %08X W %08X = %08X\n", field, (unsigned long long)sysClocks, t->dbg[7], a, t->dbg_reg_wdata);
				else printf("  f%d c%llu PC %08X R %08X\n", field, (unsigned long long)sysClocks, t->dbg[7], a);
			}
		}
		if (sysClocks != sc && t->dbg_reg && t->dbg_reg_we && (t->dbg_reg_addr >> 15) == 0xE0 && aicaLog < 400)
		{
			if ((t->dbg_reg_addr & 0x7fff) >= 0x2000 || aicaLog < 40)
				printf("  AICA write %04X = %08X (field %d)\n", t->dbg_reg_addr & 0x7fff, t->dbg_reg_wdata, field);
			aicaLog++;
		}
		if (tick && sysClocks != sc && sysClocks % tick == 0)
		{
			printf("clock %llu: header %d, vblank %d, PC %08X, unmapped %08X, AICA %08X, DDR3 %llu read, %llu written\n",
				(unsigned long long)sysClocks, t->hdr_ok, t->vblank, t->dbg[7], t->dbg[6], t->dbg[5], (unsigned long long)ddr.rdBeats,
				(unsigned long long)ddr.wrBeats);
			fflush(stdout);
		}
		if (t->vblank && !vb)
		{
			field++;
			t->coin = (coinAt >= 0 && field >= coinAt && field < coinAt + 6) ? 1 : 0;
			t->pad0 = (startAt >= 0 && field >= startAt && field < startAt + 6) ? 0x0008 : 0;
			const u32 pc = t->dbg[7];
			if (t->spg_fast && (t->dbg[3] >> 24) != 0) { t->spg_fast = 0; printf("field %d: the renderer drew; normal sync from here\n", field); }
			if (pc == lastPc) samePc++; else samePc = 0;
			lastPc = pc;
			if (pcs && field % pcs == 0)
			{
				printf("field %5d: clock %llu, PC %08X, unmapped %08X, header %s, AICA %08X%08X, PVR %08X %08X %08X %08X, "
					   "sound peak %d\n", field, (unsigned long long)sysClocks, pc, t->dbg[6], t->hdr_ok ? "ok" : "BAD",
					   t->dbg[5], t->dbg[4], t->dbg[3], t->dbg[2], t->dbg[1], t->dbg[0], audioPeak);
				audioPeak = 0;
				std::vector<std::pair<u32, u32>> hv(hist.begin(), hist.end());
				std::sort(hv.begin(), hv.end(), [](auto &a, auto &b) { return a.second > b.second; });
				printf("    PCs:");
				for (size_t k = 0; k < hv.size() && k < 8; k++) printf(" %08X %u", hv[k].first, hv[k].second);
				printf("\n");
				hist.clear();
				std::vector<std::pair<u32, RegUse>> rv(regs.begin(), regs.end());
				std::sort(rv.begin(), rv.end(), [](auto &a, auto &b) { return a.second.rd + a.second.wr > b.second.rd + b.second.wr; });
				printf("    registers:");
				for (size_t k = 0; k < rv.size() && k < 10; k++) printf(" %08X r%u w%u(%X)", rv[k].first, rv[k].second.rd, rv[k].second.wr, rv[k].second.last);
				puts("");
				regs.clear();
				fflush(stdout);
			}
			if (stallN && logFrom < 0)
			{
				const u32 dr = t->dbg[3] >> 24;
				if (dr != stallDrawn) { stallDrawn = dr; stallRun = 0; } else stallRun++;
				if ((int)dr >= stallMin && stallRun >= stallN)
				{
					printf("field %d: %u fields drawn and none for %d fields: logging\n", field, dr, stallRun);
					logFrom = taFrom = field; logTo = taTo = field + stallLen;
					dumpAt = field + 3; dumpFile = prefix + "_stall.bin"; fields = field + stallLen + 1;
				}
			}
			if (field == dumpAt)
			{
				FILE *df = fopen(dumpFile.c_str(), "wb");
#ifdef AW_MAIN_SDRAM
				for (u32 a = 0; a < 0x1000000; a++) fputc(sdm.byte(a), df);
#else
				for (u64 a = 0; a < 0x1000000; a += 8) { const uint64_t w = ddr.word((u32)((0x38100000ull + a) >> 3)); fwrite(&w, 8, 1, df); }
#endif
				fclose(df);
				printf("field %d: main RAM written to %s\n", field, dumpFile.c_str());
			}
			if (field == vdumpAt)   // the 8 MB of VRAM as the 64-bit path sees it
			{
				FILE *df = fopen(vdumpFile.c_str(), "wb");
				for (u64 a = 0; a < 0x800000; a += 8) { const uint64_t w = ddr.word((u32)((0x39100000ull + a) >> 3)); fwrite(&w, 8, 1, df); }
				fclose(df);
				printf("field %d: VRAM written to %s\n", field, vdumpFile.c_str());
			}
			if (every && field % every == 0) writePpm(prefix + "_" + std::to_string(field) + ".ppm");
		}
		vb = t->vblank;
	}
	writePpm(prefix + "_last.ppm");
	if (getenv("AW_DBGLOG"))        // a debug build (rtl/dbg_log.sv): the register log's count and first records
	{
		const u64 LB = 0x39C00000;
		printf("register log: count %08X %08X;", ddr.rd32(LB), ddr.rd32(LB + 4));
		for (int i = 1; i <= 6; i++) printf(" %08X%08X", ddr.rd32(LB + 8 * i + 4), ddr.rd32(LB + 8 * i));
		printf("\n");
	}
	printf("done: %d fields, %llu system clocks, DDR3 %llu beats read, %llu written\n", field,
		(unsigned long long)sysClocks, (unsigned long long)ddr.rdBeats, (unsigned long long)ddr.wrBeats);
#ifdef AW_SDRAM_PINS
	printf("SDRAM: ACTIVE %llu, READ %llu, WRITE %llu, REFRESH %llu, %llu timing errors%s%s\n", (unsigned long long)sdm.nAct,
		(unsigned long long)sdm.nRd, (unsigned long long)sdm.nWr, (unsigned long long)sdm.nRef, (unsigned long long)sdm.errors,
		sdm.errors ? ", the first: " : "", sdm.errors ? sdm.firstErr.c_str() : "");
#endif
	delete t;
	return 0;
}

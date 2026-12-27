// tb_cache.cpp: directed checks of the SH-4 port's caches (rtl/sh4/sh4_cache.sv) and on-chip peripherals
// (sh4_periph.sv) on the paths the game traces do not reach. The caches: OCBP, OCBI over a dirty line, MOVCA.L without a
// fill, TAS.B on a dirty line, the operand cache's address array, CCR.OCI and CCR.ICI, write-through mode, the
// instruction cache following the CPU's stores. The peripherals: an IRL interrupt through the INTC and INTEVT, the timer
// counting, the BSC's reset values, the serial port's status and characters, DMAC channel 2 before and after the
// system's engine reports a transfer. And FIPR, FTRV and FSRRA through the pipeline: FIPR and FTRV against the chip (skmp's model,
// ../ref/skmp_fpu/sh4_fpu_approx.h), FSRRA against Flycast's arithmetic. And the SCIF's receive FIFO and its RXI
// interrupt (Victory Furlong's touch panel), as Flycast's serial.cpp.
//
// A hand-assembled program runs from P2 (0xA0E00000, uncached) on the whole CPU (cpu_top.sv: sh4_cpu.sv). Every bus
// transaction to RAM is logged; the program writes a marker after each step, and the bench checks that step's
// transactions and the values the program reported (stores to 0xBC000000 + 4k) against what the SH-4 does.
//
// usage: tb_cache [-v]
#include "Vcpu_top.h"
#include "verilated.h"
#include "busmodel.h"
#include "sh4_fpu_approx.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
typedef uint64_t u64;

static const u32 CODE = 0x00E00000, POOL = 0x00E01000, REPORT = 0x1C000000, MARK = 0x1C001000;
static const u32 HANDLER = 0x600;			// VBR = 0xA0E00000: the interrupt handler at CODE + 0x600
static std::vector<u8> code(0x2000, 0);
static std::vector<u8> ram(0x1000000);
static u32 pattern(u32 phys) { return 0xC0DE0000u ^ (phys & 0xFFFFFFu); }	// RAM's first contents, per longword

struct Tx { bool write; u32 addr, data, size, strb; };
static std::vector<Tx> log_;		// RAM transactions since the last marker
static u32 reports[32];
// step 12's FPU values: FR0-15 and XF0-15 (ordinary numbers with full mantissas, so the sums round)
static const u32 fpv[16] = { 0x3f9d70a4, 0xc0133333, 0x40490fdb, 0x3eaaaaab, 0x400ccccd, 0xbf400000, 0x41200001,
							 0x3f7fffff, 0x3e4ccccd, 0xc1a00003, 0x3f333333, 0x42c80001, 0x40400000, 0, 0, 0 };
static const u32 fpx[16] = { 0x3f800001, 0x3f000003, 0xbe99999a, 0x40a00007, 0x3dcccccd, 0xbf800000, 0x3fc00001,
							 0x40000003, 0xbf19999a, 0x3e800000, 0x41700005, 0xc0400001, 0x3f4ccccd, 0x3c23d70a,
							 0xbd4ccccd, 0x40e00009 };
static int handlerRuns;				// reports to slot 16 (the handler's)
static std::string scif;			// characters out of SCIF
static bool verbose;
static int fails, checks;
static int irl = 15;				// Holly's level, as the bench drives it
static bool pulseCh2;				// the "engine" finishes a channel-2 transfer next clock
static std::vector<u8> rxq;			// characters for SCIF to receive, one a clock
static const u8 rxPacket[10] = { 'U', 'T', 0x01, 0x34, 0x02, 0xA8, 0x0B, 0x80, 0x00, 0 };	// a touch, its sum below
static const u32 HANDLER2 = 0xE00;		// step 13's handler: VBR = CODE + 0x800
static const u32 RXLOG = 0x400000;		// step 13's stores, downwards from RAM 0x0C400000

// ------------------------------------------------------------------------------------------------ the program
static std::vector<u16> ops;
static std::vector<u32> pool;
static void op(u16 o) { ops.push_back(o); }
static void ld(int n, u32 v) { pool.push_back(v); op(0x6086 | n << 8); }		// MOV.L @R8+,Rn
static void stl(int m, int n) { op(0x2002 | n << 8 | m << 4); }					// MOV.L Rm,@Rn
static void stw(int m, int n) { op(0x2001 | n << 8 | m << 4); }					// MOV.W Rm,@Rn
static void stb(int m, int n) { op(0x2000 | n << 8 | m << 4); }					// MOV.B Rm,@Rn
static void ldl(int m, int n) { op(0x6002 | n << 8 | m << 4); }					// MOV.L @Rm,Rn
static void ldw(int m, int n) { op(0x6001 | n << 8 | m << 4); }					// MOV.W @Rm,Rn
static void ldb(int m, int n) { op(0x6000 | n << 8 | m << 4); }					// MOV.B @Rm,Rn
static void movi(int i, int n) { op(0xE000 | n << 8 | (i & 0xFF)); }			// MOV #imm,Rn
static void report(int m, int k) { op(k < 16 ? (0x1900 | m << 4 | k) : (0x1B00 | m << 4 | (k - 16))); }
static void marker(int k) { op(0x1A00 | k); }									// MOV.L R0,@(4k,R10)
static void ccr(u32 v) { ld(1, 0xFF00001C); ld(0, v); stl(0, 1); }
static void nops(int n) { for (int i = 0; i < n; i++) op(0x0009); }

static void buildProgram()
{
	// R8 = the pool, from a literal at CODE+8
	op(0xD801); op(0xA003); op(0x0009); op(0x0009);
	op((0xA0000000 | POOL) & 0xFFFF); op((0xA0000000 | POOL) >> 16);
	ld(9, 0xA0000000 | REPORT);				// reports 0-15: MOV.L Rm,@(4k,R9)
	ld(11, 0xA0000000 | REPORT + 64);		// reports 16-31: MOV.L Rm,@(4k,R11)
	ld(10, 0xA0000000 | MARK);
	ccr(0x090D);					// OCE, CB, OCI, ICE, ICI: both caches on, copy-back, emptied
	marker(0);
	// 1: a copy-back store miss allocates (8 reads), OCBWB writes the line back
	ld(1, 0x8C100000); ld(0, 0x11111111); stl(0, 1);
	marker(1);
	op(0x00B3 | 1 << 8);			// OCBWB @R1
	marker(2);
	// 2: OCBI drops a dirty line: the load after it reads RAM's older value
	ld(0, 0x22222222); stl(0, 1);
	op(0x0093 | 1 << 8);			// OCBI @R1
	ldl(1, 2); report(2, 0);
	marker(3);
	// 3: OCBP writes the dirty line back and drops it
	ld(0, 0x33333333); stl(0, 1);
	op(0x00A3 | 1 << 8);			// OCBP @R1
	ldl(1, 2); report(2, 1);
	marker(4);
	// 4: MOVCA.L claims a line without reading it
	ld(1, 0x8C100040); ld(0, 0x44444444);
	op(0x00C3 | 1 << 8);			// MOVCA.L R0,@R1
	op(0x00B3 | 1 << 8);			// OCBWB @R1
	marker(5);
	// 5: the operand cache's address array: read clean and dirty, then a non-associative write of 0 writes back first
	ld(1, 0x8C100000); ld(3, 0xF4000000);
	ldl(3, 2); report(2, 2);
	ld(0, 0x55555555); stl(0, 1);
	ldl(3, 2); report(2, 3);
	movi(0, 0); stl(0, 3);
	ldl(1, 2); report(2, 4);
	marker(6);
	// 6: CCR.OCI drops every line, dirty ones included
	ld(0, 0x66666666); stl(0, 1);
	ccr(0x010D);					// OCE, CB, OCI, ICE
	ld(1, 0x8C100000); ldl(1, 2); report(2, 5);
	marker(7);
	// 7: TAS.B on a dirty line: purged (written back), then the locked read and write on the bus
	ld(1, 0x8C100080); movi(0, 0); stb(0, 1);
	op(0x401B | 1 << 8);			// TAS.B @R1
	op(0x0029 | 2 << 8);			// MOVT R2
	report(2, 6);
	ldb(1, 3); report(3, 7);
	marker(8);
	// 8: write-through (CB = 0 for P1): a hit and a miss each go straight out, the miss without a fill
	ccr(0x0103);					// OCE, WT, ICE
	ld(1, 0x8C100000); ld(0, 0x77777777); stl(0, 1);
	ld(1, 0x8C200000); ld(0, 0x88888888); stl(0, 1);
	marker(9);
	// 9: the instruction cache: a routine in RAM (MOV #5,R2; RTS; NOP), called through P1; rewritten through P2, the
	// cache drops its line (it follows the CPU's stores, sh4_cache.sv; the chip's would stay stale until CCR.ICI)
	ld(1, 0xAC300000); ld(0, 0x000BE205); stl(0, 1); ld(0, 0x00090009); op(0x1101);	// MOV.L R0,@(4,R1)
	ld(3, 0x8C300000);
	op(0x430B); op(0x0009); report(2, 8);		// JSR @R3
	ld(0, 0x000BE207); stl(0, 1);				// MOV #7,R2 now
	op(0x430B); op(0x0009); report(2, 9);
	ccr(0x0903);								// OCE, WT, ICE, ICI
	ld(3, 0x8C300000);
	op(0x430B); op(0x0009); report(2, 10);
	ld(3, 0xF0000000); ldl(3, 2); report(2, 11);	// the instruction cache's address array, entry 0
	marker(10);
	// 10: an interrupt: VBR here, SR's mask to 0 (bank 1 kept); the bench raises Holly's IRL 9 at the marker, the
	// handler (CODE + 0x600) reports INTEVT and the bench drops the level
	ld(0, 0xA0000000 | CODE); op(0x402E);		// LDC R0,VBR
	ld(13, 0xFF000028);							// INTEVT, for the handler
	ld(0, 0x60000000); op(0x400E);				// LDC R0,SR: MD, RB, mask 0
	marker(11);
	nops(24);
	marker(12);
	// 11: the peripherals: the BSC's reset value, the timer counting at Pphi/4, two characters out of SCIF and its status
	ld(1, 0xFF800008); ldl(1, 2); report(2, 17);		// WCR1
	ld(1, 0xFFD80008); ld(0, 0x1000); stl(0, 1);		// TCOR0
	ld(1, 0xFFD8000C); stl(0, 1);						// TCNT0
	ld(1, 0xFFD80010); movi(0, 0); stw(0, 1);			// TCR0: Pphi/4
	ld(1, 0xFFD80004); movi(1, 0); stb(0, 1);			// TSTR: channel 0 on
	ld(1, 0xFFD8000C); ldl(1, 2); report(2, 18);
	nops(40);
	ldl(1, 3); report(3, 19);
	ld(1, 0xFFE8000C); movi('O', 0); stb(0, 1); movi('K', 0); stb(0, 1);	// SCFTDR2
	ld(1, 0xFFE80010); ldw(1, 2); report(2, 20);		// SCFSR2
	// DMAC channel 2 as a game sets it up; the bench's "engine" finishes a 0x200-byte transfer at the marker
	ld(1, 0xFFA00020); ld(0, 0x0C123400); stl(0, 1);	// SAR2
	ld(1, 0xFFA00028); ld(0, 0x00000010); stl(0, 1);	// DMATCR2
	ld(1, 0xFFA0002C); ld(0, 0x00001201); stl(0, 1);	// CHCR2
	ld(1, 0xFFA00040); ld(0, 0x00008201); stl(0, 1);	// DMAOR
	marker(13);
	nops(4);
	ld(1, 0xFFA00020); ldl(1, 2); report(2, 21);
	ld(1, 0xFFA00028); ldl(1, 2); report(2, 22);
	ld(1, 0xFFA0002C); ldl(1, 2); report(2, 23);
	ld(1, 0xFFA00040); ldl(1, 2); report(2, 24);
	marker(14);
	// 12: FIPR FV0,FV4 (to FR7), FTRV XMTRX,FV8 (to FR8-11), FSRRA FR12, single precision with FPSCR 0x00040000;
	// each result is stored at once
	ld(0, 0x00040000); op(0x406A);					// LDS R0,FPSCR
	for (int n = 0; n < 16; n++) { pool.push_back(fpv[n]); op(0xF089 | n << 8); }	// FMOV.S @R8+,FRn
	op(0xFBFD);										// FRCHG: the other bank, XMTRX
	for (int n = 0; n < 16; n++) { pool.push_back(fpx[n]); op(0xF089 | n << 8); }
	op(0xFBFD);
	op(0xF4ED);										// FIPR FV0,FV4
	ld(1, 0xA0000000 | REPORT + 4 * 25); op(0xF17A);	// FMOV.S FR7,@R1
	op(0xF9FD);										// FTRV XMTRX,FV8
	for (int k = 0; k < 4; k++) { ld(1, 0xA0000000 | REPORT + 4 * (26 + k)); op(0xF10A | (8 + k) << 4); }
	op(0xFC7D);										// FSRRA FR12
	ld(1, 0xA0000000 | REPORT + 4 * 30); op(0xF1CA);	// FMOV.S FR12,@R1
	marker(15);
	// 13: the SCIF's receive FIFO. Markers 16 on through R10 + 64; values stored downwards from 0xAC400000 (R14).
	// With RIE off three characters only wait (SCFDR2 3, no interrupt); RFRST empties the FIFO; with RIE on and IPRC's
	// SCIF level 15, a 10-character packet raises RXI ten times, and the handler (VBR + 0x600, VBR = CODE + 0x800) takes
	// one character from SCFRDR2 each time (INTEVT and the character stored), as Victory Furlong's does
	ld(10, 0xA0000000 | MARK + 64);
	ld(14, 0xA0000000 | 0x0C000000 | RXLOG);
	ld(1, 0xFFD0000C); ld(0, 0x00F0); stw(0, 1);		// IPRC: SCIF at level 15
	ld(1, 0xFFE80018); movi(6, 0); stw(0, 1);			// SCFCR2: TFRST, RFRST
	ld(2, 0xFFE80008); movi(0x30, 0); stw(0, 2);		// SCSCR2: TE, RE
	ld(0, 0x00C8); stw(0, 1);							// SCFCR2: RTRG 14, MCE (the game's)
	marker(0);										// (16) the bench sends three characters
	nops(8);
	ld(3, 0xFFE8001C); ldw(3, 5); op(0x2E56);			// SCFDR2; MOV.L R5,@-R14
	ld(0, 0x00CA); stw(0, 1); ld(0, 0x00C8); stw(0, 1);	// RFRST on and off
	ldw(3, 5); op(0x2E56);
	ld(0, 0xA0000000 | CODE + 0x800); op(0x402E);		// LDC R0,VBR
	ld(6, 0xFFE80010); ld(7, 0xFFE80014);				// SCFSR2, SCFRDR2, for the handler
	ld(4, 0xA0000000 | 0x0C000000 | (RXLOG - 8 - 80));	// R14 after the ten interrupts
	movi(0x70, 0); stw(0, 2);							// SCSCR2: RIE, TE, RE
	marker(1);										// (17) the bench sends the packet
	op(0x60E3); op(0x3040); op(0x8BFC);				// MOV R14,R0; CMP/EQ R4,R0; BF (back two)
	ldw(3, 5); op(0x2E56);								// SCFDR2 at the end
	marker(2);										// (18) the end
	op(0xAFFE); op(0x0009);						// BRA . (the end)
	if (ops.size() * 2 > HANDLER || pool.size() * 4 > 0x1000) { fprintf(stderr, "the program does not fit\n"); exit(2); }
	for (size_t i = 0; i < ops.size(); i++) { code[2 * i] = ops[i] & 0xFF; code[2 * i + 1] = ops[i] >> 8; }
	for (size_t i = 0; i < pool.size(); i++) memcpy(&code[POOL - CODE + 4 * i], &pool[i], 4);
	// the handler: report INTEVT, read the report port back (so the store is out before RTE), RTE
	const u16 h[] = { 0x6CD2,			// MOV.L @R13,R12
					  0x1BC0,			// MOV.L R12,@(0,R11): report 16
					  0x6C92,			// MOV.L @R9,R12
					  0x002B, 0x0009 };	// RTE; NOP
	for (size_t i = 0; i < sizeof h / 2; i++) { code[HANDLER + 2 * i] = h[i] & 0xFF; code[HANDLER + 2 * i + 1] = h[i] >> 8; }
	// step 13's handler: INTEVT and one character (SCFRDR2) stored at -R14, SCFSR2's RDF and DR written 0, RTE
	const u16 h2[] = { 0x6CD2,			// MOV.L @R13,R12 (INTEVT)
					   0x2EC6,			// MOV.L R12,@-R14
					   0x6C70,			// MOV.B @R7,R12 (SCFRDR2)
					   0x2EC6,			// MOV.L R12,@-R14
					   0xECFC,			// MOV #-4,R12
					   0x26C1,			// MOV.W R12,@R6 (SCFSR2)
					   0x6C92,			// MOV.L @R9,R12
					   0x002B, 0x0009 };	// RTE; NOP
	for (size_t i = 0; i < sizeof h2 / 2; i++) { code[HANDLER2 + 2 * i] = h2[i] & 0xFF; code[HANDLER2 + 2 * i + 1] = h2[i] >> 8; }
}

// ------------------------------------------------------------------------------------------------ the checks
static void expect(bool ok, const char *what)
{
	checks++;
	if (!ok) fails++;
	printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
}

static int count(bool write, u32 size = 99)
{
	int n = 0;
	for (const Tx& t : log_) if (t.write == write && (size == 99 || t.size == size)) n++;
	return n;
}
static u32 ramWord(u32 phys) { u32 v; memcpy(&v, &ram[phys & 0xFFFFFC], 4); return v; }
static bool lineWritten(u32 base, u32 w0, bool patterned)		// 8 longwords of one line, in order, word 0 = w0
{
	int i = 0;
	for (const Tx& t : log_)
		if (t.write)
		{
			if (i >= 8 || t.addr != base + 4 * i) return false;
			if (i == 0 && t.data != w0) return false;
			if (i > 0 && patterned && t.data != pattern(base + 4 * i)) return false;
			i++;
		}
	return i == 8;
}

static void check(int m)
{
	char b[200];
	if (verbose)
		for (const Tx& t : log_) printf("    %s %08X size %u data %08X\n", t.write ? "W" : "R", t.addr, t.size, t.data);
	switch (m)
	{
	case 0: break;
	case 1:
		printf("step 1: copy-back store miss\n");
		expect(count(false) == 8 && count(true) == 0, "8 reads (the line), no write");
		break;
	case 2:
		printf("step 1: OCBWB\n");
		expect(count(false) == 0 && lineWritten(0x0C100000, 0x11111111, true), "the line's 8 longwords written, the store in it");
		break;
	case 3:
		printf("step 2: OCBI over a dirty line\n");
		expect(count(true) == 0 && count(false) == 8, "no write; the load after it fills the line again");
		snprintf(b, sizeof b, "the load reads RAM's value: %08X (want 11111111)", reports[0]);
		expect(reports[0] == 0x11111111, b);
		break;
	case 4:
		printf("step 3: OCBP\n");
		expect(lineWritten(0x0C100000, 0x33333333, true) && count(false) == 8, "8 writes, then the load's 8 reads");
		snprintf(b, sizeof b, "the load reads %08X (want 33333333)", reports[1]);
		expect(reports[1] == 0x33333333, b);
		break;
	case 5:
		printf("step 4: MOVCA.L, then OCBWB\n");
		expect(count(false) == 0, "no read: the line is claimed, not filled");
		expect(lineWritten(0x0C100040, 0x44444444, false), "OCBWB writes its 8 longwords, the stored one first");
		break;
	case 6:
		printf("step 5: the operand cache's address array\n");
		snprintf(b, sizeof b, "clean line reads %08X (want 0C100001: tag, V)", reports[2]);
		expect(reports[2] == 0x0C100001, b);
		snprintf(b, sizeof b, "dirty line reads %08X (want 0C100003: tag, U, V)", reports[3]);
		expect(reports[3] == 0x0C100003, b);
		expect(lineWritten(0x0C100000, 0x55555555, true) && count(false) == 8,
			   "writing 0 to it writes the dirty line back first; the load then fills again");
		snprintf(b, sizeof b, "the load reads %08X (want 55555555)", reports[4]);
		expect(reports[4] == 0x55555555, b);
		break;
	case 7:
		printf("step 6: CCR.OCI\n");
		expect(count(true) == 0 && count(false) == 8, "the dirty line is dropped, not written; the load fills");
		snprintf(b, sizeof b, "the load reads %08X (want 55555555)", reports[5]);
		expect(reports[5] == 0x55555555, b);
		break;
	case 8:
	{
		printf("step 7: TAS.B on a dirty line\n");
		// fill (8 reads), purge (8 writes), the locked byte read and write, the load's fill (8 reads)
		bool seq = log_.size() == 26;
		for (int i = 0; seq && i < 8; i++) seq = !log_[i].write && log_[8 + i].write && !log_[18 + i].write;
		seq = seq && !log_[16].write && log_[16].size == 0 && log_[17].write && log_[17].size == 0 &&
			  (log_[17].data & 0xFF) == 0x80 && (log_[8].data & 0xFF) == 0x00;
		expect(seq, "fill, the line written back, a byte read and a byte write of 0x80, the load's fill");
		snprintf(b, sizeof b, "T after it %u (want 1: the byte was 0)", reports[6]);
		expect(reports[6] == 1, b);
		snprintf(b, sizeof b, "the byte reads %08X (want FFFFFF80)", reports[7]);
		expect(reports[7] == 0xFFFFFF80, b);
		break;
	}
	case 9:
		printf("step 8: write-through\n");
		expect(count(false) == 0 && count(true) == 2 && log_[0].addr == 0x0C100000 && log_[0].data == 0x77777777 &&
			   log_[1].addr == 0x0C200000 && log_[1].data == 0x88888888, "a hit and a miss: one write each, no fill");
		break;
	case 10:
		printf("step 9: the instruction cache\n");
		snprintf(b, sizeof b, "the routine returns %u, then %u after its rewrite (the store drops the line), %u after ICI "
				 "(want 5, 7, 7)", reports[8], reports[9], reports[10]);
		expect(reports[8] == 5 && reports[9] == 7 && reports[10] == 7, b);
		expect(count(false) == 24, "three line fills: the first call, the one after the rewrite, the one after ICI");
		snprintf(b, sizeof b, "its address array, entry 0: %08X (want 0C300001)", reports[11]);
		expect(reports[11] == 0x0C300001, b);
		break;
	case 11:
		irl = 9;					// Holly raises level 6
		break;
	case 12:
		printf("step 10: an IRL interrupt\n");
		snprintf(b, sizeof b, "the handler ran %d time(s) and read INTEVT %03X (want once, 320)", handlerRuns, reports[16]);
		expect(handlerRuns == 1 && reports[16] == 0x320, b);
		break;
	case 13:
		printf("step 11: the peripherals\n");
		snprintf(b, sizeof b, "WCR1 reads %08X (want its reset value 77777777)", reports[17]);
		expect(reports[17] == 0x77777777, b);
		snprintf(b, sizeof b, "TCNT0 reads %X, then %X 40 instructions later (want counting down from 1000)",
				 reports[18], reports[19]);
		expect(reports[18] < 0x1000 && reports[19] < reports[18] && reports[18] - reports[19] < 0x100, b);
		snprintf(b, sizeof b, "SCIF printed \"%s\", SCFSR2 reads %04X (want \"OK\", 0060)", scif.c_str(), reports[20]);
		expect(scif == "OK" && reports[20] == 0x0060, b);
		pulseCh2 = true;
		break;
	case 14:
		snprintf(b, sizeof b, "after the engine's 0x200 bytes: SAR2 %08X, DMATCR2 %X, CHCR2 %08X, DMAOR %08X "
				 "(want 0C123600, 0, 00001203, 00008201)", reports[21], reports[22], reports[23], reports[24]);
		expect(reports[21] == 0x0C123600 && reports[22] == 0 && reports[23] == 0x1203 && reports[24] == 0x8201, b);
		break;
	case 15:
	{
		// the chip's FIPR and FTRV (skmp's model) and Flycast's FSRRA (sh4_fpu.cpp) on the same values; the stores right
		// after each check the interlock that holds an FPU store until the arithmetic before it has written its register
		printf("step 12: FIPR, FTRV, FSRRA\n");
		auto f = [](u32 u) { float x; memcpy(&x, &u, 4); return x; };
		auto u = [](float x) { u32 v; memcpy(&v, &x, 4); return v; };
		u32 want[6];
		want[0] = sh4_fipr(&fpv[0], &fpv[4], 0);			// FIPR FV0,FV4: FVm = FV0, FVn = FV4
		{
			u32 fv[4] = { fpv[8], fpv[9], fpv[10], fpv[11] };
			sh4_ftrv(fpx, fv, 0);
			for (int r = 0; r < 4; r++) want[1 + r] = fv[r];
		}
		volatile float sq = sqrtf(f(fpv[12]));
		want[5] = u(1.f / sq);
		bool ok = true;
		for (int k = 0; k < 6; k++) ok = ok && reports[25 + k] == want[k];
		snprintf(b, sizeof b, "FIPR %08X, FTRV %08X %08X %08X %08X, FSRRA %08X (want %08X, %08X %08X %08X %08X, %08X)",
				 reports[25], reports[26], reports[27], reports[28], reports[29], reports[30], want[0], want[1], want[2],
				 want[3], want[4], want[5]);
		expect(ok, b);
		break;
	}
	case 16:
		rxq.insert(rxq.end(), { 0xA1, 0xA2, 0xA3 });
		break;
	case 17:
	{
		u8 pk[10];
		memcpy(pk, rxPacket, 10);
		u32 sum = 0xAA;
		for (int i = 0; i < 9; i++) sum += pk[i];
		pk[9] = (u8)sum;
		rxq.insert(rxq.end(), pk, pk + 10);
		break;
	}
	case 18:
	{
		printf("step 13: the SCIF's receive FIFO and RXI\n");
		auto w = [](int k) { return ramWord(0x0C000000 | (RXLOG - 4 * k)); };
		snprintf(b, sizeof b, "RIE off: SCFDR2 %u with three characters, %u after RFRST, no interrupt (want 3, 0)", w(1), w(2));
		expect(w(1) == 3 && w(2) == 0, b);
		u32 sum = 0xAA;
		for (int i = 0; i < 9; i++) sum += rxPacket[i];
		bool ok = true;
		std::string got;
		for (int i = 0; i < 10; i++)
		{
			const u32 ev = w(3 + 2 * i), ch = w(4 + 2 * i) & 0xFF, want = i < 9 ? rxPacket[i] : (sum & 0xFF);
			ok = ok && ev == 0x720 && ch == want;
			snprintf(b, sizeof b, " %03X:%02X", ev, ch); got += b;
		}
		snprintf(b, sizeof b, "RIE on: ten RXI (INTEVT 720), the packet's characters in order:%s", got.c_str());
		expect(ok, b);
		snprintf(b, sizeof b, "SCFDR2 %u at the end; the IRL handler ran %d time(s) (want 0, 1)", w(23), handlerRuns);
		expect(w(23) == 0 && handlerRuns == 1, b);
		break;
	}
	}
	log_.clear();
}

// ------------------------------------------------------------------------------------------------ the bus
static u32 busRead(u32 addr)
{
	const u32 p = addr & 0x1FFFFFFF;
	if (p >= CODE && p < CODE + 0x2000) { u32 v; memcpy(&v, &code[(p & ~3u) - CODE], 4); return v; }
	if (p >= REPORT && p < REPORT + 128) return reports[(p - REPORT) >> 2];
	if (((p >> 26) & 7) == 3) return ramWord(p);
	return 0;
}

static bool busWrite(u32 addr, u32 data, u32 strb)		// true at the end marker
{
	const u32 p = addr & 0x1FFFFFFF;
	if (p >= REPORT && p < REPORT + 128)
	{
		reports[(p - REPORT) >> 2] = data;
		if (p == REPORT + 64) { handlerRuns++; irl = 15; }	// the handler: Holly's level drops
		return false;
	}
	if (p >= MARK && p < MARK + 128) { check((p - MARK) >> 2); return (p - MARK) >> 2 == 18; }
	if (((p >> 26) & 7) == 3)
		for (int i = 0; i < 4; i++) if (strb >> i & 1) ram[(p & 0xFFFFFC) + i] = data >> (8 * i);
	return false;
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "-v")) verbose = true;
	for (u32 a = 0; a < ram.size(); a += 4) { const u32 v = pattern(0x0C000000 | a); memcpy(&ram[a], &v, 4); }
	buildProgram();

	Vcpu_top *top = new Vcpu_top;
	top->clk = 0; top->rst_n = 0; top->req_ready = 0; top->rsp_valid = 0;
	top->pclk_tick = 1; top->irl = 15; top->ch2_done = 0; top->ch2_len = 0x200; top->pdtra_in = 1;
	for (int i = 0; i < 4; i++) { top->clk = !top->clk; top->eval(); }
	top->rst_n = 1;
	top->req_ready = 1;
	bool done = false;
	BusModel bus;
	// RAM transactions are logged as memory sees them: every beat of a line, in order
	auto logRam = [](bool w, u32 a, u32 d, u32 size, u32 strb) {
		const u32 p = a & 0x1FFFFFFF;
		if (((p >> 26) & 7) == 3) log_.push_back({w, p, d, size, strb});
	};
	bus.read = [&](u32 a, u32 size) { const u32 v = busRead(a); logRam(false, a, v, size, 0); return v; };
	bus.write = [&](u32 a, u32 d, u32 s, u32 size) { logRam(true, a, d, size, s); if (busWrite(a, d, s)) done = true; };
	u64 cycle = 0;
	while (!done && cycle < 2000000)
	{
		const bool aValid = top->req_valid;
		const u32 aAddr = top->req_addr, aData = top->req_wdata, aStrb = top->req_wstrb, aSize = top->req_size;
		const bool aWrite = top->req_write, aBurst = top->req_burst, aReady = top->rsp_ready;
		top->clk = 1;
		top->eval();
		cycle++;
		if (top->scif_tx_valid) scif += (char)top->scif_tx_data;
		top->ch2_done = 0;
		top->scif_rx_valid = 0;
		bus.edge(aValid, aWrite, aBurst, aAddr, aData, aStrb, aSize, aReady);
		if (top->exc_valid) { printf("the core took exception cause %u at %08X\n", top->exc_cause, top->exc_pc); fails++; break; }
		if (pulseCh2) { top->ch2_done = 1; pulseCh2 = false; }
		if (!rxq.empty()) { top->scif_rx_valid = 1; top->scif_rx_data = rxq.front(); rxq.erase(rxq.begin()); }
		top->irl = irl;
		top->rsp_valid = bus.rspValid;
		top->rsp_rdata = bus.rdata;
		top->clk = 0;
		top->eval();
		top->req_ready = bus.reqReady;
		top->eval();
	}
	if (!done) { printf("the program did not reach its end in %llu clocks\n", (unsigned long long)cycle); fails++; }
	printf("%s: %d of %d checks, %llu clocks\n", fails ? "FAIL" : "PASS", checks - fails, checks, (unsigned long long)cycle);
	top->final();
	delete top;
	return fails ? 1 : 0;
}

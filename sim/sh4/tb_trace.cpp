// tb_trace.cpp: the SH-4 port's core (rtl/sh4, from HS3) against an SH-4 trace from Flycast's interpreter
// (../work/awprof/tool, AWPROF_SH4_TRACE; the format is described in awprof.cpp).
//
// A stub program at 0xA0E00000 loads the trace's first state (registers, banks, control registers) and jumps to the
// trace's first instruction. From there the core runs the game's code out of the trace's RAM image. Loads outside RAM
// and the BIOS (registers, sound RAM, the cartridge) are answered from the trace's records, in order; stores there are
// checked against them. Every instruction the core retires is compared with the trace: its address and opcode, then
// the registers after it (R0-R15, the other bank, SR, GBR, SSR, SPC, VBR, MACH, MACL, PR). DMA blocks the trace saw
// land in RAM are written into the image after the instruction they followed.
//
// The caches are on as the trace's CCR has them (sh4_cache.sv), every line empty at the start: Flycast has no cache,
// so its memory is the truth there. The bench's RAM image holds only what the core wrote to the bus, so where a DMA
// read RAM (an 'E' record) the image must already hold those bytes: the dirty lines the game wanted seen must have
// been written back. The store queues are checked by their transfers (each PREF's 8 longwords, below). The comparison
// stops at the first difference or at an exception the core takes; interrupts are raised after the instruction the
// trace took them after.
//
// usage: tb_trace <trace.sh4trace.bin> [-n <instructions>] [-v] [-quiet] [-fsca <table>] [-dbgirq <n>] [-nocache] [-list <from> <n>] [-sqwatch <from> <n>]
//   -nocache: leave the caches off (CCR 0), as the bench ran before them
//   -fsca: FSCA's table (tools/sh4_fsca/mkfsca.py), served at physical 0x18000000 as the core reads it
//
// FIPR and FTRV: the core computes them as the chip does (sh4_fvec.sv), Flycast in double precision; they differ in the
// last bit now and then (7.8% of random FIPRs). The core's result is checked against the chip's (skmp's model,
// ../ref/skmp_fpu/sh4_fpu_approx.h) from the trace's registers before the instruction; then the trace's own values are
// written into the core's registers, so that the run goes on as Flycast's did.
#include "Vtrace_top.h"
#include "Vtrace_top___024root.h"
#include "verilated.h"
#include "sh4_fpu_approx.h"
#include "busmodel.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <algorithm>
#include <unordered_map>
#include <vector>
#include <map>
#include <set>
#include <array>

typedef uint32_t u32;
typedef uint64_t u64;
typedef uint8_t u8;
typedef uint16_t u16;

// ------------------------------------------------------------------------------------------------ the trace
struct Ins { u32 pc, op, r[16], sr, gbr, mach, macl, pr, fpul, fpscr; };
struct Mem { u32 ins, addr, size; u64 value; bool write; bool used; };
struct Rare { u32 ins, id, value; };
struct Dma { u32 ins, addr, size; size_t off; bool read; };	// read: an 'E' (a DMA reading RAM), else a 'D'
struct Evt { u32 ins, code; };

static std::vector<u8> file;
static std::vector<u8> ram, a0;
static u32 st0[89];
static std::vector<Ins> ins;
static std::vector<Mem> mems;		// loads and stores outside RAM and the BIOS
static std::vector<Rare> rares;
static std::vector<Dma> dmas;
static std::vector<Evt> evts;
struct Acc { u32 ins, word; bool used; };
static std::vector<Acc> accs;		// every load and store, RAM included (its longword's physical address)

// The store queues (rtl/sh4/cache.sv): the core keeps SQ0/SQ1 and QACR0/1 in its cache unit, so their loads and
// stores never reach the bus. The loader replays the trace's stores to them into a reference copy, and each PREF in
// the SQ area becomes the transfer the core must make: 8 longwords to {QACRn[4:2], Rn[25:5]}, checked as they come.
// With MMUCR.AT the target comes from the UTLB (cache.sv, sq_remap): a trace with a 'U' record has the entries, which
// the stub writes through the arrays, and a 'Q' record per transfer with the address Flycast used, which replaces the
// QACR one. The arrays and MMUCR are the core's own as well.
struct Flush { u32 ins, dst, data[8]; };
static std::vector<Flush> flushes;
static u32 refSQ[16], refQACR[2];
static bool hasU, hasQ;
static u32 utlbA[64], utlbD[64], remapF[64];	// the UTLB as its arrays read, and Flycast's sq_remap
static bool sqArea(u32 a) { return (a & 0xFC000000) == 0xE0000000; }
static bool qacrAddr(u32 a) { return a == 0xFF000038 || a == 0xFF00003C; }
static bool coreOwn(u32 a)
{
	// CCR, MMUCR, QACR, the queues, the cache arrays (F0/F1, F4/F5) and the UTLB's (F6/F7); TEA, TRA, EXPEVT and
	// INTEVT (exc_handler.sv), so the handlers' reads of INTEVT check the code the core latched
	const u32 t = a >> 24;
	return sqArea(a) || qacrAddr(a) || a == 0xFF000010 || a == 0xFF00001C || t == 0xF0 || t == 0xF1 || t == 0xF4 ||
		   t == 0xF5 || t == 0xF6 || t == 0xF7 || a == 0xFF00000C || a == 0xFF000020 || a == 0xFF000024 ||
		   a == 0xFF000028;
}
static bool pcStat;		// -pcstat: clocks per instruction address (the idle loop shows itself), top ones printed
static std::unordered_map<u32, std::pair<u64, u64>> pcs;	// address -> (retired, clocks since the one before)
static std::unordered_map<u32, u16> pcOp;					// address -> its opcode
// what an instruction is, roughly, for where the clocks go: 0 load, 1 store, 2 branch, 3 FPU load/store, 4 FPU other,
// 5 the rest (ALU, moves, system)
// The FPU instruction class of an opcode (0xF family, and LDS/STS FPUL/FPSCR), -1 for the rest.
static const char *fpuClassName[] = { "FADD/FSUB", "FMUL", "FDIV", "FCMP", "FMOV load", "FMOV store", "FMOV reg",
	"FLDS/FSTS", "FLOAT/FTRC", "FNEG/FABS/FLDI", "FSQRT", "FSRRA", "FIPR", "FTRV", "FSCA", "FRCHG/FSCHG", "FMAC",
	"FCNV", "LDS/STS FPUL/FPSCR" };
static int fpuClass(u16 op)
{
	const int hi = op >> 12, lo = op & 15, mid = (op >> 4) & 15;
	if (hi == 4 && (lo == 6 || lo == 0xA) && (mid == 5 || mid == 6)) return 18;		// LDS(.L) to FPUL/FPSCR
	if (hi == 0 && lo == 0xA && (mid == 5 || mid == 6)) return 18;						// STS FPUL/FPSCR
	if (hi == 4 && (lo == 2) && (mid == 5 || mid == 6)) return 18;						// STS.L
	if (hi != 0xF) return -1;
	switch (lo)
	{
	case 0: case 1: return 0;
	case 2: return 1;
	case 3: return 2;
	case 4: case 5: return 3;
	case 6: case 8: case 9: return 4;
	case 7: case 0xA: case 0xB: return 5;
	case 0xC: return 6;
	case 0xE: return 16;
	case 0xD:
		switch (mid)
		{
		case 0: case 1: return 7;
		case 2: case 3: return 8;
		case 4: case 5: case 8: case 9: return 9;
		case 6: return 10;
		case 7: return 11;
		case 0xA: case 0xB: return 17;
		case 0xE: return 12;
		case 0xF: if ((op & 0x0300) == 0x0100) return 13; if ((op & 0x0100) == 0) return 14; return 15;
		}
	}
	return -1;
}

static int opKind(u16 op)
{
	const int hi = op >> 12, lo = op & 15, mid = (op >> 4) & 15;
	switch (hi)
	{
	case 0x0: if (lo >= 0xC && lo <= 0xE) return 0; if (lo >= 4 && lo <= 6) return 1;
			  if (op == 0x000B || op == 0x002B || (lo == 3 && (mid == 0 || mid == 2))) return 2;
			  if (lo == 3 && mid >= 8 && mid <= 0xC) return mid == 0xC ? 1 : 0;	// PREF/OCB* as loads, MOVCA.L a store
			  return 5;
	case 0x1: return 1;
	case 0x2: return lo <= 6 && lo != 3 ? 1 : 5;
	case 0x4: if ((lo == 6 || lo == 7) ) return 0; if (lo == 2 || lo == 3) return 1;
			  if (lo == 0xB && (mid == 0 || mid == 2)) return 2; if (lo == 0xB && mid == 1) return 0;	// JSR/JMP, TAS.B
			  return 5;
	case 0x5: return 0;
	case 0x6: return lo <= 2 || (lo >= 4 && lo <= 6) ? 0 : 5;
	case 0x8: { const int s = (op >> 8) & 15;
				if (s == 4 || s == 5) return 0; if (s == 0 || s == 1) return 1;
				if (s == 9 || s == 0xB || s == 0xD || s == 0xF) return 2; return 5; }
	case 0x9: case 0xD: return 0;
	case 0xA: case 0xB: return 2;
	case 0xC: { const int s = (op >> 8) & 15;
				if (s >= 4 && s <= 6) return 0; if (s <= 2) return 1; if (s >= 0xC) return 0; return 5; }
	case 0xF: if (lo == 6 || lo == 8 || lo == 9) return 3; if (lo == 7 || lo == 0xA || lo == 0xB) return 3;
			  return 4;
	default: return 5;
	}
}
static bool noCache;		// -nocache: leave CCR at 0 (every access on the bus), as before the caches
static void refStore(u32 a, u32 size, u64 v)
{
	if (qacrAddr(a)) { refQACR[(a >> 2) & 1] = (u32)v; return; }
	if (size == 8) { refSQ[(a >> 2) & 15] = (u32)v; refSQ[((a + 4) >> 2) & 15] = (u32)(v >> 32); return; }
	u32& w = refSQ[(a >> 2) & 15];
	const u32 sh = 8 * (a & 3), mask = size == 1 ? 0xFFu << sh : size == 2 ? 0xFFFFu << sh : 0xFFFFFFFFu;
	w = (w & ~mask) | (((u32)v << (size >= 4 ? 0 : sh)) & mask);
}

static u32 rd32(size_t& p)
{
	u32 v;
	memcpy(&v, &file[p], 4);
	p += 4;
	return v;
}

static bool imagePhys(u32 phys) { return ((phys >> 26) & 7) == 3 || phys < 0x00200000; }

static bool loadTrace(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (!f) { fprintf(stderr, "cannot open %s\n", path); return false; }
	fseek(f, 0, SEEK_END);
	file.resize(ftell(f));
	fseek(f, 0, SEEK_SET);
	if (fread(file.data(), 1, file.size(), f) != file.size()) { fclose(f); return false; }
	fclose(f);
	size_t p = 0;
	if (rd32(p) != 0x31535741) { fprintf(stderr, "not an SH-4 trace\n"); return false; }
	u32 n = rd32(p);
	ram.assign(file.begin() + p, file.begin() + p + n); p += n;
	n = rd32(p);
	a0.assign(file.begin() + p, file.begin() + p + n); p += n;
	n = rd32(p);
	if (n != 89) { fprintf(stderr, "state words %u, expected 89\n", n); return false; }
	for (u32 i = 0; i < n; i++) st0[i] = rd32(p);
	for (u32 i = 0; i < 16; i++) refSQ[i] = st0[73 + i];
	refQACR[0] = st0[70]; refQACR[1] = st0[71];
	u32 sqAfter0[16], qacrAfter0[2];	// the queues after the first instruction (a start in a delay slot, below)
	memcpy(sqAfter0, refSQ, sizeof refSQ); memcpy(qacrAfter0, refQACR, sizeof refQACR);
	while (p < file.size())
	{
		const char t = file[p++];
		const u32 k = ins.empty() ? 0 : (u32)ins.size() - 1;	// the instruction this record follows
		switch (t)
		{
		case 'S': {
			Ins s;
			s.pc = rd32(p); s.op = rd32(p);
			for (int i = 0; i < 16; i++) s.r[i] = rd32(p);
			s.sr = rd32(p); s.gbr = rd32(p); s.mach = rd32(p); s.macl = rd32(p); s.pr = rd32(p);
			s.fpul = rd32(p); s.fpscr = rd32(p);
			if (ins.size() == 1) { memcpy(sqAfter0, refSQ, sizeof refSQ); memcpy(qacrAfter0, refQACR, sizeof refQACR); }
			ins.push_back(s);
			if ((s.op & 0xF0CF) == 0x0083)		// PREF, OCBI, OCBP, OCBWB @Rn: data requests the trace has no record of
			{
				const u32 a = s.r[(s.op >> 8) & 15], i = (u32)ins.size() - 1;
				accs.push_back({i, a & 0x1FFFFFFC, false});
				if ((s.op & 0xF0FF) == 0x0083 && sqArea(a))
				{
					Flush f;
					const u32 q = (a >> 5) & 1;
					f.ins = i;
					f.dst = ((refQACR[q] >> 2) & 7) << 26 | (a & 0x03FFFFE0);
					for (u32 w = 0; w < 8; w++) f.data[w] = refSQ[8 * q + w];
					flushes.push_back(f);
				}
			}
			break; }
		case 'X': { Rare r; r.ins = k; r.id = rd32(p); r.value = rd32(p); rares.push_back(r); break; }
		case 'R': case 'W': {
			Mem m; m.ins = k; m.addr = rd32(p); m.size = rd32(p);
			const u32 lo = rd32(p), hi = rd32(p);
			m.value = (u64)hi << 32 | lo; m.write = t == 'W'; m.used = false;
			if (coreOwn(m.addr))
			{
				// the core's own: not on the bus
				if (m.write && (sqArea(m.addr) || qacrAddr(m.addr))) refStore(m.addr, m.size, m.value);
			}
			else if (!imagePhys(m.addr & 0x1FFFFFFF) || (m.addr >> 29) == 7)
			{
				if (m.size == 8)
				{
					// a register pair outside RAM (KOF XI reads video memory with FMOV pairs): two longwords on the bus
					Mem h = m;
					m.size = 4; m.value = lo;
					h.size = 4; h.addr = m.addr + 4; h.value = hi;
					mems.push_back(m); mems.push_back(h);
				}
				else mems.push_back(m);
			}
			accs.push_back({k, m.addr & 0x1FFFFFFC, false});
			if (m.size == 8) accs.push_back({k, (m.addr + 4) & 0x1FFFFFFC, false});	// a register pair: two words
			break; }
		case 'D': case 'E': {
			Dma d; d.ins = k; d.addr = rd32(p); d.size = rd32(p); d.off = p; d.read = t == 'E'; p += d.size;
			dmas.push_back(d);
			break; }
		case 'I': { Evt e; e.ins = k; e.code = rd32(p); evts.push_back(e); break; }
		case 'U':
			for (u32 i = 0; i < 64; i++) utlbA[i] = rd32(p);
			for (u32 i = 0; i < 64; i++) utlbD[i] = rd32(p);
			for (u32 i = 0; i < 64; i++) remapF[i] = rd32(p);
			hasU = true;
			break;
		case 'Q': {
			const u32 a = rd32(p), dst = rd32(p);
			if (flushes.empty() || flushes.back().ins != k) { fprintf(stderr, "'Q' with no PREF at %zu\n", p - 9); return false; }
			flushes.back().dst = dst & 0x1FFFFFE0;
			hasQ = true;
			(void)a;
			break; }
		default: fprintf(stderr, "bad record '%c' at %zu\n", t, p - 1); return false;
		}
	}
	// A trace that starts in a branch's delay slot cannot be entered by a jump: start one instruction later, from the
	// state after it (its loads and stores are dropped, its DMA blocks and register changes applied now).
	auto isBranch = [](u32 op) {
		return (op & 0xE000) == 0xA000 || (op & 0xF900) == 0x8900 || (op & 0xF0DF) == 0x0003 || (op & 0xF0DF) == 0x400B ||
			   op == 0x000B || op == 0x002B || (op & 0xFF00) == 0xC300;
	};
	if (ins.size() > 2 && ins[1].pc != ins[0].pc + 2 && !isBranch(ins[0].op))
	{
		const Ins& s = ins[1];
		for (int i = 0; i < 16; i++) st0[i] = s.r[i];
		st0[24] = s.sr; st0[25] = s.gbr; st0[31] = s.mach; st0[32] = s.macl; st0[33] = s.pr; st0[34] = s.fpul;
		st0[35] = s.fpscr; st0[36] = s.pc;
		static const int rareSlot[45] = {
			37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52,      // fr0..15
			53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68,      // xf0..15
			16, 17, 18, 19, 20, 21, 22, 23, 26, 27, 30, 28, 29 };                // r_bank, SSR, SPC, VBR, SGR, DBR
		std::vector<Rare> r2;
		for (const Rare& r : rares) if (r.ins == 0) st0[rareSlot[r.id]] = r.value; else r2.push_back({r.ins - 1, r.id, r.value});
		rares.swap(r2);
		std::vector<Dma> d2;
		for (const Dma& d : dmas)
			if (d.ins == 0) { if (!d.read) for (u32 i = 0; i < d.size; i++) ram[(d.addr + i) & 0xFFFFFF] = file[d.off + i]; }
			else { Dma x = d; x.ins--; d2.push_back(x); }
		dmas.swap(d2);
		std::vector<Mem> m2;
		for (const Mem& m : mems) if (m.ins != 0) { Mem x = m; x.ins--; m2.push_back(x); }
		mems.swap(m2);
		std::vector<Acc> a2;
		for (const Acc& a : accs) if (a.ins != 0) a2.push_back({a.ins - 1, a.word, false});
		accs.swap(a2);
		std::vector<Evt> e2;
		for (const Evt& e : evts) if (e.ins != 0) e2.push_back({e.ins - 1, e.code});
		evts.swap(e2);
		std::vector<Flush> f2;
		for (const Flush& f : flushes) if (f.ins != 0) { Flush x = f; x.ins--; f2.push_back(x); }
		flushes.swap(f2);
		for (u32 i = 0; i < 16; i++) st0[73 + i] = sqAfter0[i];
		st0[70] = qacrAfter0[0]; st0[71] = qacrAfter0[1];
		ins.erase(ins.begin());
		printf("the trace starts in a delay slot: the bench starts one instruction later, at %08X\n", st0[36]);
	}
	return true;
}

// ------------------------------------------------------------------------------------------------ the stub
static const u32 STUB = 0x00E00000, POOL = 0x00E01000;
static std::vector<u8> stub(0x2000, 0);
static u32 stubEnd;			// address of the stub's last instruction (JMP's delay slot)

static void put16(u32 a, u32 v) { stub[a - STUB] = v & 0xff; stub[a - STUB + 1] = v >> 8; }
static void put32(u32 a, u32 v) { for (int i = 0; i < 4; i++) stub[a - STUB + i] = (v >> (8 * i)) & 0xff; }

static void buildStub()
{
	// state words: 0..15 r, 16..23 r_bank, 24 SR, 25 GBR, 26 SSR, 27 SPC, 28 SGR, 29 DBR, 30 VBR, 31 MACH, 32 MACL,
	// 33 PR, 34 FPUL, 35 FPSCR, 36 PC, 37..52 fr, 53..68 xf, 69 CCR, 70 QACR0, 71 QACR1, 72 MMUCR, 73..88 SQ
	std::vector<u32> code, pool;
	auto ld = [&](u32 v, u32 op) { pool.push_back(v); code.push_back(0x6086 | 8 << 4); code.push_back(op); };
	// R8 = the pool, from a literal at STUB+8 (MOV.L @(disp,PC) reaches only 1 KB, the stub is longer)
	code.push_back(0xD801);                                   // MOV.L @(1,PC),R8
	code.push_back(0xA003);                                   // BRA STUB+12
	code.push_back(0x0009);                                   //   NOP
	code.push_back(0x0009);
	code.push_back((0xA0000000 | POOL) & 0xFFFF);             // the literal
	code.push_back((0xA0000000 | POOL) >> 16);
	// the FPU: FPSCR = 0 (bank 0, 32-bit moves), bank 0's sixteen, FRCHG, bank 1's, then FPSCR and FPUL
	const bool fr = (st0[35] >> 21) & 1;
	ld(0, 0x406A);                                            // LDS R0,FPSCR
	for (int b = 0; b < 2; b++)
	{
		const u32 *src = &st0[(b == (int)fr) ? 37 : 53];       // physical bank b holds fr[] if FPSCR.FR == b
		for (u32 n = 0; n < 16; n++) { pool.push_back(src[n]); code.push_back(0xF089 | n << 8); }  // FMOV.S @R8+,FRn
		if (b == 0) code.push_back(0xFBFD);                   // FRCHG
	}
	ld(st0[35], 0x406A);                                      // LDS R0,FPSCR
	ld(st0[34], 0x405A);                                      // LDS R0,FPUL
	// the UTLB through its arrays (data array, then address array, each entry), then MMUCR: MOV.L R0,@R1
	auto st = [&](u32 a, u32 v) { pool.push_back(a); code.push_back(0x6186); pool.push_back(v); code.push_back(0x6086);
								  code.push_back(0x2102); };
	if (hasU)
		for (u32 e = 0; e < 64; e++) { st(0xF7000000 | e << 8, utlbD[e]); st(0xF6000000 | e << 8, utlbA[e]); }
	st(0xFF000010, st0[72]);
	// the store queues and QACR0/1: R1 = the area, then MOV.L R0,@(4i,R1) for each longword
	pool.push_back(0xE0000000); code.push_back(0x6186);       // MOV.L @R8+,R1
	for (u32 i = 0; i < 16; i++) { pool.push_back(st0[73 + i]); code.push_back(0x6086); code.push_back(0x1100 | i); }
	pool.push_back(0xFF000038); code.push_back(0x6186);
	for (u32 i = 0; i < 2; i++) { pool.push_back(st0[70 + i]); code.push_back(0x6086); code.push_back(0x1100 | i); }
	// CCR: the caches on as the game has them (from here, every line empty: Flycast's memory is the truth)
	if (!noCache) st(0xFF00001C, st0[69] & ~0x0808u);
	ld(st0[25], 0x401E);                                      // LDC R0,GBR
	ld(st0[30], 0x402E);                                      // LDC R0,VBR
	ld(st0[26], 0x403E);                                      // LDC R0,SSR
	ld(st0[27], 0x404E);                                      // LDC R0,SPC
	ld(st0[31], 0x400A);                                      // LDS R0,MACH
	ld(st0[32], 0x401A);                                      // LDS R0,MACL
	ld(st0[33], 0x402A);                                      // LDS R0,PR
	ld(st0[24], 0x400E);                                      // LDC R0,SR (the bank the trace has)
	for (u32 n = 0; n < 8; n++) ld(st0[16 + n], 0x408E | n << 4);  // LDC R0,Rn_BANK: the other bank
	for (u32 n = 0; n < 16; n++)
	{
		if (n == 8) continue;
		pool.push_back(st0[n]);
		code.push_back(0x6086 | n << 8 | 8 << 4);             // MOV.L @R8+,Rn
	}
	pool.push_back(st0[36]);
	code.push_back(0x6882);                                   // MOV.L @R8,R8: the first instruction's address
	code.push_back(0x482B);                                   // JMP @R8
	code.push_back(0xD800);                                   // MOV.L @(disp,PC),R8: R8 (in the delay slot)
	const u32 n = (u32)code.size();
	const u32 lit = (STUB + 2 * n + 3) & ~3u;                 // the literal for R8, after the code
	put32(lit, st0[8]);
	const u32 slot = STUB + 2 * (n - 1);
	code[n - 1] |= (lit - ((slot & ~3u) + 4)) / 4;
	if (lit + 4 > POOL || pool.size() * 4 > STUB + 0x2000 - POOL) { fprintf(stderr, "the stub does not fit\n"); exit(2); }
	for (u32 i = 0; i < n; i++) put16(STUB + 2 * i, code[i]);
	for (u32 i = 0; i < pool.size(); i++) put32(POOL + 4 * i, pool[i]);
	stubEnd = 0xA0000000 | slot;
}

// ------------------------------------------------------------------------------------------------ memory
static u64 ioReads, ioWrites, ioUnmatched, ioWriteDiff, a0Writes;
static size_t memCur;			// first not-yet-used record in mems
static u32 statFrom;				// -statfrom N: the per-address and stall statistics start at the trace's instruction N
static u32 committed;			// instructions of the trace retired so far

// FSCA's table (tools/sh4_fsca/mkfsca.py), at physical 0x18000000 as the core reads it (int_pipe.sv, FSCA_BASE)
static const u32 FSCA_PHYS = 0x18000000;
static std::vector<u32> fscaTable;
static u64 fscaReads;
static bool fscaPhys(u32 phys) { return phys >= FSCA_PHYS && phys < FSCA_PHYS + 0x40000; }

static u32 ldImage(u32 phys)
{
	const u32 w = phys & ~3u;
	if (w >= STUB && w < STUB + 0x2000)
		return stub[w - STUB] | stub[w - STUB + 1] << 8 | stub[w - STUB + 2] << 16 | (u32)stub[w - STUB + 3] << 24;
	if (((w >> 26) & 7) == 3)
	{
		const u32 o = w & 0xFFFFFF;
		return ram[o] | ram[o + 1] << 8 | ram[o + 2] << 16 | (u32)ram[o + 3] << 24;
	}
	const u32 o = w & 0x1FFFFF;
	return a0[o] | a0[o + 1] << 8 | a0[o + 2] << 16 | (u32)a0[o + 3] << 24;
}

static bool verbose;
static u32 listFrom, listN, sqFrom, sqN;	// -list a n
static bool dbgIrq;			// -dbgirq <n>: print the clocks around the n-th interrupt (0 = the first)
static u32 dbgSkip, dbgLeft;
static u32 cycFrom = ~0u, cycLeft;
// -stall: every clock in the trace charged to the instruction in IF/ID (or, with IF/ID empty, to the last one retired):
// it issues, or why not
enum { SL_ISSUE, SL_EMPTY_MISS, SL_EMPTY, SL_HZ_LDEX, SL_HZ_LDMA, SL_HZ_FPU, SL_HZ_FPSCR, SL_HZ_MAC, SL_HZ_SR, SL_HZ_STATE,
	   SL_MA_MISS, SL_MA_FPU, SL_MA_MAC, SL_MA_OTHER, SL_EX_MISS, SL_EX_BUS, SL_EX_DSLOT, SL_OTHER, SL_N };
static const char *slName[SL_N] = { "issue", "IF/ID empty, cache busy", "IF/ID empty", "load-use (EX)", "load-use (MA)",
	"FPU value", "FPSCR", "MAC state", "SR (T/S/M/Q)", "SR/RTE/ctrl", "MA waits, cache busy", "MA waits, FPU",
	"MA waits, MAC", "MA waits, other", "EX waits, cache busy", "EX waits for the bus", "EX waits, delay slot",
	"other (a taken BT/BF drops the next)" };
static bool stallStat;
static u64 maw[5], mawOp[16], fwBgOp[16], valBy[128], gapMa, gapId;	// (by the unit's operation: sh4_fpu.sv's op codes)
static u64 maw_unused;							// MA waits, FPU: the op waits for the unit, FTRV's rows, FCMP, FTRC, other (dbg_ma_fpu)
static u64 fwBg, fwTrue, fwFalse, fwOther;	// FPU value waits: a background result, a packet ahead writing what ID reads, one
											// the coarse interlock alone held (none since the exact one), other (dbg_fpu_split, int_pipe.sv)
static int memLat = 1, memGap = 1;
static bool sysMem;				// -sys: the machine's memory (busmodel.h); -syshit / -sysmiss: its two read latencies
static int sysHit = 9, sysMiss = 42, sysAhead = 8;
static int l2Protect, l2AheadN = 4, l2AheadAl, l2Stream, l2Back, pairsOpt;
static int l2Sets = 4096, l2Ways = 1, l2Split, l2ISets = 2048, l2IWays = 1, l2AheadOn = 1;	// -l2 sets ways, -l2i sets ways, -noahead
static const char *pcOut;	// -pcout FILE: per address: opcode, instructions retired, clocks, and the clocks of each stall kind
static FILE *daccOut;	// -dacc FILE: every data access the cache accepts, as (address, write) longwords pairs	// -memlat / -memgap: the memory model's latency and line-beat spacing (busmodel.h)
static u32 lastRetPc;
static u64 stCycles[32], stEntries[32];
static u32 stPrev;
static std::map<u32, std::array<u64, SL_N>> stallPc;	// -cyc K N: N clocks of per-clock state from instruction K on

// a load or store outside the images: the next unused trace record at that address, near the retired instruction
static u64 ioMissed;			// trace records the core never made (passed by 64 instructions)

static Mem *ioMatch(u32 phys, bool write)
{
	while (memCur < mems.size() && (mems[memCur].used || mems[memCur].ins + 64 < committed))
	{
		if (!mems[memCur].used)
		{
			ioMissed++;
			if (verbose)
				printf("  the core never made the trace's %s %08X (instruction %u)\n", mems[memCur].write ? "store" : "load",
					   mems[memCur].addr, mems[memCur].ins);
		}
		memCur++;
	}
	for (size_t i = memCur; i < mems.size() && mems[i].ins <= committed + 64; i++)
	{
		Mem& m = mems[i];
		if (!m.used && m.write == write && ((m.addr & 0x1FFFFFFF) & ~3u) == (phys & ~3u))
			return &m;
	}
	return nullptr;
}

static u32 busRead(u32 addr)
{
	const u32 phys = addr & 0x1FFFFFFF;
	if (phys >= STUB && phys < STUB + 0x2000) return ldImage(phys);
	if (imagePhys(phys)) return ldImage(phys);
	if (fscaPhys(phys))
	{
		fscaReads++;
		if (fscaTable.empty()) { if (verbose) printf("  FSCA table read with no table (-fsca)\n"); return 0; }
		return fscaTable[(phys - FSCA_PHYS) >> 2];
	}
	ioReads++;
	Mem *m = ioMatch(phys, false);
	if (!m)
	{
		ioUnmatched++;
		if (verbose) printf("  unmatched read %08X after instruction %u\n", addr, committed);
		return 0;
	}
	m->used = true;
	const u32 sh = 8 * (m->addr & 3);
	return m->size >= 4 ? (u32)m->value : (u32)m->value << sh;
}

static size_t flCur;			// the next store-queue transfer due, and its next longword
static u32 flWord;
static u64 flWrites, flDiff;

static void busWrite(u32 addr, u32 data, u32 strb)
{
	const u32 phys = addr & 0x1FFFFFFF;
	// a line written back from the operand cache to the address a store-queue transfer is due at (the line went out
	// before the game's OCBI of it; Flycast has no cache, so the trace has no such write) is a RAM write, not the
	// transfer: told apart by its first longword. A transfer that never comes is reported at the end (flCur < flDue).
	const bool wbFirst = flWord == 0 && flCur < flushes.size() && (phys & ~3u) == flushes[flCur].dst &&
						 data != flushes[flCur].data[0];
	if (!wbFirst && flCur < flushes.size() && (phys & ~3u) == flushes[flCur].dst + 4 * flWord)
	{
		const Flush& f = flushes[flCur];
		flWrites++;
		if (strb != 0xF || data != f.data[flWord])
		{
			flDiff++;
			if (verbose)
				printf("  SQ transfer of instruction %u, longword %u to %08X: core %08X (strobes %X), trace %08X\n", f.ins,
					   flWord, phys, data, strb, f.data[flWord]);
		}
		if (++flWord == 8) { flWord = 0; flCur++; }
		if (((phys >> 26) & 7) != 3) return;	// into RAM it lands in the image too (the trace's 'D' block agrees)
	}
	if (((phys >> 26) & 7) == 3)
	{
		const u32 o = (phys & ~3u) & 0xFFFFFF;
		for (int i = 0; i < 4; i++)
			if (strb >> i & 1) ram[o + i] = data >> (8 * i);
		return;
	}
	if (phys < 0x00200000) { a0Writes++; return; }		// the BIOS (flash): the trace has these as I/O
	ioWrites++;
	Mem *m = ioMatch(phys, true);
	if (!m) { ioUnmatched++; if (verbose) printf("  unmatched write %08X <- %08X\n", addr, data); return; }
	m->used = true;
	const u32 sh = 8 * (m->addr & 3);
	const u32 mask = m->size == 1 ? 0xFFu << sh : m->size == 2 ? 0xFFFFu << sh : 0xFFFFFFFFu;
	const u32 want = m->size >= 4 ? (u32)m->value : (u32)m->value << sh;
	if ((data & mask) != (want & mask))
	{
		ioWriteDiff++;
		if (verbose) printf("  write %08X: core %08X, trace %08X\n", addr, data & mask, want & mask);
	}
}

// ------------------------------------------------------------------------------------------------ the comparison
static u32 gpr[24];			// the core's registers by its physical number: 0-7 bank 0, 8-15 bank 1, 16-23 R8-R15
static u32 rare[45];		// the trace's other registers, as they stand
static u64 fvecChecked, fvecResync, nanResync;	// FIPRs and FTRVs checked against the chip; results where Flycast's differed
// FPU arithmetic the core finishes in the background (int_pipe.sv): FADD FSUB FMUL FDIV FMAC FLOAT FSQRT FSRRA FIPR
// FTRV
static bool isBgArith(u32 op)
{
	if ((op & 0xF000) != 0xF000) return false;
	const u32 lo = op & 15, m = (op >> 4) & 15;
	return lo <= 3 || lo == 0xE || (lo == 0xD && (m == 2 || m == 6 || m == 7 || m == 0xE)) || (op & 0xF3FF) == 0xF1FD;
}
static bool isNaN32(u32 v) { return (v & 0x7F800000) == 0x7F800000 && (v & 0x007FFFFF); }
// an operation in the background, one a unit: its physical registers (bank << 4 | n; FTRV four), the trace's values after the
// instruction, and for FIPR / FTRV the chip's (vec), the instruction
static struct { bool on; int n; int reg[4]; u32 want[4]; bool vec; u32 chip[4]; u32 k; u32 dst; bool patched; } bgPendU[2];	// the main unit, the divider
static u64 bgDeferred;			// results checked when written rather than at their instruction
static size_t rareCur, dmaCur;
static u64 dmaReads, dmaReadBytes, dmaReadDiff;	// the trace's 'E' records checked
static std::deque<std::pair<u32, u32>> last;	// the last instructions retired

static int activeBank(u32 sr) { return ((sr >> 30) & 1) && ((sr >> 29) & 1) ? 1 : 0; }	// MD and RB

static void dumpLast()
{
	printf("  last retired:");
	for (auto& l : last) printf(" %08X:%04X", l.first, l.second);
	printf("\n");
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	const char *path = nullptr;
	u64 maxIns = ~0ull;
	bool quiet = false;
	for (int i = 1; i < argc; i++)
	{
		if (!strcmp(argv[i], "-n") && i + 1 < argc) maxIns = strtoull(argv[++i], nullptr, 0);
		else if (!strcmp(argv[i], "-v")) verbose = true;
		else if (!strcmp(argv[i], "-quiet")) quiet = true;
		else if (!strcmp(argv[i], "-nocache")) noCache = true;
		else if (!strcmp(argv[i], "-memlat") && i + 1 < argc) memLat = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-dacc") && i + 1 < argc) daccOut = fopen(argv[++i], "wb");
		else if (!strcmp(argv[i], "-memgap") && i + 1 < argc) memGap = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-pcstat")) pcStat = true;
		else if (!strcmp(argv[i], "-sys")) sysMem = true;
		else if (!strcmp(argv[i], "-statfrom") && i + 1 < argc) statFrom = strtoul(argv[++i], nullptr, 0);
		else if (!strcmp(argv[i], "-l2") && i + 2 < argc) { l2Sets = atoi(argv[++i]); l2Ways = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-l2i") && i + 2 < argc) { l2Split = 1; l2ISets = atoi(argv[++i]); l2IWays = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-noahead")) l2AheadOn = 0;
		else if (!strcmp(argv[i], "-ahead") && i + 1 < argc) l2AheadOn = atoi(argv[++i]);   // 2: every miss brings four lines; 3: every instruction miss
		else if (!strcmp(argv[i], "-l2protect")) l2Protect = 1;
		else if (!strcmp(argv[i], "-l2stream")) l2Stream = 1;
		else if (!strcmp(argv[i], "-l2back")) l2Back = 1;
		else if (!strcmp(argv[i], "-pairs")) pairsOpt = 1;
		else if (!strcmp(argv[i], "-aheadn") && i + 2 < argc) { l2AheadN = atoi(argv[++i]); l2AheadAl = atoi(argv[++i]); }
		else if (!strcmp(argv[i], "-syshit") && i + 1 < argc) sysHit = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-sysmiss") && i + 1 < argc) sysMiss = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-sysahead") && i + 1 < argc) sysAhead = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-pcout") && i + 1 < argc) { pcOut = argv[++i]; stallStat = true; pcStat = true; }
		else if (!strcmp(argv[i], "-stall")) { stallStat = true; pcStat = true; }
		else if (!strcmp(argv[i], "-cyc") && i + 2 < argc) { cycFrom = strtoul(argv[++i], nullptr, 0); cycLeft = strtoul(argv[++i], nullptr, 0); }
		else if (!strcmp(argv[i], "-fsca") && i + 1 < argc)
		{
			FILE *t = fopen(argv[++i], "rb");
			fscaTable.resize(0x10000);
			if (!t || fread(fscaTable.data(), 4, 0x10000, t) != 0x10000) { fprintf(stderr, "cannot read %s\n", argv[i]); return 2; }
			fclose(t);
		}
		else if (!strcmp(argv[i], "-dbgirq") && i + 1 < argc) { dbgIrq = true; dbgSkip = strtoul(argv[++i], nullptr, 0); }
		else if (!strcmp(argv[i], "-sqwatch") && i + 2 < argc) { sqFrom = strtoul(argv[++i], nullptr, 0); sqN = strtoul(argv[++i], nullptr, 0); }
		else if (!strcmp(argv[i], "-list") && i + 2 < argc) { listFrom = strtoul(argv[++i], nullptr, 0); listN = strtoul(argv[++i], nullptr, 0); }
		else if (argv[i][0] != '-' && !path) path = argv[i];
	}
	if (!path) { fprintf(stderr, "usage: tb_trace <trace> [-n count] [-v] [-quiet]\n"); return 2; }
	if (!loadTrace(path)) return 2;
	if (ins.size() < 2) { fprintf(stderr, "the trace holds fewer than two instructions\n"); return 2; }
	if (listN)
	{
		// -list a n: the trace's instructions a to a+n-1 (PC, opcode, R0-R15, FPUL) and its store-queue transfers
		for (u32 k = listFrom; k < listFrom + listN && k < ins.size(); k++)
		{
			const Ins& e = ins[k];
			printf("%8u %08X %04X", k, e.pc, e.op);
			for (int r = 0; r < 16; r++) printf(" %08X", e.r[r]);
			printf(" fpul %08X fpscr %08X\n", e.fpul, e.fpscr);
			for (const Flush& f : flushes)
				if (f.ins == k)
				{
					printf("         SQ transfer to %08X:", f.dst);
					for (int w = 0; w < 8; w++) printf(" %08X", f.data[w]);
					printf("\n");
				}
		}
		return 0;
	}
	printf("trace: %zu instructions from %08X, %zu loads/stores outside RAM and BIOS, %zu DMA blocks, %zu events\n",
		   ins.size(), st0[36], mems.size(), dmas.size(), evts.size());
	// TRACE_IOLOG=1: the trace's writes outside RAM and its DMA blocks, in order (what a game asks of the system)
	if (getenv("TRACE_IOLOG"))
	{
		size_t di = 0;
		for (const Mem& m : mems)
		{
			while (di < dmas.size() && dmas[di].ins <= m.ins)
			{
				const Dma& d = dmas[di++];
				printf("io %9u DMA %s %08X %u bytes\n", d.ins, d.read ? "reads RAM" : "into RAM ", d.addr, d.size);
			}
			if (m.write) printf("io %9u W%u %08X %08llX\n", m.ins, m.size, m.addr, (unsigned long long)m.value);
		}
	}
	if (!((st0[24] >> 30) & 1)) { printf("the trace starts in user mode: the stub cannot load it\n"); return 2; }
	if ((st0[72] & 1) && !hasQ) printf("note: MMUCR.AT is set but the trace has no 'Q' records: transfers checked at QACR's targets\n");
	if (hasU)
	{
		// sq_remap as the stub's writes will leave it (cache.sv's rule, entries in order) against Flycast's
		u32 rm[64] = {};
		bool set[64] = {};
		for (u32 e = 0; e < 64; e++)
			if ((utlbA[e] >> 26) == 0x38)
			{
				const u32 sz = (utlbD[e] >> 7 & 1) * 2 + (utlbD[e] >> 4 & 1);
				static const u32 mask[4] = { 0x7FFFF, 0x7FFFC, 0x7FFC0, 0x7FC00 };
				rm[(utlbA[e] >> 20) & 63] = ((utlbD[e] >> 10) & mask[sz]) << 10;
				set[(utlbA[e] >> 20) & 63] = true;
			}
		u32 nset = 0, ndiff = 0;
		for (u32 i = 0; i < 64; i++) { nset += set[i]; if (rm[i] != remapF[i]) ndiff++; }
		printf("UTLB: %u store-queue megabytes mapped; %u of Flycast's 64 sq_remap entries differ from the entries'\n", nset, ndiff);
	}
	buildStub();
	for (u32 i = 0; i < 16; i++) { rare[i] = st0[37 + i]; rare[16 + i] = st0[53 + i]; }
	for (u32 i = 0; i < 8; i++) rare[32 + i] = st0[16 + i];
	rare[40] = st0[26]; rare[41] = st0[27]; rare[42] = st0[30]; rare[43] = st0[28]; rare[44] = st0[29];
	const u64 limit = std::min<u64>(maxIns, ins.size() - 1);	// the last instruction has no state after it

	Vtrace_top *top = new Vtrace_top;
	// an FPU register given the trace's value: every copy of its half of the file (sh4_fpr.sv: a RAM copy per reader);
	// and fpu_pre cleared: the FPU's operand latch, read a clock before, has the old value (int_pipe.sv)
	auto setFpr = [&](u32 r, u32 v) {
		auto *q = top->rootp;
		const u32 e = ((r >> 4) << 3) | ((r & 15) >> 1);
#define FPRC(h, k) q->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__u_fpr__DOT__##h##k[e] = v
		if (r & 1) { FPRC(od, 0); FPRC(od, 1); FPRC(od, 2); FPRC(od, 4); FPRC(od, 5); FPRC(od, 6); FPRC(od, 7); FPRC(od, 8);
		             FPRC(od, 9); FPRC(od, 10); FPRC(od, 11); FPRC(od, 12); }
		else { FPRC(ev, 0); FPRC(ev, 1); FPRC(ev, 2); FPRC(ev, 3); FPRC(ev, 4); FPRC(ev, 5); FPRC(ev, 6); FPRC(ev, 7);
		       FPRC(ev, 8); FPRC(ev, 9); FPRC(ev, 10); FPRC(ev, 11); FPRC(ev, 12); }
#undef FPRC
		q->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__fpu_pre = 0;
		q->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__div_pre = 0;
	};
	top->clk = 0; top->rst_n = 0; top->req_ready = 0; top->rsp_valid = 0; top->rsp_rdata = 0; top->rsp_fault = 0;
	top->int_valid = 0; top->int_level = 0; top->int_code = 0;
	for (int i = 0; i < 4; i++) { top->clk = !top->clk; top->eval(); }
	top->rst_n = 1;

	bool inTrace = false;
	BusModel bus;
	bus.lat = memLat; bus.gap = memGap;
	bus.sys = sysMem; bus.sysHit = sysHit; bus.sysMiss = sysMiss; bus.sysAhead = sysAhead;
	bus.l2Sets = l2Sets; bus.l2Ways = l2Ways; bus.l2Split = l2Split; bus.l2ISets = l2ISets; bus.l2IWays = l2IWays;
	bus.l2AheadOn = l2AheadOn; bus.l2Protect = l2Protect; bus.l2AheadN = l2AheadN; bus.l2AheadAl = l2AheadAl; bus.l2Stream = l2Stream; bus.l2Back = l2Back; bus.pairsOn = pairsOpt;
	bus.read = [](u32 a, u32) { return busRead(a); };
	bus.write = [](u32 a, u32 d, u32 s, u32) { busWrite(a, d, s); };
	u64 cycle = 0, idle = 0, irqTaken = 0, pairHalves = 0;
	int result = 0;
	std::string why;
	// Interrupts: the core must take each one after the same instruction k as the trace. It accepts one only at a
	// boundary with no data access past the retiring instruction accepted by its cache (int_pipe.sv, ma_inflight /
	// wb_mem_done); a request the cache has not accepted can still be dropped. So from two instructions before k until
	// the core acknowledges, the bench holds the pipeline's data requests off the cache (hold_d) unless the trace has the
	// access for an instruction up to k, and it raises the request when k retires. Each trace access admits one
	// request: the accepted ones are marked used (a later instruction may touch the same word, and the caches let it
	// in at once).
	size_t evCur = 0, accCur = 0, accMark = 0;
	auto nextIrq = [&]() { while (evCur < evts.size() && evts[evCur].code >= 0x10000) evCur++;
						   return evCur < evts.size() ? evts[evCur].ins : ~0u; };
	u32 irqK = nextIrq();
	dbgLeft = dbgIrq && dbgSkip == 0 ? 40 : 0;
	bool irqRaised = false;
	auto holdD = [&]() -> bool {
		if (!inTrace || irqK == ~0u || committed + 2 < irqK || !top->l_dreq) return false;
		if (committed > irqK) return true;		// k retired: nothing more until the core has taken the interrupt
		while (accCur < accs.size() && accs[accCur].ins < committed) accCur++;
		const u32 w = top->l_dacc_addr & 0x1FFFFFFC;
		if (fscaPhys(w)) return false;			// FSCA's table reads are the core's own, not in the trace
		for (size_t i = accCur; i < accs.size() && accs[i].ins <= irqK; i++)
			if (!accs[i].used && accs[i].word == w) return false;
		return true;
	};
	auto markAcc = [&](u32 w) {					// a data request accepted: the first unused trace access it can be
		while (accMark < accs.size() && accs[accMark].ins < committed) accMark++;
		for (size_t i = accMark; i < accs.size() && accs[i].ins <= committed + 8; i++)
			if (!accs[i].used && accs[i].word == w) { accs[i].used = true; return; }
	};
	top->hold_d = 0;
	top->req_ready = 1;
	while (true)
	{
		// the bus: busmodel.h (by default HS3's own bench: accept when idle, answer the next clock, drop when taken)
		const bool ackNow = top->int_valid && top->int_ack;	// the core takes the interrupt at this edge
		if (top->l_dacc) markAcc(top->l_dacc_addr & 0x1FFFFFFC);
		if (top->l_dacc && daccOut && inTrace) { const u32 r[2] = { top->l_dacc_addr, top->dbg_dwrite }; fwrite(r, 4, 2, daccOut); }
		const bool bValid = top->req_valid, bWrite = top->req_write, bBurst = top->req_burst, bReady = top->rsp_ready;
		bus.reqPairs = top->req_pairs;
		const u32 bAddr = top->req_addr, bData = top->req_wdata, bStrb = top->req_wstrb, bSize = top->req_size;
		top->clk = 1;
		top->eval();
		cycle++;
		bus.isI = stPrev == 7;		// the cache is at S_IFILL_REQ
		bus.edge(bValid, bWrite, bBurst, bAddr, bData, bStrb, bSize, bReady);

		// a result from the background now in its register: the trace's value (FIPR: the chip's, then the trace's put in).
		// Every write into fpr here also clears fpu_pre: the FPU's operand latch, read a clock before, has the old value
		// (int_pipe.sv), so the next arithmetic reads again at its start
		// (one for each unit: the main one, the divider)
		bool bgBad = false;
		for (int u = 0; u < 2 && !bgBad; u++)
		{
			auto &bgPend = bgPendU[u];
			// (the main unit's: busy no more, or its result written a clock ago: the next may have started in that clock)
			const auto *ipq = top->rootp;
			const bool uBusy = u ? ipq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgd_busy
			                     : ipq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_busy &&
			                       !(ipq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_wr_q &&
			                         ipq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_wq_dst == bgPendU[0].dst);
			if (!bgPend.on || uBusy) continue;
			bgPend.on = false;
			bool &bad = bgBad;
			for (int j = 0; j < bgPend.n && !bad; j++)
			{
				const int r = bgPend.reg[j];
				const u32 got = top->fpr[r], want = bgPend.vec ? bgPend.chip[j] : bgPend.want[j];
				// (already the trace's: put in the unit's result register before its write, the core's having been right)
				if (got == want || (isNaN32(got) && isNaN32(want)) || (bgPend.patched && got == bgPend.want[j]))
				{
					if (got != bgPend.want[j])
					{
						setFpr(r, bgPend.want[j]); top->eval();
						if (bgPend.vec) fvecResync++; else nanResync++;
					}
				}
				else
				{
					char b[160];
					snprintf(b, sizeof b, "instruction %u: its result from the background, %s%d core %08X %s %08X", bgPend.k,
							 (r >> 4) == (int)((ins[bgPend.k + 1].fpscr >> 21) & 1) ? "FR" : "XF", r & 15, got,
							 bgPend.vec ? "chip" : "trace", want);
					why = b; result = 1; bad = true;
				}
			}
		}
		if (bgBad) break;
		// a result from the background ready in its unit, not yet written: the value the bench puts in the register at
		// its write (the trace's, where the chip's FIPR or a NaN's encoding differs from Flycast's) put in the unit's
		// result register now, for the stores and operations that take it from there (int_pipe.sv: st_fwd_*, byp_*)
		for (int u = 0; u < 2; u++)
		{
			auto &bp = bgPendU[u];
			if (!bp.on || bp.n != 1) continue;
			auto *rq = top->rootp;
			const bool rdy = u ? (rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgd_busy &&
			                      (rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__u_fdiv__DOT__done ||
			                       rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgd_ready))
			                   : (rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_busy &&
			                      (rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__u_fpu__DOT__done ||
			                       rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_ready));
			if (!rdy) continue;
			u32 &r = u ? rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__u_fdiv__DOT__res
			           : rq->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__u_fpu__DOT__res;
			const u32 want = bp.want[0], chip = bp.vec ? bp.chip[0] : want;
			if (r != want && (r == chip || (isNaN32(r) && isNaN32(want)))) { r = want; bp.patched = true; if (bp.vec) fvecResync++; else nanResync++; top->eval(); }
		}

		// what the core did this clock
		if (ackNow)
		{
			top->int_valid = 0;
			irqRaised = false;
			irqTaken++;
			evCur++;
			irqK = nextIrq();
			if (dbgIrq) dbgLeft = irqTaken == dbgSkip ? 40 : 0;
		}
		if (top->exc_valid)
		{
			char b[96];
			snprintf(b, sizeof b, "the core took exception cause %u at %08X", top->exc_cause, top->exc_pc);
			why = b; result = 1; break;
		}
		if (top->ret_valid)
		{
			idle = 0;
			// a folded retire (int_pipe.sv, "fold"): two instructions, the second at pc + 2, its register write on lane 1
			const int nh = top->ret_fold ? 2 : 1;
			bool stop = false;
			for (int half = 0; half < nh; half++)
			{
			const u32 pc = top->ret_pc + 2 * half, op = half ? top->ret_inst2 : top->ret_inst;
			lastRetPc = pc;
			if (pcStat && inTrace)
			{
				static u64 lastRet;
				if (committed >= statFrom)
				{
					auto& e = pcs[pc];
					if (!e.first) pcOp[pc] = op;
					e.first += !top->ret_part;
					e.second += cycle - lastRet;
				}
				lastRet = cycle;
			}
			bool justEntered = false;
			if (!inTrace)
			{
				if (pc == stubEnd)
				{
					inTrace = true;
					justEntered = true;
					const int b = activeBank(st0[24]);
					for (int i = 0; i < 8; i++) { gpr[8 * b + i] = st0[i]; gpr[8 * (1 - b) + i] = st0[16 + i]; }
					for (int i = 8; i < 16; i++) gpr[8 + i] = st0[i];
				}
			}
			else
			{
				if (half == 0 && top->ret_we0) gpr[top->ret_r0 % 24] = top->ret_d0;
				if (half == nh - 1 && top->ret_we1) gpr[top->ret_r1 % 24] = top->ret_d1;
				if (half == 0) pairHalves += top->ret_part;
			}
			if (inTrace && !top->ret_part && !justEntered)
			{
				const u32 k = committed;
				const Ins& s = ins[k];
				last.push_back({pc, op});
				if (last.size() > 12) last.pop_front();
				char b[256];
				if (pc != s.pc || op != (s.op & 0xFFFF))
				{
					snprintf(b, sizeof b, "instruction %u: the core retired %08X:%04X, the trace has %08X:%04X", k, pc, op,
							 s.pc, s.op);
					why = b; result = 1; stop = true; break;
				}
				committed++;
				if (sqN && k >= sqFrom && k < sqFrom + sqN)
				{
					// -sqwatch a n: the store queues after each of instructions a to a+n-1
					auto& q = top->rootp->trace_top__DOT__u_core__DOT__g_cache__DOT__u_cache__DOT__sq;
					printf("  sq %8u %08X:%04X", k, pc, op);
					for (int w = 0; w < 16; w++) printf("%s%08X", w == 8 ? " | " : " ", (u32)q[w]);
					printf("\n");
				}
				if (statFrom && committed == statFrom)		// the caches are warm: count from here
					bus.l2Hits = bus.l2Misses = bus.l2Ahead = bus.waitWr = bus.l2IHits = bus.l2IMisses = bus.lineReads =
						bus.lineWrites = bus.singles = 0;
				// the trace's state after this instruction (and the FPU registers before it, for FIPR and FTRV)
				u32 frBefore[32];
				memcpy(frBefore, rare, sizeof frBefore);
				while (rareCur < rares.size() && rares[rareCur].ins <= k) { rare[rares[rareCur].id] = rares[rareCur].value; rareCur++; }
				while (dmaCur < dmas.size() && dmas[dmaCur].ins <= k)
				{
					const Dma& d = dmas[dmaCur++];
					if (!d.read)
						for (u32 i = 0; i < d.size; i++) ram[(d.addr + i) & 0xFFFFFF] = file[d.off + i];
					else
					{
						// a DMA read RAM here (channel 2, to the tile accelerator): with the caches on, every line the
						// game meant it to see must be in RAM by now, written back by the core
						dmaReads++; dmaReadBytes += d.size;
						u32 bad = 0, first = ~0u;
						for (u32 i = 0; i < d.size; i++)
							if (ram[(d.addr + i) & 0xFFFFFF] != file[d.off + i]) { bad++; if (first == ~0u) first = i; }
						if (bad)
						{
							dmaReadDiff++;
							if (verbose || dmaReadDiff <= 3)
								printf("  DMA read after instruction %u, %08X + %u: %u bytes differ, the first at %08X (core %02X, "
									   "trace %02X)\n", k, d.addr, d.size, bad, d.addr + first,
									   ram[(d.addr + first) & 0xFFFFFF], file[d.off + first]);
						}
					}
				}
				const Ins& e = ins[k + 1];
				const int bk = activeBank(e.sr);
				std::string diff;
				auto chk = [&](const char *name, u32 core, u32 want) {
					if (core != want) { char t[96]; snprintf(t, sizeof t, " %s core %08X trace %08X;", name, core, want); diff += t; }
				};
				for (int i = 0; i < 8; i++)
				{
					char nm[16];
					snprintf(nm, sizeof nm, "R%d", i); chk(nm, gpr[8 * bk + i], e.r[i]);
					snprintf(nm, sizeof nm, "R%d_BANK", i); chk(nm, gpr[8 * (1 - bk) + i], rare[32 + i]);
				}
				for (int i = 8; i < 16; i++) { char nm[8]; snprintf(nm, sizeof nm, "R%d", i); chk(nm, gpr[8 + i], e.r[i]); }
				// after the instruction an interrupt follows, the trace's next state is already the handler's: SR, SSR and
				// SPC are checked at the handler's first instruction instead
				const bool entry = k == irqK;
				// RTE: the core restores SR at the RTE (its slot runs with it), Flycast after the slot
				if (!entry && op != 0x002B)
					chk("SR", top->sr & 0x700003F3, e.sr & 0x700003F3);
				if (!entry)
				{
					chk("SSR", top->ssr, rare[40]);
					chk("SPC", top->spc, rare[41]);
				}
				// FPU arithmetic finishing in the background (int_pipe.sv): its register is checked when the result is
				// written (bgPend, at the top of the loop), against the trace's value after the instruction
				// Two units: the main one (bgf_*) and the divider (bgd_*: FDIV, FSQRT, FSRRA)
				const auto& ip = top->rootp;
				const bool bgdBusy = ip->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgd_busy;
				const u32 bgdDst = ip->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgd_dst;
				const bool bgfBusy = ip->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_busy;
				const u32 bgfDst = ip->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__bgf_dst;
				const bool divOp = (op & 0xF00F) == 0xF003 || (op & 0xF0EF) == 0xF06D;
				auto &bgPend = bgPendU[divOp ? 1 : 0];
				const bool bgBusy = divOp ? bgdBusy : bgfBusy;
				const u32 bgDst = divOp ? bgdDst : bgfDst;
				// (bgf_dst: bit 5 FTRV's group of four, bit 4 the physical bank, bits 3:0 the register; bgd_dst no bit 5)
				const u32 bgFb = (e.fpscr >> 21) & 1, bgBank = (bgDst >> 4) & 1, bgGrp = (bgDst >> 5) & 1;
				auto inBg = [&](u32 r) {
					const bool f = bgfBusy && (r >> 4) == ((bgfDst >> 4) & 1) &&
								   (((bgfDst >> 5) & 1) ? (r & 12) == (bgfDst & 12) : (r & 15) == (bgfDst & 15));
					const bool d = bgdBusy && (r >> 4) == ((bgdDst >> 4) & 1) && (r & 15) == (bgdDst & 15);
					return f || d;
				};
				const bool fipr = (op & 0xF0FF) == 0xF0ED, ftrvOp = (op & 0xF3FF) == 0xF1FD;
				if (bgBusy && !bgPend.on && isBgArith(op))
				{
					bgPend.on = true; bgPend.k = k; bgPend.vec = fipr || ftrvOp; bgPend.n = bgGrp ? 4 : 1; bgPend.dst = bgDst;
					bgPend.patched = false;
					for (int j = 0; j < bgPend.n; j++)
					{
						const u32 i = bgGrp ? (bgDst & 12) + j : bgDst & 15;
						bgPend.reg[j] = (int)((bgBank << 4) | i);
						bgPend.want[j] = bgBank != bgFb ? rare[16 + i] : rare[i];
					}
					const u32 n = (op >> 10) & 3, m = (op >> 8) & 3;
					u32 fvn[4], fvm[4];
					for (u32 j = 0; j < 4; j++) { fvn[j] = frBefore[4 * n + j]; fvm[j] = frBefore[4 * m + j]; }
					if (fipr) bgPend.chip[0] = sh4_fipr(fvm, fvn, 0);
					if (ftrvOp) { for (u32 j = 0; j < 4; j++) bgPend.chip[j] = fvn[j]; sh4_ftrv(frBefore + 16, bgPend.chip, 0); }
					if (bgPend.vec) fvecChecked++;
					bgDeferred++;
				}
				const bool vecLater = bgPend.on && bgPend.k == k;
				// FIPR FVm,FVn / FTRV XMTRX,FVn: the core's result against the chip's, then the trace's put in its place
				if (((op & 0xF0FF) == 0xF0ED || (op & 0xF3FF) == 0xF1FD) && !vecLater)
				{
					const bool ftrv = (op & 0xF3FF) == 0xF1FD;
					const u32 fb = (e.fpscr >> 21) & 1, n = (op >> 10) & 3, m = (op >> 8) & 3;
					u32 hw[4], fvn[4], fvm[4];
					for (u32 i = 0; i < 4; i++) { fvn[i] = frBefore[4 * n + i]; fvm[i] = frBefore[4 * m + i]; hw[i] = fvn[i]; }
					if (ftrv) sh4_ftrv(frBefore + 16, hw, 0);
					else hw[3] = sh4_fipr(fvm, fvn, 0);
					for (u32 i = ftrv ? 0 : 3; i < 4; i++)
					{
						const u32 r = (fb << 4) | (4 * n + i);
						if (top->fpr[r] != hw[i])
						{
							char t[128];
							snprintf(t, sizeof t, " %s FR%u core %08X chip %08X;", ftrv ? "FTRV" : "FIPR", 4 * n + i, top->fpr[r], hw[i]);
							diff += t;
						}
						else if (hw[i] != rare[4 * n + i]) { setFpr(r, rare[4 * n + i]); fvecResync++; }
					}
					fvecChecked++;
					top->eval();
				}
				// the FPU: the trace's fr[] is the bank FPSCR.FR names, xf[] the other
				chk("FPUL", top->fpul, e.fpul);
				chk("FPSCR", top->fpscr & 0x003FFFFF, e.fpscr & 0x003FFFFF);
				{
					// a NaN for a NaN: the SH-4 makes 0x7FBFFFFF (or passes one on), Flycast whatever the PC's FPU makes
					// (0xFFFFFFFF, a payload kept): taken as equal, the trace's put in so that moves and stores of it
					// stay in step
					auto isNaN = [](u32 v) { return (v & 0x7F800000) == 0x7F800000 && (v & 0x007FFFFF); };
					auto chkf = [&](const char *name, u32 r, u32 want) {
						if (top->fpr[r] != want && isNaN(top->fpr[r]) && isNaN(want)) { setFpr(r, want); nanResync++; top->eval(); }
						else chk(name, top->fpr[r], want);
					};
					const u32 fb = (e.fpscr >> 21) & 1;
					for (u32 i = 0; i < 16; i++)
					{
						char nm[16];
						if (!inBg((fb << 4) | i)) { snprintf(nm, sizeof nm, "FR%u", i); chkf(nm, (fb << 4) | i, rare[i]); }
						if (!inBg(((fb ^ 1) << 4) | i)) { snprintf(nm, sizeof nm, "XF%u", i); chkf(nm, ((fb ^ 1) << 4) | i, rare[16 + i]); }
					}
				}
				chk("GBR", top->gbr, e.gbr);
				// a multiply retires before its product is in MACH/MACL (the core writes it a clock later and holds
				// its readers): checked at the next instruction then
				if (!(top->dbg_hz >> 12 & 1))
				{
					chk("MACH", top->mach, e.mach);
					chk("MACL", top->macl, e.macl);
				}
				// JSR, BSR and BSRF: Flycast writes PR after the delay slot, the core at the branch;
				// they agree again after the slot, where PR is checked
				const bool link = (op & 0xF0FF) == 0x400B || (op & 0xF000) == 0xB000 || (op & 0xF0FF) == 0x0003;
				if (!link) chk("PR", top->pr, e.pr);
				chk("VBR", top->vbr, rare[42]);
				if (!diff.empty())
				{
					snprintf(b, sizeof b, "after instruction %u (%08X:%04X):", k, pc, op);
					why = std::string(b) + diff; result = 1; stop = true; break;
				}
				if (!quiet && committed % 100000 == 0)
					printf("  %u instructions, %llu clocks\n", committed, (unsigned long long)cycle);
				if (committed >= limit) { why = "end of the trace"; stop = true; break; }
				if (entry && !irqRaised)
				{
					const u32 code = evts[evCur].code;
					top->int_valid = 1;
					top->int_code = code;
					top->int_level = code >= 0x200 && code <= 0x3C0 ? 15 - (code - 0x200) / 0x20 : 15;
					irqRaised = true;
				}
			}
			}
			if (stop) break;
		}
		else if (++idle > 20000) { why = "no instruction retired in 20,000 clocks"; result = 1; break; }

		// no fold at the instruction the next interrupt follows (int_pipe.sv dbg_nofold_pc), from 256 before it
		top->rootp->trace_top__DOT__u_core__DOT__u_int_pipe__DOT__dbg_nofold_pc =
			(inTrace && irqK != ~0u && irqK < ins.size() && committed + 256 >= irqK) ? ins[irqK].pc : 1;
		top->rsp_valid = bus.rspValid;
		top->rsp_rdata = bus.rdata;
		top->rsp_two = bus.rspValid && bus.rspTwo;
		top->rsp_rdata2 = bus.rdata2;
		top->clk = 0;
		top->eval();
		top->req_ready = bus.reqReady;
		top->eval();
		top->hold_d = holdD();
		top->eval();
		if (inTrace && committed >= cycFrom && cycLeft)
		{
			cycLeft--;
			const u32 b = top->dbg_lbits;
			auto f = [&](int i) { return (b >> i) & 1; };
			// D: R/W request (+ ready) and address; I: F request (+ ready) and address; responses: D, F (Fp a pair)
			printf("  [%llu] D %s%s %08X  I %s%s %08X | rsp %s %s | IF %08X v%d%d%d%d iss%d hz%d exc%d mac%d | pr%d fp%d acc%d redir%d dreq%d dacc%d | st %2u | ret %d %08X:%04X\n",
				   (unsigned long long)cycle, f(31) ? (f(28) ? "W" : "R") : "-", f(30) ? "+" : " ", top->dbg_laddr,
				   f(29) ? "F" : "-", f(24) ? "+" : " ", top->dbg_iaddr, f(27) ? "D " : "  ", f(26) ? (f(25) ? "Fp" : "F ") : "  ",
				   top->dbg_ifpc, f(23), f(22), f(21), f(20), f(19), f(18), f(17), f(16), f(15), f(14), f(13), f(12), f(11), f(10),
				   b & 0xFF, top->ret_valid, top->ret_pc, top->ret_inst);
		}
		if (stallStat && inTrace)
		{
			const u32 b = top->dbg_lbits, h = top->dbg_hz;
			auto f = [&](int i) { return (b >> i) & 1; };
			auto g = [&](int i) { return (h >> i) & 1; };
			const bool ifv = f(23), iss = f(19), hz = f(18), busy = (b & 0x1F) != 0;
			int c;
			if (iss) c = SL_ISSUE;
			else if (!ifv) c = busy ? SL_EMPTY_MISS : SL_EMPTY;
			// nothing issues while EX or MA cannot move, whatever the hazards say: those first
			else if (!g(8)) c = busy ? SL_MA_MISS : g(11) ? SL_MA_FPU : g(10) ? SL_MA_MAC : SL_MA_OTHER;
			else if (!g(9)) c = busy ? SL_EX_MISS : (f(11) && !f(10)) ? SL_EX_BUS : SL_EX_DSLOT;
			else if (hz) c = g(5) ? SL_HZ_LDEX : g(6) ? SL_HZ_LDMA : g(3) ? SL_HZ_FPU : g(4) ? SL_HZ_FPSCR : g(2) ? SL_HZ_MAC :
							 g(1) ? SL_HZ_SR : g(0) ? SL_HZ_STATE : SL_OTHER;
			else c = SL_OTHER;
			const u32 pc = ifv ? top->dbg_ifpc : lastRetPc;
			const u32 st = b & 0x1F;
			if (committed >= statFrom && c == SL_HZ_FPU)
			{
				if (g(15)) fwBg++; else if (g(14)) fwTrue++; else if (g(13)) fwFalse++; else fwOther++;
			}
			if (committed >= statFrom && c == SL_MA_FPU)
			{
				maw[g(16) ? 0 : g(19) ? 1 : g(18) ? 2 : g(17) ? 3 : 4]++;
				if (g(16)) mawOp[(h >> 20) & 15]++;
			}
			if (committed >= statFrom && c == SL_HZ_FPU && g(15)) fwBgOp[(h >> 20) & 15]++;
			if (committed >= statFrom && c == SL_HZ_FPU && g(14)) valBy[(h >> 24) & 127]++;
			if (committed >= statFrom && c == SL_MA_FPU && (top->dbg_gap & 1)) gapMa++;
			if (committed >= statFrom && c == SL_HZ_FPU && (top->dbg_gap & 2)) gapId++;
			if (committed >= statFrom)
			{
				stallPc[pc][c]++;
				stCycles[st]++;
				if (st != stPrev && stPrev == 0) stEntries[st]++;
			}
			stPrev = st;
		}
		if (dbgIrq && inTrace && irqK != ~0u && committed + 1 >= irqK && dbgLeft)
		{
			dbgLeft--;
			printf("  [%llu] committed %u ret %d %08X | req %d data %d %08X ready %d | pend %d rsp %d | int %d ack %d bound %X\n",
				   (unsigned long long)cycle, committed, top->ret_valid, top->ret_pc, top->req_valid, top->req_is_data,
				   top->req_addr, top->req_ready, 0, bus.rspValid, top->int_valid, top->int_ack, top->dbg_bound);
		}
	}
	// a transfer goes out after its PREF retires: those of the last few instructions may still be under way
	size_t flDue = 0;
	for (const Flush& f : flushes) if (f.ins + 16 < committed) flDue++;
	if (!result && (flDiff || flCur < flDue)) { result = 1; why = "the store-queue transfers do not match the trace's"; }
	if (!result && dmaReadDiff) { result = 1; why = "RAM differs from what the trace's DMA read"; }
	printf("%s: %u instructions of the trace retired and matched, %llu clocks (%.2f a instruction)\n",
		   result ? "STOP" : "PASS", committed, (unsigned long long)cycle, committed ? (double)cycle / committed : 0.0);
	printf("  %s\n", why.c_str());
	if (bus.sys)
		printf("  the machine's memory (second-level hit %d clocks, miss %d): hits %llu, misses %llu (%llu read ahead), "
			   "clocks reads waited behind writes %llu\n", bus.sysHit, bus.sysMiss, (unsigned long long)bus.l2Hits,
			   (unsigned long long)bus.l2Misses, (unsigned long long)bus.l2Ahead, (unsigned long long)bus.waitWr);
	if (bus.sys)
		printf("  instruction fills: second-level hits %llu, misses %llu\n", (unsigned long long)bus.l2IHits,
			   (unsigned long long)bus.l2IMisses);
	printf("  memory (latency %d, a line beat every %d): line reads %llu, line writes %llu, single accesses %llu\n", bus.lat,
		   bus.gap, (unsigned long long)bus.lineReads, (unsigned long long)bus.lineWrites, (unsigned long long)bus.singles);
	printf("  FIPR and FTRV checked against the chip %llu, results where Flycast's differs (put in) %llu; NaNs in another encoding (put in) %llu\n",
		   (unsigned long long)fvecChecked, (unsigned long long)fvecResync, (unsigned long long)nanResync);
	printf("  FPU results from the background, checked when written: %llu\n", (unsigned long long)bgDeferred);
	printf("  interrupts taken %llu, register-pair FMOVs and FSCAs %llu, FSCA table reads %llu\n",
		   (unsigned long long)irqTaken, (unsigned long long)pairHalves, (unsigned long long)fscaReads);
	printf("  I/O reads %llu, writes %llu (%llu differ), unmatched %llu, trace's not made %llu; BIOS-area writes %llu\n",
		   (unsigned long long)ioReads, (unsigned long long)ioWrites, (unsigned long long)ioWriteDiff,
		   (unsigned long long)ioUnmatched, (unsigned long long)ioMissed, (unsigned long long)a0Writes);
	{
		// where the made ones went: the tile accelerator's polygon path (0x10), its texture path (0x11), RAM, other
		size_t ta = 0, tex = 0, mem = 0;
		for (size_t i = 0; i < flCur; i++)
		{
			const u32 d = flushes[i].dst;
			if ((d >> 24) == 0x10) ta++; else if ((d >> 24) == 0x11) tex++; else if (((d >> 26) & 7) == 3) mem++;
		}
		printf("  store-queue transfers %zu made, %zu due (%llu longwords, %llu differ): %zu to the TA, %zu to its texture "
			   "path, %zu to RAM, %zu elsewhere%s\n", flCur, flDue, (unsigned long long)flWrites, (unsigned long long)flDiff,
			   ta, tex, mem, flCur - ta - tex - mem, hasQ ? "" : " (targets from QACR: no 'Q' records)");
	}
	if (dmaReads || dmaReadDiff)
		printf("  channel-2 DMA reads of RAM checked %llu (%llu bytes), %llu differ\n", (unsigned long long)dmaReads,
			   (unsigned long long)dmaReadBytes, (unsigned long long)dmaReadDiff);
	if (pcStat && pcOut)
	{
		FILE *f = fopen(pcOut, "w");
		if (f)
		{
			fprintf(f, "#pc op instructions clocks");
			for (int k = 0; k < SL_N; k++) { fputc(' ', f); for (const char *c = slName[k]; *c; c++) fputc(*c == ' ' ? '_' : *c, f); }
			fputc('\n', f);
			for (const auto& e : pcs)
			{
				fprintf(f, "%08X %04X %llu %llu", e.first, pcOp.count(e.first) ? pcOp[e.first] : 0,
						(unsigned long long)e.second.first, (unsigned long long)e.second.second);
				const auto it = stallPc.find(e.first);
				for (int k = 0; k < SL_N; k++) fprintf(f, " %llu", it == stallPc.end() ? 0ull : (unsigned long long)it->second[k]);
				fputc('\n', f);
			}
			// stall clocks at addresses that never retired (flushed instructions)
			for (const auto& e : stallPc)
				if (!pcs.count(e.first))
				{
					fprintf(f, "%08X 0000 0 0", e.first);
					for (int k = 0; k < SL_N; k++) fprintf(f, " %llu", (unsigned long long)e.second[k]);
					fputc('\n', f);
				}
			fclose(f);
		}
	}
	if (pcStat)
	{
		std::vector<std::pair<u32, std::pair<u64, u64>>> v(pcs.begin(), pcs.end());
		std::sort(v.begin(), v.end(), [](const auto& x, const auto& y) { return x.second.first > y.second.first; });
		u64 n = 0, c = 0;
		for (const auto& e : v) { n += e.second.first; c += e.second.second; }
		printf("  by address (%zu addresses, %llu instructions, %llu clocks); the most retired:\n", v.size(),
			   (unsigned long long)n, (unsigned long long)c);
		// the idle loop: the addresses retired at least half as often as the most retired one; the rest is busy code
		u64 ln = 0, lc = 0;
		for (const auto& e : v) if (!v.empty() && 2 * e.second.first >= v[0].second.first) { ln += e.second.first; lc += e.second.second; }
		printf("  the hot loop (addresses retired at least half as often as the most): %llu instructions, %llu clocks "
			   "(%.2f each); the rest: %llu instructions, %llu clocks (%.2f each)\n", (unsigned long long)ln,
			   (unsigned long long)lc, (double)lc / std::max<u64>(1, ln), (unsigned long long)(n - ln),
			   (unsigned long long)(c - lc), (double)(c - lc) / std::max<u64>(1, n - ln));
		{
			static const char *kn[6] = { "loads", "stores", "branches", "FPU loads/stores", "FPU other", "the rest" };
			u64 kn_[6] = {}, kc[6] = {};
			for (const auto& e : v)
				if (2 * e.second.first < v[0].second.first)
				{
					const int k = opKind(pcOp[e.first]);
					kn_[k] += e.second.first; kc[k] += e.second.second;
				}
			printf("  the rest by kind:");
			for (int k = 0; k < 6; k++)
				printf(" %s %llu (%.2f each);", kn[k], (unsigned long long)kn_[k], (double)kc[k] / std::max<u64>(1, kn_[k]));
			printf("\n");
		}
			if (stallStat)
			{
				std::set<u32> hot;
				for (const auto& e : v) if (2 * e.second.first >= v[0].second.first) hot.insert(e.first);
				u64 sb[SL_N] = {}, sh[SL_N] = {}, tb_ = 0, th = 0;
				for (const auto& e : stallPc)
					for (int k = 0; k < SL_N; k++)
					{
						if (hot.count(e.first)) { sh[k] += e.second[k]; th += e.second[k]; }
						else { sb[k] += e.second[k]; tb_ += e.second[k]; }
					}
				printf("  clocks by what the instruction in IF/ID did (busy code %llu clocks, the hot loop %llu):\n",
					   (unsigned long long)tb_, (unsigned long long)th);
				for (int k = 0; k < SL_N; k++)
					if (sb[k] || sh[k])
						printf("    %-36s busy %10llu (%5.1f%%)   hot loop %10llu (%5.1f%%)\n", slName[k], (unsigned long long)sb[k],
							   100.0 * sb[k] / std::max<u64>(1, tb_), (unsigned long long)sh[k], 100.0 * sh[k] / std::max<u64>(1, th));
				// where "other" and "SR/RTE/ctrl" go: the busy addresses with the most of them, and their opcodes
				for (int cat : { (int)SL_OTHER, (int)SL_HZ_STATE, (int)SL_MA_MAC, (int)SL_HZ_MAC })
				{
					std::vector<std::pair<u64, u32>> top;
					for (const auto& e : stallPc)
						if (!hot.count(e.first) && e.second[cat]) top.push_back({ e.second[cat], e.first });
					std::sort(top.rbegin(), top.rend());
					printf("  %s, the most at:", slName[cat]);
					const size_t nTop = cat == SL_MA_MAC || cat == SL_HZ_MAC ? 16 : 6;	// the multiplier's: with the two before
					for (size_t k = 0; k < top.size() && k < nTop; k++)
					{
						const u32 a = top[k].second;
						if (nTop > 6)
							printf("\n    %08X: %04X %04X [%04X] %llu", a, pcOp.count(a - 4) ? pcOp[a - 4] : 0,
								   pcOp.count(a - 2) ? pcOp[a - 2] : 0, pcOp.count(a) ? pcOp[a] : 0, (unsigned long long)top[k].first);
						else
							printf(" %08X:%04X %llu;", a, pcOp.count(a) ? pcOp[a] : 0, (unsigned long long)top[k].first);
					}
					printf("\n");
				}
				// the cache's FSM: how often it left S_IDLE for each state, and the clocks in each (sh4_cache.sv state_t)
				static const char *stName[32] = { "IDLE", "STORE_WR", "ALLOC_WR", "WBUF_RD", "WBUF_CAP", "DRAIN_REQ",
					"DRAIN_WAIT", "IFILL_REQ", "IFILL_WAIT", "DFILL_REQ", "DFILL_WAIT", "STORE_REQ", "STORE_WAIT", "IBYP_REQ",
					"IBYP_WAIT", "DBYP_REQ", "DBYP_WAIT", "MMRD", "MMTAG", "MMTAG_WR", "MMDATA", "SQ_ADDR", "SQ_REQ", "SQ_WAIT",
					"UTLB_RD", "UTLB_SYNC", "FLUSH", "CB_DONE", "MOVCA_WR", "LOCK_INV" };
				// the FPU's instructions in busy code: how many retired, the clocks charged to them at retirement, and the
				// stall clocks with each one waiting in IF/ID (an FPU value it reads, or the FPU in MA ahead of it)
				{
					u64 fn[19] = {}, fc[19] = {}, fv[19] = {}, fm[19] = {};
					for (const auto& e : v)
						if (2 * e.second.first < v[0].second.first)
						{
							const int k = fpuClass(pcOp[e.first]);
							if (k >= 0) { fn[k] += e.second.first; fc[k] += e.second.second; }
						}
					for (const auto& e : stallPc)
						if (!hot.count(e.first) && pcOp.count(e.first))
						{
							const int k = fpuClass(pcOp[e.first]);
							if (k >= 0) { fv[k] += e.second[SL_HZ_FPU]; fm[k] += e.second[SL_MA_FPU]; }
						}
					printf("  MA waits, FPU, by what the op in MA does: waits for the unit %llu, FTRV's rows %llu, FCMP %llu, FTRC %llu, "
						   "other %llu\n", (unsigned long long)maw[0], (unsigned long long)maw[1], (unsigned long long)maw[2],
						   (unsigned long long)maw[3], (unsigned long long)maw[4]);
					{
						static const char *opn[16] = { "FADD", "FSUB", "FMUL", "FDIV", "FSQRT", "FMAC", "FLOAT", "FTRC", "FCMPEQ",
													   "FCMPGT", "FSRRA", "FIPR", "FTRV", "13", "14", "15" };
						printf("    the unit's operation while one waits for it:");
						for (int k = 0; k < 16; k++) if (mawOp[k]) printf(" %s %llu", opn[k], (unsigned long long)mawOp[k]);
						printf("\n    the unit's operation while a value reader waits for a background result:");
						for (int k = 0; k < 16; k++) if (fwBgOp[k]) printf(" %s %llu", opn[k], (unsigned long long)fwBgOp[k]);
						printf("\n");
						// the writers a value reader waits for (dbg_fpu_val): the reader (ID: stores, STS, FSCA; MA: the
						// arithmetic), then the kind of writer in EX, MA, WB (- none, L a load or LDS, M a WB move, A arithmetic)
						static const char kn[4] = { '-', 'L', 'M', 'A' };
						printf("  waits in the clock a background result is written: an FPU op in MA %llu, a value reader in ID %llu\n",
							   (unsigned long long)gapMa, (unsigned long long)gapId);
						printf("  FPU value waits by their writers (reader: EX MA WB):");
						for (int v = 0; v < 128; v++)
							if (valBy[v])
								printf(" %s:%c%c%c %llu", (v >> 6) ? "ID" : "MA", kn[v & 3], kn[(v >> 2) & 3], kn[(v >> 4) & 3],
									   (unsigned long long)valBy[v]);
						printf("\n");
					}
					printf("  FPU value waits by what holds them: a background result %llu, a packet ahead writing what ID reads %llu, "
						   "one the coarse interlock alone held (none now) %llu, other %llu\n", (unsigned long long)fwBg,
						   (unsigned long long)fwTrue, (unsigned long long)fwFalse, (unsigned long long)fwOther);
					printf("  FPU instructions in busy code (retired, clocks charged, waiting for an FPU value, behind the FPU "
						   "in MA):\n");
					for (int k = 0; k < 19; k++)
						if (fn[k])
							printf("    %-20s %8llu %9llu %9llu %9llu\n", fpuClassName[k], (unsigned long long)fn[k],
								   (unsigned long long)fc[k], (unsigned long long)fv[k], (unsigned long long)fm[k]);
				}
				printf("  the cache's FSM (entries from IDLE / clocks):");
				for (int k = 1; k < 32; k++)
					if (stCycles[k]) printf(" %s %llu/%llu;", stName[k] ? stName[k] : "?", (unsigned long long)stEntries[k],
											(unsigned long long)stCycles[k]);
				printf("\n");
			}
		for (size_t k = 0; k < v.size() && k < 16; k++)
			printf("    %08X  %9llu retired  %9llu clocks  %.2f each\n", v[k].first, (unsigned long long)v[k].second.first,
				   (unsigned long long)v[k].second.second, (double)v[k].second.second / std::max<u64>(1, v[k].second.first));
	}
	if (result) dumpLast();
	if (result)
		printf("  core SR %08X; interrupt request %s (code %03X, level %u)\n", top->sr,
			   top->int_valid ? "raised" : "not raised", top->int_code, top->int_level);
	if (result && evCur < evts.size())
		printf("  next trace event: %X after instruction %u\n", evts[evCur].code, evts[evCur].ins);
	if (result && committed < ins.size())
	{
		const Ins& s = ins[committed];
		printf("  next in the trace: %08X:%04X\n", s.pc, s.op);
	}
	top->final();
	delete top;
	return result;
}

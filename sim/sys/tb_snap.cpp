// tb_snap.cpp [-pictures n] [-seed s] [-old]: rtl/vram_snap.sv against what a picture must see. Random write beats into
// video memory (most into a few hundred blocks, so that blocks are written before and after a STARTRENDER), STARTRENDERs
// (some while a pass is owed or running), drawings that hold the passes back for a while (a picture's drawing starts
// once `busy` falls, as in holly_pvr), and a DDR3 port that is busy at random and answers reads after a delay, with the
// data as it is when each beat is read.
//
// Checked when each drawing starts, against video memory as it was at the picture's STARTRENDER (the last one before
// the drawing): every block not written since must be in the copy as it was then; with two sets of marks (not -old),
// also every block written since that was not waiting to be copied at the STARTRENDER, if the STARTRENDER came with no
// pass owed or running. -old counts those blocks without failing (the design with one set of marks gets them wrong).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <deque>
#include <vector>
#include "Vvram_snap.h"
#include "verilated.h"

typedef uint64_t u64;
typedef uint32_t u32;
static const u32 VB = 0x3220000, SB = 0x3700000;    // the module's word bases
static const u32 NW = 1u << 20, NB = 1u << 15;      // words, 32-word blocks
static Vvram_snap *t;
static u64 clocks;
static u32 rs = 1;
static u32 rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }

int main(int argc, char **argv)
{
	int pictures = 60, seed = 1, gapMax = 0;
	bool old = false;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-pictures")) pictures = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-seed")) seed = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-gap")) gapMax = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-old")) old = true;
	}
	rs = (u32)seed * 2654435761u + 7;
	std::vector<u64> vram(NW), snap(NW), atReq(NW), snapAtReq(NW);
	for (u32 i = 0; i < NW; i++) vram[i] = ((u64)rnd() << 32) | rnd();
	snap = vram;                        // (in the core everything in video memory was written, so marked, since power-on)
	std::vector<u64> lastWrite(NB, 0);
	std::vector<std::vector<u64>> wHist(NB), cHist(NB);     // a block's write beats and copy beats (debug)
	std::vector<u64> reqs;
	t = new Vvram_snap;
	// the port: reads queued, their beats delivered after a delay; a write burst's beats counted from its first
	struct Rd { u32 addr; u64 due; u64 d[32]; };      // (the data as at the read command, as DDR3 gives it)
	std::deque<Rd> rq;
	u32 rbeat = 0, wbeat = 0, waddr = 0;
	bool wburst = false;

	// the game: a few hundred hot blocks
	std::vector<u32> hot(300);
	for (auto& h : hot) h = rnd() % NB;

	u64 reqAt = 0;
	bool reqClean = false;              // the STARTRENDER came with no pass owed or running
	bool drawing = false, waitDraw = false;
	u64 drawEnd = 0, nextReq = 3000, reqDue = 0;
	bool needReq = false, fClean = false;
	u64 fAt = 0;
	auto fVram = vram, fSnap = snap;
	int pics = 0, bad = 0, checked = 0, newRule = 0, newRuleBad = 0, lateReqs = 0;
	u64 passClocks = 0;
	t->rst = 1; t->req = 0; t->flip = 0; t->hold = 0; t->w_take = 0; t->m_busy = 0; t->m_rvalid = 0;
	for (int i = 0; i < 4; i++) { t->clk = 0; t->eval(); t->clk = 1; t->eval(); }
	t->rst = 0;
	while (pics < pictures && clocks < 400000000ull) {
		// inputs for this clock (outputs as the last edge left them)
		const bool busy = t->busy;
		t->req = 0; t->flip = 0;
		// (-gap n: the hand-over up to n clocks after the STARTRENDER, the game writing on meanwhile)
		if (needReq && clocks >= reqDue && !waitDraw) {     // (the picture before has its drawing begun)
			t->req = 1; needReq = false; waitDraw = true;
			reqClean = fClean; reqAt = fAt; atReq = fVram; snapAtReq = fSnap;
		}
		if (clocks >= nextReq && !needReq && !t->req) {
			t->flip = 1;
			reqDue = clocks + (gapMax ? rnd() % gapMax : 0);
			if (reqDue == clocks) { t->req = 1; waitDraw = true; } else needReq = true;
			fClean = !busy;
			lateReqs += busy;
			fAt = clocks; reqs.push_back(clocks);
			fVram = vram;               // video memory as the picture must see it
			fSnap = snap;
			if (t->req) { reqClean = fClean; reqAt = fAt; atReq = fVram; snapAtReq = fSnap; }
			nextReq = clocks + 150000 + rnd() % 250000;
		}
		// a drawing starts once nothing is owed after a STARTRENDER, and holds the passes back meanwhile
		if (waitDraw && !busy && !t->req && !t->flip && !drawing) {
			// the check: the copy as the drawing will read it
			int b1 = 0;
			for (u32 b = 0; b < NB; b++) {
				const bool after = lastWrite[b] >= reqAt;
				bool owedAtReq = false;
				for (u32 w = 0; w < 32 && !owedAtReq; w++) owedAtReq = snapAtReq[b * 32 + w] != atReq[b * 32 + w];
				bool must = !after || (reqClean && pics > 0 && !owedAtReq);    // (the first picture after a reset takes both sets)
				if (!must) continue;
				bool same = true;
				for (u32 w = 0; w < 32 && same; w++) same = snap[b * 32 + w] == atReq[b * 32 + w];
				checked++;
				if (after) { newRule++; if (!same) newRuleBad++; }
				if (!same && (!after || !old) && b1 < 2 && getenv("SNAPDBG")) {
					printf("  block %05x req %llu (clean %d), reqs:", b, (unsigned long long)reqAt, reqClean);
					for (size_t k = reqs.size() > 4 ? reqs.size() - 4 : 0; k < reqs.size(); k++) printf(" %llu", (unsigned long long)reqs[k]);
					printf("\n   writes:");
					for (size_t k = wHist[b].size() > 6 ? wHist[b].size() - 6 : 0; k < wHist[b].size(); k++) printf(" %llu", (unsigned long long)wHist[b][k]);
					printf("\n   before:");
					{ int c = 0; for (size_t k = wHist[b].size(); k-- > 0 && c < 4;) if (wHist[b][k] < reqAt) { printf(" %llu", (unsigned long long)wHist[b][k]); c++; } }
					printf("\n   copies:");
					for (size_t k = cHist[b].size() > 3 ? cHist[b].size() - 3 : 0; k < cHist[b].size(); k++) printf(" %llu", (unsigned long long)cHist[b][k]);
					printf("\n");
				}
				if (!same && (!after || !old)) { if (b1 < 3) printf("picture %d: block %05x wrong (written %s the STARTRENDER, %s)\n", pics, b, after ? "after" : "before", owedAtReq ? "owed" : "not owed"); b1++; }
			}
			bad += b1;
			pics++;
			drawing = true; waitDraw = false;
			drawEnd = clocks + 20000 + rnd() % 300000;
		}
		if (drawing && clocks >= drawEnd) drawing = false;
		t->hold = drawing;
		passClocks += busy;
		// the DDR3 port
		t->m_busy = (rnd() % 100) < 30;
		t->m_rvalid = 0;
		if (!rq.empty() && rq.front().due <= clocks && (rnd() % 4)) {
			t->m_rdata = rq.front().d[rbeat];
			t->m_rvalid = 1;
			if (++rbeat == 32) { rbeat = 0; rq.pop_front(); }
		}
		bool snapWrite = false;
		u32 swa = 0;
		if (t->m_rd && !t->m_busy) {
			Rd r{ t->m_addr, clocks + 20 + rnd() % 60, {} };
			for (u32 k = 0; k < 32; k++) { const u32 a = r.addr + k; r.d[k] = (a >= VB && a < VB + NW) ? vram[a - VB] : 0; }
			rq.push_back(r);
		}
		if (t->m_we && !t->m_busy) {
			if (!wburst) { wburst = true; waddr = t->m_addr; wbeat = 0; }
			const u32 a = waddr + wbeat;
			if (a >= SB && a < SB + NW) snap[a - SB] = t->m_wdata;
			snapWrite = true; swa = a;
			if (wbeat == 0 && a >= SB && a < SB + NW) cHist[(a - SB) / 32].push_back(clocks);
			if (++wbeat == 32) wburst = false;
		}
		// the game's write beats (one beat a clock on the port: none in a clock the copy writes)
		t->w_take = 0;
		if (snapWrite) { t->w_take = 1; t->w_word = swa; }    // (the copy's own beats: outside video memory)
		else if (!t->req && !t->flip && (rnd() % 100) < 3) {    // (none in a STARTRENDER's clock: the module counts it before)
			const u32 b = (rnd() % 32) ? hot[rnd() % hot.size()] : rnd() % NB;
			const u32 w = b * 32 + rnd() % 32;
			vram[w] = ((u64)rnd() << 32) | rnd();
			lastWrite[b] = clocks; wHist[b].push_back(clocks);
			t->w_take = 1; t->w_word = VB + w;
		}
		{   // SNAPBLK=<hex block>: the module's steps on that block, its writes and the STARTRENDERs (debug)
			static const char *e = getenv("SNAPBLK");
			static const u32 wb = e ? (u32)strtoul(e, nullptr, 16) : ~0u;
			static u32 lastSt = 99;
			const u32 d = t->dbg, st = d >> 21, ix = d & 0xffff;
			if (wb != ~0u) {
				if (ix == wb && st != lastSt) printf("    %llu: st %u g %u sb %u%s%s\n", (unsigned long long)clocks, st, (d >> 18) & 1, (d >> 17) & 1, t->m_busy ? " busy" : "", t->w_take ? " (a write)" : "");
				if (t->w_take && t->w_word >= VB && t->w_word < VB + NW && (t->w_word - VB) / 32 == wb) printf("    %llu: write (st %u, idx %x, g %u)\n", (unsigned long long)clocks, st, ix, (d >> 18) & 1);
				if (t->flip) printf("    %llu: STARTRENDER (busy %d)\n", (unsigned long long)clocks, busy);
				lastSt = ix == wb ? st : 99;
			}
		}
		if (getenv("SNAPTRACE")) {      // the pulses and the module's state when it changes (debug)
			static unsigned lastS = ~0u; static int lines = 0;
			const unsigned sv = (((unsigned)t->dbg >> 18) & 5) | (t->busy << 8) | (t->merge << 9) | (drawing << 10) | (waitDraw << 11) | (needReq << 12);
			if ((t->flip || t->req || sv != lastS) && lines++ < 4000)
				printf("    %llu:%s%s st %u owed %u g %u busy %u merge %u drawing %d waitDraw %d needReq %d\n", (unsigned long long)clocks,
					t->flip ? " FLIP" : "", t->req ? " REQ" : "", (unsigned)t->dbg >> 21, ((unsigned)t->dbg >> 20) & 1, ((unsigned)t->dbg >> 18) & 1,
					t->busy, t->merge, drawing, waitDraw, needReq);
			lastS = sv;
		}
		t->clk = 0; t->eval(); t->clk = 1; t->eval();
		clocks++;
	}
	printf("tb_snap: %d pictures (%d STARTRENDERs while a pass was owed or running), %llu clocks, passes busy %.0f%%; "
	       "%d blocks checked, %d of them written after the STARTRENDER (%d wrong); %d wrong%s\n",
	       pics, lateReqs, (unsigned long long)clocks, 100.0 * passClocks / clocks, checked, newRule, newRuleBad, bad,
	       old ? " (-old: the blocks written after not counted)" : "");
	printf("%s\n", bad == 0 && pics >= pictures ? "PASS" : "FAIL");
	delete t;
	return bad == 0 && pics >= pictures ? 0 : 1;
}

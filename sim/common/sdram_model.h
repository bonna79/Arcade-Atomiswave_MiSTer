// sdram_model.h: the MiSTer's SDRAM chip (16 bits, 4 banks, 13-bit rows, 9-bit columns: 32 MB) for the benches, a clock
// at a time as rtl/sdram_main.sv sees it. Call edge() after each rising edge of the controller's clock with the pins it
// drives from that edge on; it returns what the data pins hold until the next edge. The chip's own clock is the
// controller's inverted, so a command is taken half a clock after its edge; a READ's halfword j is in the controller's
// input register at its RDCAP + j-th edge after the command's (rdcap: 3 at 81 MHz, the board's delays included).
// Checked: the power-up sequence (a wait, PRECHARGE ALL, refreshes, the mode register before anything else), each
// command's timing (tRCD, tRP, tRC, tRAS, tWR, tRFC, tMRD; a READ or WRITE not cutting the last one's burst short), the
// refresh interval, the mode (burst of 4, sequential, CAS latency 2, programmed write bursts), the data pins never
// driven by both, and a read's halfwords not masked (DQM on A12:A11, two clocks ahead of a read's data).
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>

struct SdramModel
{
	int rdcap = 3;
	int bl = 4;                         // the mode's burst length: 4 (rtl/sdram_main.sv) or 1 (rtl/aica_sdram.sv:
	                                    // single-location writes, mode 0x220)
	int tRCD = 2, tRP = 2, tRC = 6, tRAS = 4, tWR = 2, tRFC = 7, tMRD = 2;
	int refMax = 640;                   // clocks allowed between two refreshes on average once running (0: no check)
	int64_t refFirst = -1; uint64_t refRun = 0;
	int initMin = 100;                  // clocks before the first command (the bench's short power-up)
	std::vector<uint16_t> mem;
	uint64_t cyc = 0;
	bool modeOk = false;
	int initRefs = 0;
	uint64_t errors = 0;
	std::string firstErr;
	uint64_t nAct = 0, nRd = 0, nWr = 0, nPre = 0, nRef = 0;

	struct Bank { bool open = false; int row = 0; int64_t tAct = -1000, tPre = -1000, tWrEnd = -1000, tRd = -1000; };
	Bank bank[4];
	int64_t tRef = -1000, tMrs = -1000, tRw = -1000, lastRef = -1;
	// a read's halfwords: the edge before which each goes on the pins, its value (or masked)
	struct Rd { int64_t at; uint16_t v; };
	std::vector<Rd> rq;
	int64_t rdBusFrom = -1, rdBusTo = -1;   // the chip drives the data pins in these clocks
	// a write's data clocks: the edge, its bank / row / column
	int wLeft = 0, wBank = 0, wRow = 0, wCol = 0;
	int64_t rdFirst[4] = { -1, -1, -1, -1 };  // the clocks a read's halfwords are masked by DQM (READ's clock + j)

	SdramModel() : mem((size_t)1 << 24, 0) { for (size_t i = 0; i < mem.size(); i++) mem[i] = (uint16_t)(i * 2654435761u >> 7); }
	size_t idx(int b, int row, int col) const { return (((size_t)row << 2 | (size_t)b) << 9 | (size_t)(col & 511)); }
	void err(const char *fmt, int a = 0, int b = 0)
	{
		char t[200];
		snprintf(t, sizeof t, fmt, a, b);
		if (!errors) firstErr = std::string(t) + " at clock " + std::to_string(cyc);
		if (errors < 8) printf("  SDRAM model: %s at clock %llu\n", t, (unsigned long long)cyc);
		errors++;
	}
	// cmd {nCS, nRAS, nCAS, nWE}; returns the data pins' value for the next clock
	uint16_t edge(int cmd, int ba, int a, uint16_t dq_o, bool dq_oe)
	{
		const int64_t c = (int64_t)cyc;
		const int dqm = (a >> 11) & 3;
		// write data (the WRITE's clock and the three after it)
		if (wLeft)
		{
			if (!dq_oe) err("write data clock without the pins driven");
			uint16_t &m = mem[idx(wBank, wRow, wCol)];
			if (!(dqm & 1)) m = (uint16_t)((m & 0xFF00) | (dq_o & 0x00FF));
			if (!(dqm & 2)) m = (uint16_t)((m & 0x00FF) | (dq_o & 0xFF00));
			wCol = (wCol & ~3) | ((wCol + 1) & 3);
			if (--wLeft == 0) bank[wBank].tWrEnd = c;
		}
		if (dq_oe && c >= rdBusFrom && c <= rdBusTo) err("data pins driven by both");
		// DQM up while a read's halfword is on its way (two clocks ahead of it)
		for (int j = 0; j < 4; j++) if (rdFirst[j] == c && dqm) err("a read's halfword %d masked (DQM %d)", j, dqm);
		const bool nop = (cmd & 8) || cmd == 0x7;
		if (!nop)
		{
			const bool init = modeOk;
			switch (cmd & 7)
			{
			case 3:     // ACTIVE
			{
				Bank &b = bank[ba];
				if (!init) err("ACTIVE before the mode is set");
				if (b.open) err("ACTIVE to open bank %d", ba);
				if (c - b.tPre < tRP) err("ACTIVE %d clocks after PRECHARGE (tRP)", (int)(c - b.tPre));
				if (c - b.tAct < tRC) err("ACTIVE %d clocks after ACTIVE (tRC)", (int)(c - b.tAct));
				if (c - tRef < tRFC) err("ACTIVE %d clocks after REFRESH (tRFC)", (int)(c - tRef));
				if (c - tMrs < tMRD) err("ACTIVE %d clocks after the mode (tMRD)", (int)(c - tMrs));
				b.open = true; b.row = a & 0x1FFF; b.tAct = c; nAct++;
				break;
			}
			case 5:     // READ
			case 4:     // WRITE
			{
				const bool wr = (cmd & 7) == 4;
				Bank &b = bank[ba];
				if (!b.open) err(wr ? "WRITE to closed bank %d" : "READ from closed bank %d", ba);
				if (c - b.tAct < tRCD) err("READ/WRITE %d clocks after ACTIVE (tRCD)", (int)(c - b.tAct));
				if (c - tRw < bl) err("READ/WRITE %d clocks after the last (its burst cut)", (int)(c - tRw));
				if (!wr && bl == 1 && dqm) err("a read's halfword masked (DQM %d with its READ)", dqm);
				if (a & 0x400) err("auto precharge asked for");
				tRw = c;
				const int col = a & 0x1FF;
				if (wr)
				{
					wBank = ba; wRow = b.row; wCol = col; wLeft = 4; nWr++;
					// this clock's halfword
					uint16_t &m = mem[idx(wBank, wRow, wCol)];
					if (!dq_oe) err("WRITE without the pins driven");
					if (!(dqm & 1)) m = (uint16_t)((m & 0xFF00) | (dq_o & 0x00FF));
					if (!(dqm & 2)) m = (uint16_t)((m & 0x00FF) | (dq_o & 0xFF00));
					wCol = (wCol & ~3) | ((wCol + 1) & 3);
					wLeft = bl - 1;
					if (wLeft == 0) b.tWrEnd = c;
				}
				else
				{
					for (int j = 0; j < bl; j++)
					{
						const int cc = (col & ~3) | ((col + j) & 3);
						rq.push_back({ c + rdcap + j, mem[idx(ba, b.row, cc)] });
						rdFirst[j] = c + j;
					}
					if (c + 2 > rdBusTo) rdBusFrom = c + 2;     // (bl 1: READs a clock apart keep the pins)
					rdBusTo = c + 2 + bl;
					b.tRd = c; nRd++;
				}
				break;
			}
			case 2:     // PRECHARGE (A10: all)
			{
				for (int k = 0; k < 4; k++)
				{
					if (!((a & 0x400) || k == ba)) continue;
					Bank &b = bank[k];
					if (b.open)
					{
						if (c - b.tAct < tRAS) err("PRECHARGE %d clocks after ACTIVE (tRAS)", (int)(c - b.tAct));
						if (c - b.tWrEnd < tWR || (wLeft && wBank == k)) err("PRECHARGE %d clocks after write data (tWR)", (int)(c - b.tWrEnd));
						if (c - b.tRd < bl) err("PRECHARGE %d clocks after READ (its burst cut)", (int)(c - b.tRd));
					}
					b.open = false; b.tPre = c;
				}
				nPre++;
				break;
			}
			case 1:     // REFRESH
			{
				if (c < initMin) err("REFRESH during the power-up wait");
				for (int k = 0; k < 4; k++)
				{
					if (bank[k].open) err("REFRESH with bank %d open", k);
					if (c - bank[k].tPre < tRP) err("REFRESH %d clocks after PRECHARGE (tRP)", (int)(c - bank[k].tPre));
				}
				if (c - tRef < tRFC) err("REFRESH %d clocks after REFRESH (tRFC)", (int)(c - tRef));
				// the average (the chip lets a few refreshes be late as long as 8192 come in 64 ms)
				if (modeOk) { if (refFirst < 0) refFirst = c; else if (refMax && (c - refFirst) > (int64_t)refMax * (int64_t)(refRun + 8)) err("%d refreshes late", (int)((c - refFirst) / refMax - refRun)); refRun++; }
				tRef = c; lastRef = c; nRef++;
				if (!modeOk) initRefs++;
				break;
			}
			case 0:     // MODE
			{
				if (initRefs < 2) err("mode set after %d refreshes", initRefs);
				for (int k = 0; k < 4; k++) if (bank[k].open) err("mode set with bank %d open", k);
				if (bl == 4 && (a & 0x3FF) != 0x022) err("mode %03X (burst of 4, sequential, CAS latency 2)", a & 0x3FF);
				if (bl == 1 && (a & 0x3FF) != 0x220) err("mode %03X (single words, sequential, CAS latency 2)", a & 0x3FF);
				tMrs = c; modeOk = true;
				break;
			}
			default: err("command %d", cmd); break;
			}
		}
		else if (wLeft == 0 && dq_oe && !(c >= rdBusFrom && c <= rdBusTo)) { /* driven idle: harmless */ }
		if (!modeOk && !nop && c < initMin) err("command during the power-up wait");
		// the data pins until the next edge: the halfword due at it
		uint16_t out = 0xDEAD;
		for (size_t i = 0; i < rq.size(); )
		{
			if (rq[i].at == c + 1) { out = rq[i].v; rq.erase(rq.begin() + i); }
			else i++;
		}
		cyc++;
		return out;
	}
	// main RAM's byte b (as rtl/sdram_main.sv lays it out: word w = b >> 3 at bank w[8:7], row w[20:9], column w[6:0]*4,
	// the beat's halfword j = (b >> 1) & 3, its byte b & 1)
	void clear() { for (auto &h : mem) h = 0; }
	void setByte(uint32_t b, uint8_t v)
	{
		const uint32_t w = b >> 3;
		uint16_t &h = mem[idx((w >> 7) & 3, (int)(w >> 9), (int)((w & 127) << 2 | ((b >> 1) & 3)))];
		h = (b & 1) ? (uint16_t)((h & 0x00FF) | v << 8) : (uint16_t)((h & 0xFF00) | v);
	}
	uint8_t byte(uint32_t b) const
	{
		const uint32_t w = b >> 3;
		const uint16_t h = mem[idx((w >> 7) & 3, (int)(w >> 9), (int)((w & 127) << 2 | ((b >> 1) & 3)))];
		return (b & 1) ? (uint8_t)(h >> 8) : (uint8_t)h;
	}
};

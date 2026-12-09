// ddr3port.h: MiSTer's DDR3 port (the HPS's Avalon port: DDRAM_BUSY/RD/WE/ADDR/BURSTCNT/DIN/BE, DOUT/DOUT_READY) for the
// benches, over a sparse memory of the whole 4 GB word space. Reads are pipelined: each read command's beats come `lat`
// clocks after it is taken, in order, a beat a clock unless the port holds them (busyPct / 2 of the clocks); busy is
// raised busyPct of the clocks. Call before() ahead of the falling edge's eval (it sets the outputs for this clock) and
// after() once the core has driven its commands, before the rising edge.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <functional>
#include <unordered_map>
#include <vector>

struct Ddr3Port
{
	int lat = 20, busyPct = 10;
	uint32_t rng = 12345;
	uint64_t rdBeats = 0, wrBeats = 0;

	// the memory: 64-bit words by word address (29 bits), in pages of 64K words; a page not yet used is filled by `fill`
	// (if set) or zeros
	std::unordered_map<uint32_t, std::vector<uint64_t>> pages;
	std::function<uint64_t(uint32_t)> fill;
	uint64_t& word(uint32_t a)
	{
		auto& p = pages[a >> 16];
		if (p.empty())
		{
			p.assign(1 << 16, 0);
			if (fill) for (uint32_t i = 0; i < (1u << 16); i++) p[i] = fill((a & ~0xffffu) | i);
		}
		return p[a & 0xffff];
	}
	uint8_t rd8(uint64_t byteAddr) { return (uint8_t)(word((uint32_t)(byteAddr >> 3)) >> (8 * (byteAddr & 7))); }
	void wr8(uint64_t byteAddr, uint8_t v)
	{
		uint64_t& w = word((uint32_t)(byteAddr >> 3));
		const int s = 8 * (byteAddr & 7);
		w = (w & ~(0xffull << s)) | ((uint64_t)v << s);
	}
	uint32_t rd32(uint64_t b) { return rd8(b) | rd8(b + 1) << 8 | rd8(b + 2) << 16 | (uint32_t)rd8(b + 3) << 24; }
	void wr32(uint64_t b, uint32_t v) { for (int i = 0; i < 4; i++) wr8(b + i, (uint8_t)(v >> (8 * i))); }

	// the port's outputs for this clock
	bool busy = false, doutReady = false;
	uint64_t dout = 0;

	uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

	void before()
	{
		doutReady = false;
		for (auto& r : rq) if (r.wait > 0) r.wait--;
		if (!rq.empty() && rq.front().wait == 0 && (int)(rnd() % 100) >= busyPct / 2)
		{
			Rd& r = rq.front();
			dout = r.data[r.at++];
			doutReady = true;
			rdBeats++;
			if (--r.left == 0) rq.pop_front();
		}
		busy = (int)(rnd() % 100) < busyPct;
	}
	void after(bool rd, bool we, uint32_t addr, uint32_t burst, uint64_t din, uint32_t be)
	{
		if (busy) return;
		if (rd)
		{
			// the data as they are when the command is taken: a later write does not change them
			Rd r; r.left = burst ? (int)burst : 256; r.wait = lat; r.at = 0;
			for (int i = 0; i < r.left; i++) r.data.push_back(word(addr + i));
			rq.push_back(r);
		}
		if (we)
		{
			if (wleft == 0) { waddr = addr; wleft = burst ? (int)burst : 256; }
			uint64_t& w = word(waddr);
			for (int b = 0; b < 8; b++)
				if ((be >> b) & 1) w = (w & ~(0xffull << (8 * b))) | (din & (0xffull << (8 * b)));
			waddr++; wleft--; wrBeats++;
		}
	}
	bool idle() const { return rq.empty() && wleft == 0; }

private:
	struct Rd { std::vector<uint64_t> data; int left, wait, at; };
	std::deque<Rd> rq;
	int wleft = 0;
	uint32_t waddr = 0;
};

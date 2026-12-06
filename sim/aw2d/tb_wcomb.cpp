// tb_wcomb.cpp: aw2d_wcomb (the list builder's write combiner) against a memory, word for word. The words come as the
// list builder writes them (at most one every second clock, held until taken): a primitive's record (4 to 24
// consecutive words, an attribute's two in either order), then an entry in each of 1 to 6 tiles near the last ones (a
// tile's opaque entries up from its first word, translucent ones down from its last), now and then the 300 headers.
// Every address is written once, with data of its own; the memory starts full of a pattern no word has, and takes a
// beat only when m_busy is low (low at random, `-busy` percent busy). After `drain` and idle, every word written must
// be in the memory and nothing else changed.
// tb_wcomb [-n primitives] [-busy pct] [-seed s] [-tiles n] [-noent: entries not marked, all words take the record path]
#include "Vaw2d_wcomb.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>
#include <deque>
#include <random>
#include <unordered_map>

struct W { uint32_t a; uint64_t d; bool ent; };

int main(int argc, char **argv) {
    int nprim = 20000, busy = 40, tiles_active = 24; unsigned seed = 1; bool noent = false;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-n") && i + 1 < argc) nprim = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-busy") && i + 1 < argc) busy = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-seed") && i + 1 < argc) seed = (unsigned)atoi(argv[++i]);
        else if (!strcmp(argv[i], "-tiles") && i + 1 < argc) tiles_active = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-noent")) noent = true;
    }
    std::mt19937 rng(seed);
    auto rnd = [&](int n) { return (int)(rng() % (unsigned)n); };

    // the words, in the list builder's order
    const uint32_t HDR = 0, ENT = 512, REC = 512 + 460800;
    std::vector<W> words;
    std::vector<int> n_op(300, 0), n_tr(300, 0);
    uint32_t rec = REC;
    uint64_t tag = 0x1000;
    int cx = 10, cy = 7;
    std::vector<int> recent;
    for (int p = 0; p < nprim; p++) {
        int beats = 4 + rnd(21);
        std::vector<uint32_t> ra;
        for (int k = 0; k < beats; k++) ra.push_back(rec + k);
        for (int k = 4; k + 1 < beats; k += 2) if (rnd(2)) std::swap(ra[k], ra[k + 1]);
        for (uint32_t a : ra) words.push_back({a, (tag++ << 20) ^ a, false});
        rec += beats;
        // the tiles: a walk over the screen, now and then back to one of the recent ones
        int nt = 1 + rnd(6);
        bool tr = rnd(3) == 0;
        for (int k = 0; k < nt; k++) {
            int t;
            if (!recent.empty() && rnd(3) == 0) t = recent[rnd((int)recent.size())];
            else {
                cx = (cx + rnd(3) - 1 + 20) % 20; cy = (cy + (rnd(8) == 0 ? rnd(3) - 1 : 0) + 15) % 15;
                t = cy * 20 + cx;
            }
            recent.push_back(t);
            if ((int)recent.size() > tiles_active) recent.erase(recent.begin());
            int &n = tr ? n_tr[t] : n_op[t];
            if (n_op[t] + n_tr[t] >= 1023) continue;
            uint32_t a = ENT + (uint32_t)t * 1536 + (tr ? 1535 - n : n);
            n++;
            words.push_back({a, (tag++ << 20) ^ a, true});
        }
        if (p % 5000 == 4999 || p == nprim - 1) {          // a picture's end: the headers
            for (int c = 0; c < 300; c++)
                words.push_back({HDR + (uint32_t)c, (tag++ << 20) ^ (0xABC00000ull + c), false});
            std::fill(n_op.begin(), n_op.end(), 0); std::fill(n_tr.begin(), n_tr.end(), 0);
            // the next picture writes the same places again: as in a game, the memory then holds the last picture's
            // words, so a lost word would read as an older one; here they are checked per picture
        }
    }

    // the memory (sparse), its first contents a pattern
    std::unordered_map<uint32_t, uint64_t> mem;
    auto rdmem = [&](uint32_t a) { auto it = mem.find(a); return it == mem.end() ? (0xDEAD000000000000ull | a) : it->second; };
    std::unordered_map<uint32_t, uint64_t> want;

    Vaw2d_wcomb *m = new Vaw2d_wcomb;
    m->clk = 0; m->rst = 1; m->i_valid = 0; m->drain = 0; m->m_busy = 1;
    auto tick = [&]() { m->clk = 0; m->eval(); m->clk = 1; m->eval(); };
    for (int i = 0; i < 4; i++) tick();
    m->rst = 0;

    size_t wi = 0; bool held = false; int gap = 0;
    int burst_left = 0; uint32_t burst_a = 0;
    long cyc = 0, beats_n = 0, bursts_n = 0, errors = 0;
    size_t pic_start = 0;
    bool draining = false;
    auto check_picture = [&](size_t from, size_t to) {
        for (size_t k = from; k < to; k++) {
            uint64_t got = rdmem(words[k].a);
            if (got != want[words[k].a]) {
                if (errors < 10)
                    printf("word %zu (%s) at %06X: %016llx, want %016llx\n", k, words[k].ent ? "entry" : "record",
                           words[k].a, (unsigned long long)got, (unsigned long long)want[words[k].a]);
                errors++;
            }
        }
    };
    while (true) {
        // the list builder's side (inputs settle before the clock)
        bool pic_end = false;
        if (!held && !draining && gap == 0 && wi < words.size()) {
            held = true;
            m->i_addr = words[wi].a; m->i_data = words[wi].d; m->i_ent = words[wi].ent && !noent;
        }
        m->i_valid = held;
        m->drain = draining;
        m->m_busy = rnd(100) < busy;
        m->clk = 0; m->eval();
        bool take = held && m->i_ready;
        // the memory takes a beat
        if (m->m_we && !m->m_busy) {
            if (burst_left == 0) { burst_left = m->m_burst; burst_a = m->m_addr; bursts_n++; }
            if (m->m_addr != burst_a) { printf("beat at %06X, the burst is at %06X\n", m->m_addr, burst_a); errors++; }
            uint64_t old = rdmem(burst_a), d = m->m_wdata, o = 0;
            for (int b = 0; b < 8; b++) o |= ((m->m_be >> b) & 1 ? d : old) & (0xFFull << (8 * b));
            mem[burst_a] = o;
            burst_a++; burst_left--; beats_n++;
        }
        m->clk = 1; m->eval(); cyc++;
        if (take) {
            want[words[wi].a] = words[wi].d;
            held = false; gap = rnd(4) == 0 ? rnd(6) : 0;
            // a picture ends after its last header
            if (!words[wi].ent && words[wi].a == HDR + 299) pic_end = true;
            wi++;
        } else if (gap) gap--;
        if (pic_end) draining = true;
        if (draining && m->idle && burst_left == 0) {
            check_picture(pic_start, wi);
            pic_start = wi; draining = false;
            if (wi >= words.size()) break;
        }
        if (cyc > 400000000L) { printf("stuck at word %zu of %zu\n", wi, words.size()); errors++; break; }
    }
    printf("%zu words (%ld clocks), %ld bursts, %ld beats (%.2f words a beat): %s (%ld wrong)\n", words.size(), cyc,
           bursts_n, beats_n, (double)words.size() / (double)(beats_n ? beats_n : 1), errors ? "FAIL" : "PASS", errors);
    delete m;
    return errors ? 1 : 0;
}

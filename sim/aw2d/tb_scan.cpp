// tb_scan.cpp: aw2d_scanout's Flip screen. A memory holds a frame buffer whose every pixel is its own row and column
// ((row << 10) | column); the scan-out runs a few frames unflipped and then flipped (from a reset each time) and the
// last field of each kind is kept. Unflipped, line n of field f must show row 2 * n + (f ^ swap) (240p: 2 * n + dpar)
// when unfiltered; flipped, every pixel must be the unflipped picture's turned 180 degrees: 480i field f line n pixel x
// is unflipped field !f line 239 - n pixel 639 - x (the filter included: its blend is symmetric), 240p line n pixel x
// is unflipped line 239 - n pixel 639 - x (the same row parity). Five modes: 480i fields normal and swapped, 480i with
// the filter, 240p with either row parity. The memory is busy a random third of the time.
#include "Vaw2d_scanout.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include <random>

struct Cfg { const char *name; int p240, swap, filt, dpar; };
typedef std::vector<uint32_t> Pic;       // [field][line][x], 2 * 240 * 640

static uint32_t pix(int row, int col) { return ((uint32_t)row << 10) | (uint32_t)col; }

static Pic run(Vaw2d_scanout *m, const Cfg &c, int flip, std::mt19937 &rng) {
    Pic p(2 * 240 * 640, 0xFFFFFFFF);
    m->fb_base = 0x100000; m->p240 = c.p240; m->swap = c.swap; m->filt = c.filt; m->dpar = c.dpar; m->flip = flip;
    m->mem_busy = 0; m->mem_rvalid = 0; m->rst = 1;
    long req_addr = -1; int beats = 0, wait = 0;
    int line = 0, x = 0, fields = 0; bool in_v = true;
    std::vector<uint32_t> cur(240 * 640);
    for (long cyc = 0; fields < 9; cyc++) {
        if (cyc == 20) m->rst = 0;
        // the memory: a request is taken at a clock with mem_rd high and mem_busy low; 64 beats follow after 8 clocks
        bool take = m->mem_rd && !m->mem_busy && req_addr < 0;
        m->mem_rvalid = 0;
        if (req_addr >= 0) {
            if (wait > 0) wait--;
            else {
                long a = req_addr + beats - 0x100000;
                int row = (int)(a >> 9), beat = (int)(a & 511);
                m->mem_rvalid = 1;
                m->mem_rdata = ((uint64_t)pix(row, 2 * beat + 1) << 32) | pix(row, 2 * beat);
                if (++beats == 64) req_addr = -1;
            }
        }
        m->clk = 0; m->eval();
        m->clk = 1; m->eval();
        if (take) { req_addr = m->mem_addr; beats = 0; wait = 8; }
        m->mem_busy = (rng() % 3) == 0;
        if (m->rst || !m->ce_pix) continue;
        if (m->vblank) {
            if (!in_v && line > 0) {
                int f = c.p240 ? 0 : m->field;
                if (++fields > 4) std::copy(cur.begin(), cur.end(), p.begin() + f * 240 * 640);
            }
            in_v = true; line = 0; x = 0;
            continue;
        }
        in_v = false;
        if (m->hblank) { if (x > 0) { line++; x = 0; } continue; }
        if (line < 240 && x < 640) cur[line * 640 + x] = m->rgb;
        x++;
    }
    return p;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vaw2d_scanout *m = new Vaw2d_scanout;
    std::mt19937 rng(1);
    const Cfg cfgs[] = { {"480i", 0, 0, 0, 0}, {"480i swapped", 0, 1, 0, 0}, {"480i filter", 0, 0, 1, 0},
                         {"240p parity 0", 1, 0, 0, 0}, {"240p parity 1", 1, 0, 0, 1} };
    int fail = 0;
    for (const Cfg &c : cfgs) {
        Pic u = run(m, c, 0, rng), f = run(m, c, 1, rng);
        int bad = 0, nf = c.p240 ? 1 : 2;
        for (int fl = 0; fl < nf; fl++) for (int n = 0; n < 240; n++) for (int xx = 0; xx < 640; xx++) {
            uint32_t got_u = u[(fl * 240 + n) * 640 + xx], got_f = f[(fl * 240 + n) * 640 + xx];
            if (!c.filt) {
                int row = c.p240 ? 2 * n + c.dpar : 2 * n + (fl ^ c.swap);
                if (got_u != (pix(row, xx) & 0xFFFFFF)) { if (bad++ < 5) printf("  %s unflipped f%d n%d x%d: %06x, row %d wanted\n", c.name, fl, n, xx, got_u, row); }
            }
            uint32_t want = c.p240 ? u[(239 - n) * 640 + 639 - xx] : u[((1 - fl) * 240 + 239 - n) * 640 + 639 - xx];
            if (got_f != want) { if (bad++ < 5) printf("  %s flipped f%d n%d x%d: %06x, %06x wanted\n", c.name, fl, n, xx, got_f, want); }
        }
        printf("%s: %s\n", c.name, bad ? "FAIL" : "ok");
        if (bad) fail = 1;
    }
    delete m;
    return fail;
}

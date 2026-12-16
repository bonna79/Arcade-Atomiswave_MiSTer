// tb_lb.cpp: bench for aw2d_lb, the list builder. Sends a polygon stream into the RTL and into the model
// (lbmodel.h) and compares every word the two write to the list memory.
//
// usage: Vaw2d_lb [-scenes n] [-polys n] [-seed n] [-small] [-busy percent] [-gap percent] [-quiet]   random streams
//        -small: sprite-sized primitives, so that the tiles do not fill up
//        Vaw2d_lb -dump frame.bin [-busy percent] [-gap percent] [-lmout file]               a game's frame (../work/awprof/tool)
//        -lmout: the list memory as the RTL wrote it goes to a file, for the tile core's bench (tb_core -lists)
// -p240: the list builder's 240p mode (each line pair sampled at its middle, every texture filtered vertically)
// -busy: how often the list memory does not take a word; -gap: how often the stream has no word to give.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vaw2d_lb.h"
#include "Vaw2d_lb___024root.h"
#include "verilated.h"
#include "lbmodel.h"

static uint32_t rngState = 1;
static uint32_t rnd() { rngState ^= rngState << 13; rngState ^= rngState >> 17; rngState ^= rngState << 5; return rngState; }
static int rndi(int lo, int hi) { return lo + (int)(rnd() % (uint32_t)(hi - lo + 1)); }
static bool chance(int pct) { return (int)(rnd() % 100) < pct; }
static uint32_t fbits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

// ---------------------------------------------------------------------------------------------- random streams
static std::vector<uint32_t> words;
static void put8(const uint32_t *w) { for (int i = 0; i < 8; i++) words.push_back(w[i]); }

static bool smallPrims;
static float coord(bool wide)
{
    if (smallPrims) wide = false;
    if (chance(2)) {    // now and then something no screen holds
        static const uint32_t odd[] = { 0x7f800000, 0xff800000, 0x7fc00000, 0x00000001, 0x80000000, 0x4f000000, 0xcf000000, 0x45800000, 0xc5800000 };
        float f; memcpy(&f, &odd[rnd() % 9], 4); return f;
    }
    if (chance(3)) {    // far: beyond 32768 pixels, mostly below 2^23 (worked out from a corner in range), some beyond
        const float v = ldexpf(1.0f + (float)(rnd() % 100000) / 100000.0f, rndi(14, 24));
        return chance(50) ? -v : v;
    }
    float v = (float)rndi(wide ? -1500 : -80, wide ? 2200 : 720);
    switch (rnd() % 6) {
        case 0: v += 0.5f; break;
        case 1: v += (float)(rnd() % 256) / 256.0f; break;
        case 2: v += (float)(rnd() % 100000) / 100000.0f; break;
        default: break;
    }
    return v;
}
static float texc()
{
    switch (rnd() % 5) {
        case 0: return (float)rndi(0, 64) / 64.0f;
        case 1: return (float)rndi(-64, 192) / 64.0f;
        case 2: return (float)(rnd() % 100000) / 50000.0f - 0.5f;
        default: return (float)rndi(0, 256) / 256.0f;
    }
}
static uint32_t uv16(float u, float v) { return (fbits(u) & 0xffff0000) | (fbits(v) >> 16); }
static float unit() { return chance(5) ? (float)rndi(-2, 3) : (float)(rnd() % 1000) / 900.0f; }

struct V { float x, y, z, u, v; uint32_t col, ofs; float inten; };

// one list's worth of polygons and sprites
static void genList(int list, int npolys)
{
    for (int n = 0; n < npolys; n++) {
        if (chance(3)) {            // parameters the builder reads past
            uint32_t w[8];
            for (int i = 0; i < 8; i++) w[i] = rnd();
            static const int para[] = { 1, 2, 3, 6 };
            w[0] = (w[0] & 0x1fffffff) | (uint32_t)para[rnd() % 4] << 29;
            if ((w[0] >> 29) == 1 && chance(70)) {     // a user clip rectangle on the screen (the bits above kept)
                const int x0 = rndi(0, 19), y0 = rndi(0, 14);
                w[4] = (w[4] & ~63u) | (uint32_t)x0; w[6] = (w[6] & ~63u) | (uint32_t)(x0 + rndi(0, 12));
                w[5] = (w[5] & ~31u) | (uint32_t)y0; w[7] = (w[7] & ~31u) | (uint32_t)(y0 + rndi(0, 8));
            }
            put8(w);
        }
        const bool sprite = chance(12);
        const bool tex = chance(80), ofs = chance(30), gouraud = chance(50), uv16f = sprite || chance(30);
        const int col = sprite ? 0 : chance(60) ? 0 : chance(60) ? 2 : chance(40) ? 3 : 1;
        const bool vol = !sprite && chance(3);
        uint32_t g[8];
        for (int i = 0; i < 8; i++) g[i] = rnd();
        g[0] = (uint32_t)(sprite ? 5 : 4) << 29 | (uint32_t)list << 24 | (rnd() & 0x00ff0000)
             | (uint32_t)vol << 6 | (uint32_t)col << 4 | (uint32_t)tex << 3 | (uint32_t)ofs << 2 | (uint32_t)gouraud << 1 | (uint32_t)(uv16f && !sprite ? 1 : sprite ? 1 : 0);
        if (!sprite && !chance(30)) g[0] &= ~1u, g[0] |= (uint32_t)(uv16f ? 1 : 0);
        const bool uvIs16 = g[0] & 1;
        g[2] = (g[2] & ~0x3fu) | (uint32_t)rndi(0, 7) << 3 | (uint32_t)rndi(0, 7);
        if (col == 2 && !(vol || (tex && ofs))) for (int i = 4; i < 8; i++) g[i] = fbits(unit());
        put8(g);
        if (!sprite && col == 2 && (vol || (tex && ofs))) {
            uint32_t h[8];
            for (int i = 0; i < 8; i++) h[i] = fbits(unit());
            put8(h);
        }
        const bool modvol = list == 1 || list == 3;
        const int strips = rndi(1, 3);
        for (int s = 0; s < strips; s++) {
            const float z = (float)rndi(1, 2000) / 1000.0f;
            if (sprite || modvol) {
                // 64 bytes: a sprite's four corners, or a modifier volume's triangle
                float x0 = coord(false), y0 = coord(false), w0 = (float)rndi(1, smallPrims ? 60 : 200), h0 = (float)rndi(1, smallPrims ? 60 : 200);
                if (chance(30)) { w0 += 0.37f; h0 += 0.61f; }
                float c[4][2] = { { x0, y0 }, { x0 + w0, y0 }, { x0 + w0, y0 + h0 }, { x0, y0 + h0 } };
                if (chance(30)) { c[1][0] = x0; c[1][1] = y0 + h0; c[3][0] = x0 + w0; c[3][1] = y0; }   // the other way round
                if (chance(25)) { c[rnd() % 4][rnd() % 2] += (float)rndi(-20, 20); }                      // not a rectangle
                uint32_t a[8], b[8];
                a[0] = 0xe0000000 | (rnd() & 0x0fffffff) | 0x10000000;
                a[1] = fbits(c[0][0]); a[2] = fbits(c[0][1]); a[3] = fbits(z);
                a[4] = fbits(c[1][0]); a[5] = fbits(c[1][1]); a[6] = fbits(chance(90) ? z : z + 0.1f);
                a[7] = fbits(c[2][0]);
                b[0] = fbits(c[2][1]); b[1] = fbits(chance(90) ? z : z * 0.5f);
                b[2] = fbits(c[3][0]); b[3] = fbits(c[3][1]); b[4] = rnd();
                b[5] = uv16(texc(), texc()); b[6] = uv16(texc(), texc()); b[7] = uv16(texc(), texc());
                put8(a); put8(b);
                continue;
            }
            int len = chance(65) ? 4 : rndi(1, 9);
            std::vector<V> vs(len);
            const bool flat = chance(85);
            const float cx = coord(false), cy = coord(false);
            const bool tiny = chance(8);    // within a few pixels: some cover no pixel centre (left out as such)
            for (auto& v : vs) {
                v.x = coord(chance(10)); v.y = coord(chance(10)); v.z = flat ? z : (float)rndi(1, 2000) / 1000.0f;
                if (smallPrims && !chance(3)) { v.x = cx + (float)rndi(-4000, 4000) / 100.0f; v.y = cy + (float)rndi(-4000, 4000) / 100.0f; }
                if (tiny) { v.x = cx + (float)rndi(-150, 150) / 100.0f; v.y = cy + (float)rndi(-150, 150) / 100.0f; }
                v.u = texc(); v.v = texc(); v.col = rnd(); v.ofs = rnd(); v.inten = unit();
            }
            if (len == 4 && chance(75)) {
                // a rectangle, mostly a proper one
                const float x0 = coord(false), y0 = coord(false);
                float x1 = x0 + (float)rndi(-150, 300), y1 = y0 + (float)rndi(-150, 300);
                if (smallPrims) { x1 = x0 + (float)rndi(-40, 80); y1 = y0 + (float)rndi(-40, 80); }
                if (chance(30)) { x1 += (float)(rnd() % 256) / 256.0f; y1 += 0.5f; }
                const bool vert = chance(40);
                vs[0].x = x0; vs[0].y = y0;
                vs[1].x = vert ? x0 : x1; vs[1].y = vert ? y1 : y0;
                vs[2].x = vert ? x1 : x0; vs[2].y = vert ? y0 : y1;
                vs[3].x = x1; vs[3].y = y1;
                vs[3].u = vs[1].u + vs[2].u - vs[0].u; vs[3].v = vs[1].v + vs[2].v - vs[0].v;
                if (!gouraud || chance(40)) for (int i = 1; i < 4; i++) { vs[i].col = vs[0].col; vs[i].inten = vs[0].inten; }
                else {
                    uint32_t c3 = 0;
                    for (int k = 0; k < 4; k++) {
                        const int c0 = (vs[0].col >> (8 * k)) & 255, c1 = (vs[1].col >> (8 * k)) & 255, c2 = (vs[2].col >> (8 * k)) & 255;
                        c3 |= (uint32_t)std::max(0, std::min(255, c1 + c2 - c0 + (chance(10) ? rndi(-2, 2) : 0))) << (8 * k);
                    }
                    vs[3].col = c3;
                }
                if (chance(8)) vs[rnd() % 4].x += 1.0f;         // spoiled
                if (chance(8)) vs[3].u += 0.01f;
                if (chance(5)) vs[rnd() % 4].z *= 1.5f;
                if (chance(6)) {
                    // a fade's quad: the corners far off screen (33,000 to 200,000 pixels), mostly one look
                    const float fx0 = -(float)rndi(33000, 200000), fy0 = -(float)rndi(33000, 200000);
                    const float fx1 = (float)rndi(33000, 200000), fy1 = (float)rndi(33000, 200000);
                    vs[0].x = fx0; vs[0].y = fy0; vs[1].x = vert ? fx0 : fx1; vs[1].y = vert ? fy1 : fy0;
                    vs[2].x = vert ? fx1 : fx0; vs[2].y = vert ? fy0 : fy1; vs[3].x = fx1; vs[3].y = fy1;
                    for (auto& v : vs) v.z = vs[0].z;
                    if (chance(70)) for (int i = 1; i < 4; i++) { vs[i].col = vs[0].col; vs[i].inten = vs[0].inten; }
                    if (chance(25)) vs[rnd() % 4].y += 1000.0f;     // no rectangle, though it saturates like one
                }
            }
            const int vt = tex ? (col == 0 ? 3 : col == 1 ? 5 : 7) : (col == 0 ? 0 : col == 1 ? 1 : 2);
            const bool v64 = tex && (col == 1 || vol);
            for (int i = 0; i < len; i++) {
                const V& v = vs[i];
                uint32_t w[8];
                for (int k = 0; k < 8; k++) w[k] = rnd();
                w[0] = 0xe0000000 | (rnd() & 0x0fffffff);
                // now and then a strip is never ended: the next parameter ends it
                if (i == len - 1 && !chance(6)) w[0] |= 0x10000000;
                w[1] = fbits(v.x); w[2] = fbits(v.y); w[3] = fbits(v.z);
                if (tex) {
                    if (uvIs16) w[4] = uv16(v.u, v.v);
                    else { w[4] = fbits(v.u); w[5] = fbits(v.v); }
                }
                if (vt == 0 || vt == 3) { w[6] = v.col; w[7] = v.ofs; }
                else if (vt == 2 || vt == 7) { w[6] = fbits(v.inten); w[7] = fbits(unit()); }
                else if (vt == 1) { for (int k = 4; k < 8; k++) w[k] = fbits(unit()); }
                put8(w);
                if (v64) {
                    uint32_t h[8];
                    for (int k = 0; k < 8; k++) h[k] = fbits(unit());
                    put8(h);
                }
            }
        }
    }
    uint32_t e[8];
    for (int i = 0; i < 8; i++) e[i] = rnd();
    e[0] &= 0x1fffffff;
    put8(e);
}
static void genStream(int npolys)
{
    words.clear();
    genList(0, npolys * 2 / 5);
    if (chance(40)) genList(1, 3);
    genList(2, npolys * 2 / 5);
    if (chance(40)) genList(3, 3);
    genList(4, npolys / 5);
    if (chance(30)) {       // a stream that stops inside a strip
        uint32_t g[8] = { 0x80000008u, rnd(), rnd() & ~0x3fu, rnd(), 0, 0, 0, 0 };
        put8(g);
        for (int i = 0; i < 3; i++) {
            uint32_t w[8] = { 0xe0000000u, fbits(coord(false)), fbits(coord(false)), fbits(0.5f), fbits(texc()), fbits(texc()), rnd(), rnd() };
            put8(w);
        }
    }
}

static bool loadDump(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return false; }
    uint32_t head[11], n;
    if (fread(head, 4, 11, f) != 11 || head[0] != 0x32445741) { fprintf(stderr, "%s: no polygon stream in it\n", path); return false; }
    fseek(f, 4096 + 28L * (head[6] + head[7] + head[8]) + 28L * head[9] + head[10], SEEK_CUR);
    if (fread(&n, 4, 1, f) != 1 || fseek(f, n, SEEK_CUR) != 0 || fread(&n, 4, 1, f) != 1) return false;
    words.resize(n / 4);
    const bool ok = fread(words.data(), 4, words.size(), f) == words.size();
    fclose(f);
    return ok;
}

// ---------------------------------------------------------------------------------------------- the bench
static Vaw2d_lb *top;
static uint64_t cycles, rtlPut;
static std::vector<uint64_t> mem;
static int busyPct, gapPct;
static bool p240;
static uint64_t prof[64];           // clocks in each state (-prof)
static bool doProf;
static const char *stNames[] = {
    "M_CLEAR", "M_RX", "M_X2", "M_PCW", "M_SETTLE", "M_SHIFT", "M_UVROT", "M_VDONE", "M_CHK0", "M_CHK1", "M_CHK2", "M_CHK3",
    "M_CHK4", "E_START", "E_MM", "E_BOX", "E_DET1", "E_DET2", "E_DET3", "E_CHK", "P_SH", "P_M", "E_H0", "E_H1", "E_H2", "E_H3",
    "A_M0", "A_M1", "A_M2", "A_M3", "A_M4", "A_M5", "A_D0", "A_D2", "A_R0", "A_R1", "A_R2",
    "A_R3", "A_W0", "G_M0", "G_M1", "G_M2", "G_M3", "G_W0", "B_INIT", "B_RD", "B_CK", "B_NEXT", "E_DONE",
    "F_RD", "F_WR", "F_NEXT", "E_ROT", "E_FD0", "E_FD1", "E_FD2", "E_FD3" };

static void tick()
{
    top->lw_ready = !chance(busyPct);
    top->clk = 0; top->eval();
    if (doProf) prof[top->rootp->aw2d_lb__DOT__st & 63]++;
    if (top->lw_valid && top->lw_ready) {
        if (top->lw_addr >= mem.size()) mem.resize(top->lw_addr + 1, 0);
        mem[top->lw_addr] = top->lw_data;
        rtlPut++;
    }
    top->clk = 1; top->eval();
    cycles++;
}

static LbModel model;
static uint64_t differ, checkedWords, totalPrims, totalEntries, totalWords;
static bool quiet;

static void runStream(int s)
{
    model.reset();
    model.p240 = p240;
    top->p240 = p240;
    for (uint32_t w : words) model.word(w);
    model.finish();

    mem.assign(model.recBase, 0);
    rtlPut = 0;
    top->hdr_base = model.hdrBase; top->ent_base = model.entBase; top->rec_base = model.recBase; top->rec_end = model.recEnd;
    const uint64_t c0 = cycles, p0 = model.nPut;
    top->start = 1; tick(); top->start = 0;
    size_t i = 0;
    while (i < words.size() && cycles - c0 < 400000000ull) {
        top->ta_valid = !chance(gapPct);
        top->ta_data = words[i];
        top->clk = 0; top->eval();
        const bool taken = top->ta_valid && top->ta_ready;
        tick();
        if (taken) i++;
    }
    top->ta_valid = 0;
    top->finish = 1; tick(); top->finish = 0;
    while (!top->done && cycles - c0 < 400000000ull) tick();
    tick();
    const uint64_t clocks = cycles - c0;

    uint64_t d = 0;
    const size_t n = std::max(mem.size(), model.lm.size());
    for (size_t a = 0; a < n; a++) {
        const uint64_t r = a < mem.size() ? mem[a] : 0, m = a < model.lm.size() ? model.lm[a] : 0;
        if (r != m) {
            if (d < 6 && !quiet) {
                const char *what = a < model.entBase ? "header" : a < model.recBase ? "entry" : "record";
                printf("  stream %d, word %zu (%s): model %016llx rtl %016llx\n", s, a, what, (unsigned long long)m, (unsigned long long)r);
            }
            d++;
        }
    }
    static uint64_t modelPutBefore;
    const uint64_t modelPut = model.nPut - modelPutBefore;
    modelPutBefore = model.nPut;
    (void)p0;
    if (rtlPut != modelPut) d++;
    differ += d; checkedWords += n; totalPrims += model.prims.size(); totalEntries += model.nEntries; totalWords += words.size();
    if (!quiet)
        printf("stream %d: %zu words in, %zu primitives (%d rectangles, %d triangles), %d entries, %d dropped (rtl %d); "
               "%llu words written (rtl %llu); %llu clocks; %llu words differ\n", s, words.size(), model.prims.size(),
               model.nRect, model.nTri, model.nEntries, model.nDropped, (int)top->dropped, (unsigned long long)modelPut,
               (unsigned long long)rtlPut, (unsigned long long)clocks, (unsigned long long)d);
    if ((int)top->dropped != std::min(model.nDropped, 65535)) differ++;
    model.nRect = model.nTri = model.nEntries = model.nDropped = 0;
}

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    int scenes = 4, npolys = 300, seed = 1;
    const char *dump = nullptr, *lmout = nullptr;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-scenes")) scenes = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-polys")) npolys = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-seed")) seed = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-dump")) dump = argv[++i];
        else if (!strcmp(argv[i], "-lmout")) lmout = argv[++i];
        else if (!strcmp(argv[i], "-busy")) busyPct = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-gap")) gapPct = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-quiet")) quiet = true;
        else if (!strcmp(argv[i], "-small")) smallPrims = true;
        else if (!strcmp(argv[i], "-p240")) p240 = true;
        else if (!strcmp(argv[i], "-prof")) doProf = true;
    }
    rngState = (uint32_t)seed * 2654435761u + 1;
    top = new Vaw2d_lb;
    top->rst = 1; top->start = 0; top->finish = 0; top->p240 = 0; top->ta_valid = 0; top->lw_ready = 0;
    for (int i = 0; i < 4; i++) tick();
    top->rst = 0;
    if (dump) {
        if (!loadDump(dump)) return 2;
        const uint64_t c0 = cycles;
        runStream(0);
        if (lmout) {
            FILE *f = fopen(lmout, "wb");
            if (!f) { fprintf(stderr, "cannot write %s\n", lmout); return 2; }
            const uint32_t head[3] = { 0x314c5741, model.hdrBase, (uint32_t)mem.size() };     // "AWL1"
            fwrite(head, 4, 3, f);
            fwrite(mem.data(), 8, mem.size(), f);
            fclose(f);
        }
        printf("%zu words in, %llu primitives, %llu entries; %llu clocks; %llu words differ\n", words.size(),
               (unsigned long long)totalPrims, (unsigned long long)totalEntries, (unsigned long long)(cycles - c0),
               (unsigned long long)differ);
        printf("left out: %d without area, %d culled, %d off screen, %d within 2 x 2 pixels covering none, %d out of range, "
               "%d large triangles, %d vertices of formats not read, %d with no room for their records; %d tile entries user clipped\n",
               model.nDegenerate, model.nCulled, model.nEmpty, model.nSubpix, model.nBad, model.nBig, model.nUnsup, model.nRecFull,
               model.nUclip);
        printf("by list: opaque %d, translucent %d, punch-through %d\n", model.nList[0], model.nList[2], model.nList[4]);
        if (doProf) {
            uint64_t t = 0;
            for (int i = 0; i < 64; i++) t += prof[i];
            for (int i = 0; i < (int)(sizeof(stNames) / sizeof(*stNames)); i++)
                if (prof[i]) printf("  %-8s %9llu %5.1f%%\n", stNames[i], (unsigned long long)prof[i], 100.0 * prof[i] / t);
        }
    } else {
        for (int s = 0; s < scenes; s++) { genStream(npolys); runStream(s); }
        if (!quiet)
            printf("in them: %d sprites as a rectangle, %d as two triangles; %d primitives with gradients; %d vertices with "
                   "intensity colours, %d with float colours, %d with 16-bit texture coordinates; %d strips ended by another "
                   "parameter; %d long polygon parameters; %d modifier volume parameters; %d triangles with far corners; "
                   "left out: %d without area, %d culled, %d off screen, %d triangles within 2 x 2 pixels covering none, %d out of "
                   "range, %d large triangles, %d vertices of formats not read; %d steps clamped; %d tile entries user clipped\n",
                   model.cSpriteRect, model.cSpriteFan, model.cGrad, model.cIntensity, model.cFloat, model.cUv16, model.cFlush,
                   model.cGlobal64, model.cModVol, model.nFar, model.nDegenerate, model.nCulled, model.nEmpty, model.nSubpix, model.nBad,
                   model.nBig, model.nUnsup, model.nClamped, model.nUclip);
        printf("%d streams, %llu words in, %llu primitives, %llu entries, %llu words of list memory checked, %llu differ; %llu clocks\n",
               scenes, (unsigned long long)totalWords, (unsigned long long)totalPrims, (unsigned long long)totalEntries,
               (unsigned long long)checkedWords, (unsigned long long)differ, (unsigned long long)cycles);
    }
    delete top;
    return differ ? 1 : 0;
}

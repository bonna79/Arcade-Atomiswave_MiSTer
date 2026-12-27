// tb_core.cpp: bench for aw2d_core. Builds random scenes (rectangles and triangles over a handful of textures in
// every supported format), renders both fields in the RTL and in the model below, and compares every pixel.
//
// usage: Vaw2d_core [-scenes n] [-prims n] [-seed n] [-busy percent] [-alias] [-books] [-fog] [-pairs] [-tiny] [-modes] [-ppm file] [-quiet]
//        Vaw2d_core -dump frame.bin [-ta] [-ppm file] [-lmlat clocks] [-txlat clocks]    a game's frame (../work/awprof/tool)
//        -ta: the lists come from the frame's raw polygon stream through the list builder's model (lbmodel.h),
//        not from the profiler's parsed strips through the floating-point code below
//        -lists file: the lists are the list memory the list builder's RTL wrote (tb_lb -lmout)
//        -probe x,y: print every primitive the model draws at this pixel, in drawing order
//        -p240: with -ta, a 240p picture: the list builder samples each line pair at its middle and filters every
//        texture vertically; one field is drawn (the even lines), and the picture shows each line twice
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <deque>
#include <string>
#include <vector>
#include "Vaw2d_core.h"
#include "Vaw2d_core___024root.h"
#include "verilated.h"
#include "lbmodel.h"

static const int W = 640, H = 480, TW = 20, TH = 15;

static std::vector<uint8_t> vram(8 << 20);
static uint32_t pal[1024];
static int palCtrl;
static std::vector<uint64_t> lm;
static uint32_t bgArgb, bgDepth;
static uint32_t fogCol, fogDen;            // FOG_COL_RAM, FOG_DENSITY
static uint16_t fogTab[128];                // FOG_TABLE
static bool fogRand;                        // -fog: random scenes with fog
static uint64_t fogPx;                      // pixels the model fogged (f above 0)
static uint32_t rngState = 1;
static uint32_t rnd() { rngState ^= rngState << 13; rngState ^= rngState >> 17; rngState ^= rngState << 5; return rngState; }
static int rndi(int lo, int hi) { return lo + (int)(rnd() % (uint32_t)(hi - lo + 1)); }

// ---------------------------------------------------------------------------------------------- the model
static uint32_t expand(uint16_t t, int f)
{
    auto r5 = [](int v) { return (v << 3) | (v >> 2); };
    if (f == 0) return ((t & 0x8000) ? 0xff000000u : 0) | (r5((t >> 10) & 31) << 16) | (r5((t >> 5) & 31) << 8) | r5(t & 31);
    if (f == 1) { int g = (t >> 5) & 63; return 0xff000000u | (r5(t >> 11) << 16) | (((g << 2) | (g >> 4)) << 8) | r5(t & 31); }
    int a = t >> 12, r = (t >> 8) & 15, g = (t >> 4) & 15, b = t & 15;
    return (uint32_t)(a * 17) << 24 | (r * 17) << 16 | (g * 17) << 8 | (b * 17);
}
static int wrapc(int c, int s, bool clamp, bool flip)
{
    int size = 8 << s, mask = size - 1;
    c = (int16_t)c;
    if (clamp) return c < 0 ? 0 : c >= size ? mask : c;
    int t = c & mask;
    if (flip && ((c >> (s + 3)) & 1)) t = ~c & mask;
    return t;
}
static uint32_t twiddle(int u, int v, int nu, int nv)
{
    uint32_t r = 0;
    int m = std::min(nu, nv);
    for (int i = 0; i < 10; i++) {
        if (i < m) { r |= ((v >> i) & 1) << (2 * i); r |= ((u >> i) & 1) << (2 * i + 1); }
        else if (i < nu) r |= ((u >> i) & 1) << (m + i);
        else if (i < nv) r |= ((v >> i) & 1) << (m + i);
    }
    return r;
}
static uint16_t rd16(uint32_t a) { a &= 0x7ffffe; return vram[a] | (vram[a + 1] << 8); }
static uint32_t texel(const Prim& p, int ui, int vi)
{
    int tu = wrapc(ui, p.su, p.clampu, p.flipu), tv = wrapc(vi, p.sv, p.clampv, p.flipv);
    int nu = p.su + 3, nv = p.sv + 3;
    uint32_t idx = p.twid ? twiddle(tu, tv, nu, nv) : ((uint32_t)tv << nu) | tu;
    uint32_t base = (p.texaddr << 3) & 0x7fffff;
    bool pal4 = p.fmt == 5, pal8 = p.fmt == 6;
    uint16_t d;
    if (p.vq) {
        // the codes after the codebook, in a mipmapped texture after the smaller levels' (MAME's offsets, bytes)
        static const uint32_t vqLevel[8] = { 0x00006, 0x00016, 0x00056, 0x00156, 0x00556, 0x01556, 0x05556, 0x15556 };
        uint32_t a = (base + 2048 + (p.vqmip ? vqLevel[p.su] : 0) + twiddle(tu >> 1, tv >> 1, nu - 1, nv - 1)) & 0x7fffff;
        int code = vram[a];
        d = rd16(((p.texaddr & 0xfffff) << 3) + code * 8 + (((tu & 1) << 1) | (tv & 1)) * 2);
    } else if (pal4) d = vram[(base + (idx >> 1)) & 0x7fffff];
    else if (pal8) d = vram[(base + idx) & 0x7fffff];
    else d = rd16(base + idx * 2);
    if (pal4 || pal8) {
        int n = (idx & 1) ? (d >> 4) & 15 : d & 15;
        uint32_t e = pal[pal4 ? (p.palsel << 4) | n : ((p.palsel >> 4) << 8) | (d & 255)];
        return palCtrl == 3 ? e : expand((uint16_t)e, palCtrl);
    }
    return expand(d, p.fmt & 3);
}
static int mul8(int x, int f) { return ((x * (f + (f >> 7))) >> 8) & 255; }
static int add8(int a, int b) { return std::min(255, a + b); }
static int sat8(int32_t v) { return v < 0 ? 0 : (v >> 24) ? 255 : (v >> 16) & 255; }
static int factor(int f, int other, int sa, int da)
{
    switch (f) { case 0: return 0; case 1: return 255; case 2: return other; case 3: return 255 - other;
                 case 4: return sa; case 5: return 255 - sa; case 6: return da; default: return 255 - da; }
}
struct Px { bool valid; uint32_t z, argb; };
static bool preSort;                        // the region array's pre-sort bit: translucent polygons drawn as sent
static uint64_t zStat[2][2];                // per field: depth tests [opaque/translucent][failed/passed] (the hidden share)
static int probeX = -1, probeY = -1;       // -probe x,y: what the model draws at this pixel, primitive by primitive
static void drawPixel(const Prim& p, int x, int y, Px& px)
{
    int32_t at[10];
    for (int k = 0; k < (p.zg ? 10 : 9); k++)
        at[k] = (int32_t)((uint32_t)p.ref[k] + (uint32_t)(x - p.x0) * (uint32_t)p.ddx[k] + (uint32_t)(y - p.y0) * (uint32_t)p.ddy[k]);
    if (p.persp) {      // u and v: u / w and v / w divided by the depth plane (texel coordinates, 8 fraction bits)
        at[0] = (int32_t)((uint32_t)perspCoord(at[9], at[0], p.shu, p.bil) << 8);
        at[1] = (int32_t)((uint32_t)perspCoord(at[9], at[1], p.shv, p.bilv) << 8);
    }
    if (p.vcl) {        // 240p: v within the texel rows the primitive maps (8 fraction bits, as the core's v_lim)
        const int32_t v = at[1] >> 8, lo = p.vlo * 256, hi = (p.vlo + p.vspan) * 256;
        at[1] = (int32_t)((uint32_t)(v < lo ? lo : v > hi ? hi : v) << 8);
    }
    if (p.ucl) {        // and u within its columns (u_lim)
        const int32_t u = at[0] >> 8, lo = p.ulo * 256, hi = (p.ulo + p.uspan) * 256;
        at[0] = (int32_t)((uint32_t)(u < lo ? lo : u > hi ? hi : u) << 8);
    }
    const bool prb = x == probeX && y == probeY;
    if (prb) printf("  draw: %s edges %d %d %d, texel (%d,%d)%s, depth %08x, ", p.tri ? "tri" : "rect", at[6], at[7], at[8],
                    at[0] >> 16, at[1] >> 16, p.persp ? " persp" : "", p.zg ? zfloat(p.zexp, at[9]) : p.depth);
    if (p.tri && (at[6] < 0 || at[7] < 0 || at[8] < 0)) { if (prb) printf("outside\n"); return; }
    uint32_t col = p.grad ? (uint32_t)sat8(at[2]) << 24 | sat8(at[3]) << 16 | sat8(at[4]) << 8 | sat8(at[5]) : p.flat;
    int ca = p.usea ? col >> 24 : 255;
    int s[4];   // b g r a
    if (!p.tex) { s[3] = ca; s[2] = (col >> 16) & 255; s[1] = (col >> 8) & 255; s[0] = col & 255; }
    else {
        // bilinear: u and v are half a texel back; the integer part picks the first texel, the fraction weighs
        // the second (8 bits). Point sampled, or with a zero fraction, the first texel alone.
        const int fu = p.bil ? (at[0] >> 8) & 255 : 0, fv = p.bilv ? (at[1] >> 8) & 255 : 0;
        const int16_t u0 = (int16_t)(at[0] >> 16), v0 = (int16_t)(at[1] >> 16);
        const int16_t u1 = fu ? (int16_t)(u0 + 1) : u0, v1 = fv ? (int16_t)(v0 + 1) : v0;
        uint32_t c00 = texel(p, u0, v0), c10 = texel(p, u1, v0), c01 = texel(p, u0, v1), c11 = texel(p, u1, v1);
        if (p.fill) {       // a texel with alpha 0 takes its partner's colour across v, unless that one is transparent too
            auto f = [](uint32_t c, uint32_t m) { return (c >> 24) == 0 && (m >> 24) != 0 ? (m & 0xffffff) : c; };
            const uint32_t a = f(c00, c01), b = f(c10, c11), cc = f(c01, c00), d = f(c11, c10);
            c00 = a; c10 = b; c01 = cc; c11 = d;
        }
        uint32_t t = 0;
        for (int c = 0; c < 4; c++) {
            const int a = (c00 >> (8 * c)) & 255, b = (c10 >> (8 * c)) & 255, cc = (c01 >> (8 * c)) & 255, d = (c11 >> (8 * c)) & 255;
            const int h0 = a * (256 - fu) + b * fu, h1 = cc * (256 - fu) + d * fu;
            t |= (uint32_t)((h0 * (256 - fv) + h1 * fv + 32768) >> 16) << (8 * c);
        }
        int ta = p.igna ? 255 : t >> 24;
        s[3] = p.shade == 3 ? mul8(ta, ca) : ta;
        for (int c = 0; c < 3; c++)
            s[c] = p.shade ? mul8((t >> (8 * c)) & 255, (col >> (8 * c)) & 255) : (t >> (8 * c)) & 255;
    }
    if (p.ofs) for (int c = 0; c < 3; c++) s[c] = add8(s[c], (p.ofsrgb >> (8 * c)) & 255);
    uint32_t dz = px.valid ? px.z : bgDepth, dc = px.valid ? px.argb : bgArgb;
    const uint32_t z = p.zg ? zfloat(p.zexp, at[9]) : p.depth;
    if (p.fog) {        // the colour to FOG_COL_RAM by the table's value at this depth
        const int f = fogValue(z, fogDen, fogTab);
        if (f) fogPx++;
        for (int c = 0; c < 3; c++) s[c] = add8(mul8(s[c], 255 - f), mul8((fogCol >> (8 * c)) & 255, f));
        if (prb) printf("fog %d, ", f);
    }
    bool pass;
    switch (p.zmode) { case 0: pass = false; break; case 1: pass = z < dz; break; case 2: pass = z == dz; break;
                       case 3: pass = z <= dz; break; case 4: pass = z > dz; break; case 5: pass = z != dz; break;
                       case 6: pass = z >= dz; break; default: pass = true; }
    zStat[p.translucent ? 1 : 0][pass ? 1 : 0]++;
    if (prb) printf("source %08x, depth test %d against %08x: %s\n", (uint32_t)s[3] << 24 | s[2] << 16 | s[1] << 8 | s[0], p.zmode, dz, pass ? "pass" : "fail");
    if (!pass) return;
    int d[4] = { (int)(dc & 255), (int)((dc >> 8) & 255), (int)((dc >> 16) & 255), (int)(dc >> 24) };
    uint32_t out = 0;
    const bool trl = p.translucent && !preSort;     // a picture sorted by the game: a plain depth buffer
    bool faint = trl;
    bool unseen = true;     // every channel: the source's term zero, the destination's factor whole
    for (int c = 0; c < 4; c++) {
        const int bs = mul8(s[c], factor(p.src, d[c], s[3], d[3])), fd = factor(p.dst, s[c], s[3], d[3]);
        out |= (uint32_t)add8(bs, mul8(d[c], fd)) << (8 * c);
        unseen = unseen && bs == 0 && fd == 255;
        faint = faint && fd >= 128;
    }
    // A pixel that adds nothing (the source's term zero, the destination kept whole: source alpha / inverse source
    // alpha with alpha 0, an added black, ...) leaves the depth as it was (aw2d_core.sv): the chip sorts translucent
    // layers per pixel, and one that cannot be seen hides nothing behind it; here, sorted per primitive, its depth
    // kept out what came after it (NeoGeo Battle Coliseum, Knights of Valour's summon). Opaque and punch-through
    // pixels (one / zero) never are such.
    // A translucent pixel never puts the depth back (2026-12-11): the chip tests a translucent layer against the opaque
    // depth only, so one drawn with the test "always" behind an opaque surface (Victory Furlong's flash over the
    // close-up, depth 0.02 on a horse at 0.043) leaves what is nearer in front of the layers after it; here its depth
    // let the next layer (the red veil at 0.025) through the horse.
    px.valid = true; px.z = (p.nozw || unseen || faint || (trl && z < dz)) ? dz : z; px.argb = out;
}

// ---------------------------------------------------------------------------------------------- the scene
static std::vector<Prim> prims;
struct Tex { uint32_t addr; int fmt, su, sv; bool vq, twid, vqmip = false; };
static std::vector<Tex> texs;

static bool aliasTex, manyBooks;
static bool pairs;                          // -pairs: most primitives such as the walker takes two pixels a step of
static void makeTextures()
{
    for (auto& b : vram) b = (uint8_t)rnd();
    // -pairs: whole bytes of transparent, black and opaque texels
    if (pairs) for (auto& b : vram) { const int k = rndi(0, 5); if (k < 2) b = 0; else if (k == 2) b = 0xff; else if (k == 3) b |= 0xf0; }
    for (auto& e : pal) e = rnd();
    texs.clear();
    uint32_t a = 0x1000;        // in 8-byte units
    static const int fmts[] = { 0, 1, 2, 5, 6, 0, 1, 0, 2, 6, 5, 0 };
    // -books: forty textures, three in four VQ: more codebooks than the texture unit keeps
    for (int i = 0; i < (manyBooks ? 40 : 12); i++) {
        Tex t;
        t.fmt = fmts[i % 12]; t.vq = i == 5 || i == 6 || i == 11; t.twid = i != 7 && i != 8;
        if (i >= 12) { t.vq = i % 4 != 0; t.twid = true; t.fmt = t.vq ? i % 3 : fmts[i % 12]; }
        // -alias: large textures, whose own lines (and a VQ texture's codes and codebook) share cache lines
        const int big = aliasTex ? 7 : 5;
        t.su = rndi(aliasTex ? 4 : 0, big); t.sv = t.vq ? t.su : rndi(aliasTex ? 4 : 0, big);
        if (!t.twid) t.sv = std::min(t.sv, 4);
        t.vqmip = t.vq && (i % 2);        // half the VQ textures mipmapped (their codes after the smaller levels)
        t.addr = a;
        texs.push_back(t);
        a += 0x4000 + (rnd() & 0xfff);      // far enough apart, and at varying cache alignments
    }
}
static bool sortOp;
static Prim makePrim(int n)
{
    Prim p{};
    p.tri = rndi(0, 9) < 3;
    p.tex = rndi(0, 9) < 8;
    p.grad = rndi(0, 9) < 3;
    p.ofs = rndi(0, 9) < 3;
    p.usea = rndi(0, 9) < 8;
    p.igna = rndi(0, 9) < 2;
    p.nozw = rndi(0, 9) < 1;
    p.translucent = rndi(0, 9) < 7;
    static const int blends[][2] = { {4, 5}, {4, 5}, {4, 5}, {4, 1}, {1, 0}, {1, 1}, {2, 3}, {6, 7}, {0, 4}, {5, 2} };
    int b = p.translucent ? rndi(0, 9) : 4;
    p.src = blends[b][0]; p.dst = blends[b][1];
    static const int zm[] = { 6, 6, 6, 6, 6, 6, 7, 4, 3, 5 };
    p.zmode = zm[rndi(0, 9)];
    if (sortOp && !p.translucent) { p.zmode = 6; p.nozw = false; }     // -sortop: every tile's opaque entries are sorted
    static const int sh[] = { 3, 3, 3, 3, 3, 3, 1, 1, 0, 2 };
    p.shade = sh[rndi(0, 9)];
    const Tex& t = texs[rndi(0, (int)texs.size() - 1)];
    p.fmt = t.fmt; p.vq = t.vq; p.twid = t.twid; p.su = t.su; p.sv = t.sv; p.texaddr = t.addr; p.vqmip = t.vqmip;
    p.clampu = rndi(0, 3) == 0; p.clampv = rndi(0, 3) == 0; p.flipu = rndi(0, 3) == 0; p.flipv = rndi(0, 3) == 0;
    p.palsel = rndi(0, 63);
    p.bil = rndi(0, 1);
    p.bilv = p.bil || rndi(0, 3) == 0;
    p.fill = rndi(0, 3) == 0;
    // a third with v kept within a range of texel rows (240p), mostly narrow, around where v runs
    p.vcl = rndi(0, 2) == 0; p.vlo = rndi(-150, 520); p.vspan = rndi(0, 3) == 0 ? rndi(0, 2047) : rndi(0, 40);
    p.ucl = rndi(0, 2) == 0; p.ulo = rndi(-150, 520); p.uspan = rndi(0, 3) == 0 ? rndi(0, 2047) : rndi(0, 40);
    // depths from a small set, so that equal depths test the sort's stability
    float z = 0.001f + 0.0005f * rndi(0, 40);
    memcpy(&p.depth, &z, 4);
    p.ofsrgb = rnd() & 0x3f3f3f;
    p.flat = rnd();
    int w = rndi(0, 3) == 0 ? rndi(1, 300) : rndi(1, 90), h = rndi(0, 3) == 0 ? rndi(1, 200) : rndi(1, 90);
    p.x0 = rndi(0, W - 1); p.y0 = rndi(0, H - 1);
    p.x1 = std::min(W - 1, p.x0 + w - 1); p.y1 = std::min(H - 1, p.y0 + h - 1);
    for (int k = 0; k < 2; k++) {       // u, v: up to a few texels a pixel, either sign
        p.ref[k] = (int32_t)(rnd() % (600u << 16)) - (100 << 16);
        const int steep = aliasTex ? 1500000 : 150000;      // -alias: up to 23 texels a pixel
        p.ddx[k] = rndi(0, 2) == 0 ? (k == 0 ? 65536 : 0) : rndi(-steep, steep);
        p.ddy[k] = rndi(0, 2) == 0 ? (k == 1 ? 65536 : 0) : rndi(-steep, steep);
    }
    for (int k = 2; k < 6; k++) {       // colours, running past both ends now and then
        p.ref[k] = rndi(-20, 275) << 16;
        p.ddx[k] = rndi(-200000, 200000);
        p.ddy[k] = rndi(-200000, 200000);
    }
    // three edges through the bounding box: value = A * (x - x0) + B * (y - y0) + C
    int bw = p.x1 - p.x0 + 1, bh = p.y1 - p.y0 + 1;
    for (int k = 6; k < 9; k++) {
        p.ddx[k] = rndi(-4000, 4000);
        p.ddy[k] = rndi(-4000, 4000);
        p.ref[k] = rndi(-2000, 4000) - (p.ddx[k] < 0 ? p.ddx[k] * bw / 2 : 0) - (p.ddy[k] < 0 ? p.ddy[k] * bh / 2 : 0);
    }
    // half the triangles with a depth per pixel: a plane around the others' depths, now and then below zero or past
    // the largest exponent
    if (p.tri && rndi(0, 1)) {
        p.zg = true;
        p.zexp = rndi(0, 19) == 0 ? rndi(250, 254) : 120 + rndi(-3, 2);
        p.ref[9] = rndi(0, 9) == 0 ? rndi(-(1 << 26), 1 << 26) : rndi(1 << 26, 1 << 28);
        p.ddx[9] = rndi(-(1 << 20), 1 << 20);
        p.ddy[9] = rndi(-(1 << 20), 1 << 20);
        // the nearest depth (the list builder's: the corners'): the plane's largest value at the box's corners
        for (int cy : { 0, bh - 1 }) for (int cx : { 0, bw - 1 })
            p.zmax = std::max(p.zmax, zfloat(p.zexp, (int32_t)((uint32_t)p.ref[9] + (uint32_t)cx * (uint32_t)p.ddx[9] + (uint32_t)cy * (uint32_t)p.ddy[9])));
        // half of those textured in perspective: u / w and v / w planes around the depth plane's size, scaled
        if (p.tex && rndi(0, 1)) {
            p.persp = true; p.shu = rndi(0, 12); p.shv = rndi(0, 12);
            for (int k = 0; k < 2; k++) {
                p.ref[k] = rndi(-(1 << 29), 1 << 29);
                p.ddx[k] = rndi(-(1 << 21), 1 << 21);
                p.ddy[k] = rndi(-(1 << 21), 1 << 21);
            }
        }
    }
    if (pairs && rndi(0, 9) < 8) {
        // two pixels a step: translucent, flat, not filtered, source factor 1 or the alpha, destination factor 1 or
        // its inverse, at most a texel a pixel in u and in v; now and then just past one of the limits
        p.translucent = true; p.tex = rndi(0, 15) != 0; p.grad = p.ofs = p.zg = p.persp = false; p.zmax = 0;
        p.bil = p.bilv = p.fill = p.vcl = p.ucl = false;
        p.src = rndi(0, 1) ? 4 : 1; p.dst = rndi(0, 1) ? 5 : 1;
        for (int k = 0; k < 2; k++) {
            static const int edge[] = { 65536, -65536, 65535, -65535, 65537, -65537, 0, 32768 };
            p.ddx[k] = rndi(0, 2) == 0 ? edge[rndi(0, 7)] : rndi(-65536, 65536);
        }
        switch (rndi(0, 24)) {
            case 0: p.grad = true; break;
            case 1: p.ofs = true; break;
            case 2: p.bil = p.bilv = true; break;
            case 3: p.bilv = true; break;
            case 4: p.fill = true; break;
            case 5: p.vcl = true; break;
            case 6: p.ucl = true; break;
            case 7: p.dst = rndi(0, 7); break;
            case 8: p.src = rndi(0, 7); break;
            case 9: p.translucent = false; p.src = 1; p.dst = 0; break;
            default: break;
        }
    }
    // -fog: a third with fog (not a textured one with a depth plane outside perspective: the list builder makes none)
    if (fogRand) p.fog = rndi(0, 2) == 0 && !(p.zg && p.tex && !p.persp);
    (void)n;
    return p;
}

// -tiny: groups of up to 40 primitives with equal settings, a few pixels wide, on nearly the same spot (one takes over
// from the last while its pixels are on their way); -modes: every depth test, shading and blend of the pairs
static bool tiny, modes;
static void makeTiny(int nprims)
{
    static const float zs[] = { 0.0005f, 0.001f, 0.0015f, 0.002f, 0.0025f, 0.003f };
    while ((int)prims.size() < nprims) {
        pairs = true;
        Prim b = makePrim(0);
        const bool op = rndi(0, 9) == 0;
        b.tri = b.zg = b.persp = b.grad = b.ofs = b.bil = b.bilv = b.fill = b.vcl = b.ucl = false; b.tex = true; b.zmax = 0;
        b.translucent = !op; b.src = op ? 1 : rndi(0, 1) ? 4 : 1; b.dst = op ? 0 : rndi(0, 1) ? 5 : 1;
        b.zmode = op ? 7 : rndi(0, 2) ? rndi(0, 7) : 7; b.nozw = rndi(0, 3) == 0; b.shade = rndi(0, 3); b.usea = rndi(0, 1); b.igna = rndi(0, 2) == 0;
        const float z = zs[rndi(0, 5)]; memcpy(&b.depth, &z, 4);
        const int cx = 200 + rndi(0, 7) * 4 + 32 * rndi(0, 2), cy = 200 + rndi(0, 20);
        const int w = rndi(1, 7), n = rndi(1, 40), wob = rndi(0, 3);
        const uint32_t ru = b.ref[0], rv = b.ref[1];
        for (int i = 0; i < n; i++) {
            Prim p = b;
            p.x0 = cx + rndi(0, wob); p.y0 = cy + rndi(0, 1); p.x1 = p.x0 + (rndi(0, 5) ? rndi(1, w) : rndi(1, 20)) - 1; p.y1 = p.y0 + rndi(0, rndi(0, 4) ? 1 : 6);
            p.flat = rnd(); if (rndi(0, 2) == 0) p.flat |= 0xff000000; if (rndi(0, 4) == 0) p.flat &= 0x00ffffff;
            for (int k = 0; k < 2; k++) {
                p.ref[k] = (k ? rv : ru) + rndi(-300000, 300000);
                p.ddx[k] = rndi(0, 9) ? rndi(-65536, 65536) : 70000; p.ddy[k] = rndi(-90000, 90000);
            }
            if (rndi(0, 5) == 0) p.grad = true;
            if (rndi(0, 3) == 0) {
                p.tri = true;
                for (int k = 6; k < 9; k++) { p.ddx[k] = rndi(-400, 400); p.ddy[k] = rndi(-400, 400); p.ref[k] = rndi(-300, 1600); }
            }
            prims.push_back(p);
        }
    }
}

// record -> list memory; returns {address, beats}
static std::pair<uint32_t, int> writeRecord(const Prim& p)
{
    uint32_t addr = (uint32_t)lm.size();
    uint64_t c = 0;
    c |= (uint64_t)p.tri | (uint64_t)p.tex << 1 | (uint64_t)p.grad << 2 | (uint64_t)p.ofs << 3 | (uint64_t)p.usea << 4
       | (uint64_t)p.igna << 5 | (uint64_t)p.src << 6 | (uint64_t)p.dst << 9 | (uint64_t)p.nozw << 12
       | (uint64_t)p.zmode << 13 | (uint64_t)p.shade << 16 | (uint64_t)p.fog << 18;
    c |= (uint64_t)p.fmt << 32 | (uint64_t)p.vq << 35 | (uint64_t)p.twid << 36 | (uint64_t)p.su << 37
       | (uint64_t)p.sv << 40 | (uint64_t)p.clampu << 43 | (uint64_t)p.clampv << 44 | (uint64_t)p.flipu << 45
       | (uint64_t)p.flipv << 46 | (uint64_t)p.palsel << 47 | (uint64_t)p.bil << 53
       | (uint64_t)p.bilv << 54 | (uint64_t)p.fill << 55 | (uint64_t)p.vqmip << 56 | (uint64_t)p.zg << 57
       | (uint64_t)p.persp << 58 | (uint64_t)p.vcl << 59 | (uint64_t)p.translucent << 60 | (uint64_t)p.ucl << 61;
    lm.push_back(c);
    // the v range's bits are noise when it is not used (the core must not care)
    lm.push_back((uint64_t)p.texaddr | (uint64_t)(p.vcl ? p.vspan : rnd() & 2047) << 21 | (uint64_t)(p.zg ? p.zmax : p.depth) << 32);
    lm.push_back((uint64_t)p.x0 | (uint64_t)p.x1 << 10 | (uint64_t)p.y0 << 20 | (uint64_t)p.y1 << 29 | (uint64_t)p.ofsrgb << 38);
    lm.push_back(p.flat | (uint64_t)p.zexp << 32 | (uint64_t)p.shu << 40 | (uint64_t)p.shv << 46 | (uint64_t)((p.vcl ? p.vlo : (int)rnd()) & 0xfff) << 52);
    auto attr = [&](int k) {
        lm.push_back((uint32_t)p.ref[k] | ((uint64_t)(p.ddx[k] & 0x3ffffff) << 32) | (k == 9 ? (uint64_t)p.zsat << 58 | (uint64_t)(rnd() & 31) << 59 : (uint64_t)(rnd() & 63) << 58));
        // (u's: the column range at [48:37] [36:26] with ucl, the rest noise)
        if (k == 0 && p.ucl)
            lm.push_back((uint64_t)(p.ddy[k] & 0x3ffffff) | (uint64_t)(p.ulo & 0xfff) << 37 | (uint64_t)p.uspan << 26
                         | (uint64_t)(rnd() & 0x7fff) << 49);
        else lm.push_back((uint64_t)(p.ddy[k] & 0x3ffffff) | ((uint64_t)rnd() << 26));
    };
    if (p.tex) { attr(0); attr(1); }
    if (p.grad) for (int k = 2; k < 6; k++) attr(k);
    if (p.tri) for (int k = 6; k < 9; k++) attr(k);
    if (p.zg) attr(9);
    return { addr, (int)(lm.size() - addr) };
}

static uint32_t hdrBase;
static bool p240;
static bool smallCull;                      // -smallcull: the list builder's model also does the cull modes' small test
static float cullVal;                       // FPU_CULL_VAL from the dump's registers
static bool listsFromFile;                  // lm came from a file (-lists): the model reads the primitives out of it
static std::vector<int> recPrim;        // record address -> primitive
static int maxEntries, droppedEntries, tileInstances, mostEntries;
static uint64_t walkPx, coverPx, recBeats;  // per field: pixels walked, pixels inside their primitive, record beats
static uint64_t coverOp, coverTr;          // per field: inside pixels of opaque and translucent primitives
static std::vector<uint32_t> vqSeq;         // per field: the VQ texture of each tile entry that has one, in drawing order

// how often a codebook would be loaded if the last n used were kept (lru) or the last n loaded (fifo)
static int codebookLoads(int n, bool lru)
{
    std::vector<uint32_t> slot;
    int loads = 0;
    for (uint32_t a : vqSeq) {
        auto it = std::find(slot.begin(), slot.end(), a);
        if (it != slot.end()) {
            if (lru) { slot.erase(it); slot.push_back(a); }
            continue;
        }
        loads++;
        if ((int)slot.size() == n) slot.erase(slot.begin());
        slot.push_back(a);
    }
    return loads;
}
static void buildLists()
{
    lm.assign(16, 0);
    std::vector<std::pair<uint32_t, int>> rec;
    for (auto& p : prims) rec.push_back(writeRecord(p));
    recPrim.assign(lm.size(), -1);
    for (size_t i = 0; i < prims.size(); i++) recPrim[rec[i].first] = (int)i;
    maxEntries = droppedEntries = tileInstances = 0;
    std::vector<std::vector<uint64_t>> op(TW * TH), tr(TW * TH);
    for (size_t i = 0; i < prims.size(); i++) {
        const Prim& p = prims[i];
        for (int ty = p.y0 >> 5; ty <= p.y1 >> 5; ty++)
            for (int tx = p.x0 >> 5; tx <= p.x1 >> 5; tx++) {
                const bool ord = !p.translucent && !((p.zmode == 4 || p.zmode == 6) && !p.nozw);
                uint64_t e = (!p.translucent && p.zg ? (p.zsat ? 0x7f7fffffu : p.zmax) : p.depth) | (uint64_t)rec[i].first << 32 | (uint64_t)rec[i].second << 56 | (uint64_t)ord << 61;
                (p.translucent ? tr : op)[ty * TW + tx].push_back(e);
            }
    }
    std::vector<uint64_t> hdr(TW * TH);
    for (int t = 0; t < TW * TH; t++) {
        // a tile's block holds 1536 entries and the core takes at most 1535
        maxEntries = std::max(maxEntries, (int)(op[t].size() + tr[t].size()));
        while (op[t].size() + tr[t].size() > 1535) {
            droppedEntries++;
            if (!tr[t].empty()) tr[t].pop_back(); else op[t].pop_back();
        }
        tileInstances += (int)(op[t].size() + tr[t].size());
        const size_t block = lm.size();
        hdr[t] = (uint64_t)op[t].size() | (uint64_t)tr[t].size() << 16 | (uint64_t)block << 32;
        lm.resize(block + 1536);
        for (size_t i = 0; i < 1536; i++) lm[block + i] = (uint64_t)rnd() << 32 | rnd();   // unused places hold anything
        for (size_t i = 0; i < op[t].size(); i++) lm[block + i] = op[t][i];
        for (size_t i = 0; i < tr[t].size(); i++) lm[block + 1535 - i] = tr[t][i];
    }
    hdrBase = (uint32_t)lm.size();
    for (auto h : hdr) lm.push_back(h);
}

// the model's picture of one field, from the lists as the core reads them
static void renderModel(int field, std::vector<uint32_t>& img)
{
    img.assign(W * H, 0xdeadbeef);
    walkPx = coverPx = recBeats = coverOp = coverTr = 0;
    memset(zStat, 0, sizeof zStat);
    vqSeq.clear();
    for (int t = 0; t < TW * TH; t++) {
        uint64_t h = lm[hdrBase + t];
        int nop = h & 2047, ntr = (h >> 16) & 2047;
        uint32_t ptr = (uint32_t)(h >> 32) & 0xffffff;
        std::vector<uint64_t> ents(lm.begin() + ptr, lm.begin() + ptr + nop);
        for (int i = 0; i < ntr; i++) ents.push_back(lm[ptr + 1535 - i]);
        if (!preSort) std::stable_sort(ents.begin() + nop, ents.end(), [](uint64_t a, uint64_t b) { return (uint32_t)a < (uint32_t)b; });
        Px tile[32][32];
        memset(tile, 0, sizeof(tile));
        int tx0 = (t % TW) * 32, ty0 = (t / TW) * 32;
        for (uint64_t e : ents) {
            uint32_t ra = (uint32_t)(e >> 32) & 0xffffff;
            if (listsFromFile && ra < recPrim.size() && recPrim[ra] < 0 && ra + ((e >> 56) & 31) <= lm.size()) {
                recPrim[ra] = (int)prims.size();        // the record as the list builder's RTL wrote it
                prims.push_back(unpackRecord(&lm[ra]));
            }
            if (ra >= recPrim.size() || recPrim[ra] < 0) { fprintf(stderr, "model: record not found\n"); exit(2); }
            const Prim *p = &prims[recPrim[ra]];
            recBeats += (e >> 56) & 31;
            if (p->tex && p->vq) vqSeq.push_back(p->texaddr);
            for (int y = std::max(p->y0, ty0); y <= std::min(p->y1, ty0 + 31); y++) {
                if ((y & 1) != field) continue;
                for (int x = std::max(p->x0, tx0); x <= std::min(p->x1, tx0 + 31); x++) {
                    walkPx++;
                    if (!p->tri) { coverPx++; (p->translucent ? coverTr : coverOp)++; }
                    else {
                        bool in = true;
                        for (int k = 6; k < 9; k++)
                            if ((int32_t)((uint32_t)p->ref[k] + (uint32_t)(x - p->x0) * (uint32_t)p->ddx[k] + (uint32_t)(y - p->y0) * (uint32_t)p->ddy[k]) < 0) in = false;
                        coverPx += in; if (in) (p->translucent ? coverTr : coverOp)++;
                    }
                    drawPixel(*p, x, y, tile[y - ty0][x - tx0]);
                    if (x == probeX && y == probeY) {
                        const Px& q = tile[y - ty0][x - tx0];
                        const int32_t u = p->ref[0] + (x - p->x0) * p->ddx[0] + (y - p->y0) * p->ddy[0];
                        const int32_t v = p->ref[1] + (x - p->x0) * p->ddx[1] + (y - p->y0) * p->ddy[1];
                        printf("probe (%d,%d): %s%s%s depth %08x test %d%s, colour %08x%s offset %06x%s, shade %d, blend %d/%d, "
                               "use alpha %d, ignore texture alpha %d, format %d%s size %dx%d at %06x, texel (%d,%d) %08x -> pixel %08x\n",
                               x, y, p->tri ? "triangle" : "rectangle", p->translucent ? " translucent" : "", p->tex ? " textured" : "",
                               p->depth, p->zmode, p->nozw ? " no write" : "", p->flat, p->grad ? " (gradient)" : "", p->ofsrgb,
                               p->ofs ? " (used)" : "", p->shade, p->src, p->dst, p->usea, p->igna, p->fmt, p->vq ? " vq" : "",
                               8 << p->su, 8 << p->sv, p->texaddr * 8, u >> 16, v >> 16,
                               p->tex ? texel(*p, u >> 16, v >> 16) : 0, q.valid ? q.argb : 0);
                    }
                }
            }
        }
        for (int y = 0; y < 32; y++) if ((y & 1) == field)
            for (int x = 0; x < 32; x++)
                img[(ty0 + y) * W + tx0 + x] = (tile[y][x].valid ? tile[y][x].argb : bgArgb);
    }
}

// ---------------------------------------------------------------------------------------------- a game's frame
// A frame dump of the profiler (../work/awprof/tool, AWPROF_DUMP_AT) turned into primitives: what the list builder will
// have to do. A four-vertex strip that is a screen-aligned rectangle with an affine texture and affine colours
// becomes one rectangle; everything else becomes triangles. Every primitive takes the depth of its first vertex.
struct DStrip { uint32_t pcw, isp, tsp, tcw, tileclip, first, count; };
struct DVert { float x, y, z; uint8_t col[4], spc[4]; float u, v; };
static int nRect, nTri, nNotFlat, nUnsupTex, nSkipped, nClampedStep;
static std::vector<uint32_t> taStream;      // the frame's polygon stream as the game sent it (AWD2 dumps)
static uint32_t bgPlaneArgb, bgPlaneDepth;  // the background plane: the profiler's first opaque strip
static bool bgPlaneOdd;                     // it is textured or shaded: one colour will not do
static bool listsReady;                     // lm already holds the lists

static int32_t fix16(double v) { double r = floor(v * 65536.0 + 0.5); return (int32_t)std::max(-2147483648.0, std::min(2147483647.0, r)); }
static int32_t step26(double v)
{
    double r = floor(v * 65536.0 + 0.5);
    if (r > 33554431.0 || r < -33554432.0) { nClampedStep++; r = r > 0 ? 33554431.0 : -33554432.0; }
    return (int32_t)r;
}
// first and last pixel whose centre is in [lo, hi)
static void span(float lo, float hi, int limit, int& a, int& b)
{
    a = std::max(0, (int)ceil((double)lo - 0.5));
    b = std::min(limit, (int)ceil((double)hi - 0.5) - 1);
}

static void addPrim(const DStrip& s, const DVert *v, bool rect, int list)
{
    Prim p{};
    const uint32_t pcw = s.pcw, isp = s.isp, tsp = s.tsp, tcw = s.tcw;
    const bool gouraud = (pcw >> 1) & 1;
    p.tri = !rect;
    p.translucent = list == 2;
    p.tex = (pcw >> 3) & 1;
    p.ofs = (pcw >> 2) & 1;
    p.zmode = isp >> 29;
    p.nozw = (isp >> 26) & 1;
    p.src = list == 2 ? tsp >> 29 : 1;
    p.dst = list == 2 ? (tsp >> 26) & 7 : 0;
    p.usea = (tsp >> 20) & 1;
    p.igna = (tsp >> 19) & 1;
    p.flipu = (tsp >> 18) & 1; p.flipv = (tsp >> 17) & 1;
    p.clampu = (tsp >> 16) & 1; p.clampv = (tsp >> 15) & 1;
    p.shade = (tsp >> 6) & 3;
    p.fog = ((tsp >> 22) & 3) == 0;
    p.su = (tsp >> 3) & 7; p.sv = tsp & 7;
    p.fmt = (tcw >> 27) & 7;
    p.vq = (tcw >> 30) & 1;
    const bool pal = p.fmt == 5 || p.fmt == 6, mip = tcw >> 31;
    p.twid = pal || mip || !((tcw >> 26) & 1);
    p.palsel = (tcw >> 21) & 63;
    p.texaddr = tcw & 0x1fffff;
    p.bil = p.tex && ((tsp >> 13) & 3) != 0;
    p.bilv = p.bil;
    p.vqmip = mip && p.vq;
    if (mip) p.sv = p.su;                           // mipmapped textures are square
    if (p.tex && (p.fmt == 3 || p.fmt == 4 || p.fmt == 7 || (mip && !p.vq && p.fmt == 5) || (!p.twid && ((tcw >> 25) & 1)))) nUnsupTex++;
    if (p.tex && mip && !p.vq && p.fmt != 5) {      // the largest level follows the smaller ones
        static const uint32_t mipPoint[11] = { 3, 4, 8, 0x18, 0x58, 0x158, 0x558, 0x1558, 0x5558, 0x15558, 0x55558 };
        p.texaddr += mipPoint[p.su + 3] * (pal ? 1 : 2) / 8;
    }
    memcpy(&p.depth, &v[0].z, 4);
    if (!(v[0].z > 0)) p.depth = 0;
    if (v[1].z != v[0].z || v[2].z != v[0].z) nNotFlat++;

    float xl = v[0].x, xh = v[0].x, yl = v[0].y, yh = v[0].y;
    const int nv = rect ? 4 : 3;
    for (int i = 1; i < nv; i++) {
        xl = std::min(xl, v[i].x); xh = std::max(xh, v[i].x);
        yl = std::min(yl, v[i].y); yh = std::max(yh, v[i].y);
    }
    span(xl, xh, W - 1, p.x0, p.x1);
    span(yl, yh, H - 1, p.y0, p.y1);
    if (p.x0 > p.x1 || p.y0 > p.y1) { nSkipped++; return; }
    const double cx = p.x0 + 0.5, cy = p.y0 + 0.5;      // the first pixel's centre
    const double det = ((double)v[1].x - v[0].x) * ((double)v[2].y - v[0].y) - ((double)v[2].x - v[0].x) * ((double)v[1].y - v[0].y);
    if (det == 0) { nSkipped++; return; }
    auto plane = [&](int k, double a0, double a1, double a2, double bias) {
        const double ddx = ((a1 - a0) * ((double)v[2].y - v[0].y) - (a2 - a0) * ((double)v[1].y - v[0].y)) / det;
        const double ddy = ((a2 - a0) * ((double)v[1].x - v[0].x) - (a1 - a0) * ((double)v[2].x - v[0].x)) / det;
        p.ref[k] = fix16(a0 + (cx - v[0].x) * ddx + (cy - v[0].y) * ddy + bias);
        p.ddx[k] = step26(ddx); p.ddy[k] = step26(ddy);
    };
    if (p.tex && p.tri && (s.pcw >> 29) != 5 && !(v[1].z == v[0].z && v[2].z == v[0].z)) {
        // perspective, as the list builder makes it: planes of u and v times the depth (on the depth plane's scale),
        // scaled below 2^24; the core divides per pixel and takes half a texel off where it filters
        const double tw = 8 << p.su, th = 8 << p.sv;
        auto ze = [](float z) { uint32_t b; memcpy(&b, &z, 4); return (b >> 31) ? 0 : (int)((b >> 23) & 255); };
        const int E = std::max(ze(v[0].z), std::max(ze(v[1].z), ze(v[2].z)));
        double zf[3], U[3], V[3], mu = 0, mv = 0;
        for (int i = 0; i < 3; i++) {
            zf[i] = v[i].z > 0 ? ldexp((double)v[i].z, 150 - E) : 0.0;
            U[i] = v[i].u * tw * 4096.0 * zf[i]; V[i] = v[i].v * th * 4096.0 * zf[i];
            mu = std::max(mu, fabs(U[i])); mv = std::max(mv, fabs(V[i]));
        }
        p.persp = true; p.shu = 0; p.shv = 0;
        while (ldexp(mu, -p.shu) >= 16777216.0) p.shu++;
        while (ldexp(mv, -p.shv) >= 16777216.0) p.shv++;
        plane(0, ldexp(U[0], -p.shu) / 4096.0, ldexp(U[1], -p.shu) / 4096.0, ldexp(U[2], -p.shu) / 4096.0, 0);
        plane(1, ldexp(V[0], -p.shv) / 4096.0, ldexp(V[1], -p.shv) / 4096.0, ldexp(V[2], -p.shv) / 4096.0, 0);
    } else if (p.tex) {
        const double tw = 8 << p.su, th = 8 << p.sv;
        plane(0, v[0].u * tw, v[1].u * tw, v[2].u * tw, p.bil ? -0.5 : 0);     // bilinear: half a texel back
        plane(1, v[0].v * th, v[1].v * th, v[2].v * th, p.bilv ? -0.5 : 0);
    }
    const DVert& last = v[nv - 1];                      // without Gouraud shading the last vertex gives the colour
    bool same = true;
    for (int i = 1; i < nv; i++) if (memcmp(v[i].col, v[0].col, 4)) same = false;
    p.grad = gouraud && !same;
    const uint8_t *fc = gouraud ? v[0].col : last.col;
    p.flat = (uint32_t)fc[3] << 24 | fc[0] << 16 | fc[1] << 8 | fc[2];
    if (p.grad) {
        static const int chan[4] = { 3, 0, 1, 2 };      // a r g b
        for (int k = 0; k < 4; k++) plane(2 + k, v[0].col[chan[k]], v[1].col[chan[k]], v[2].col[chan[k]], 0.5);
    }
    const uint8_t *oc = gouraud ? v[0].spc : last.spc;
    p.ofsrgb = (uint32_t)oc[0] << 16 | oc[1] << 8 | oc[2];
    if (p.tri) {
        for (int k = 0; k < 3; k++) {
            const DVert& a = v[k], &b = v[(k + 1) % 3];
            // positive on the triangle's side of the edge a -> b; 8 fraction bits
            double A = ((double)a.y - b.y), B = ((double)b.x - a.x);
            double C = -(A * a.x + B * a.y);
            if (det < 0) { A = -A; B = -B; C = -C; }
            const bool topLeft = A > 0 || (A == 0 && B > 0);
            p.ddx[6 + k] = (int32_t)floor(A * 256.0 + 0.5);
            p.ddy[6 + k] = (int32_t)floor(B * 256.0 + 0.5);
            p.ref[6 + k] = (int32_t)floor((A * cx + B * cy + C) * 256.0) - (topLeft ? 0 : 1);
        }
        // a polygon triangle whose corners' depths differ: a depth plane, on the scale of the largest depth's exponent
        // (the plane holds 16 times the depth's 24-bit mantissa on that scale), as the list builder makes it
        if ((s.pcw >> 29) != 5 && !(v[1].z == v[0].z && v[2].z == v[0].z)) {
            auto ze = [](float z) { uint32_t b; memcpy(&b, &z, 4); return (b >> 31) ? 0 : (int)((b >> 23) & 255); };
            const int E = std::max(ze(v[0].z), std::max(ze(v[1].z), ze(v[2].z)));
            const double sc = ldexp(1.0, 150 - E) / 4096.0;
            auto zv = [&](float z) { return z > 0 ? z * sc : 0.0; };
            p.zg = true; p.zexp = E;
            for (int k = 0; k < 3; k++) if (v[k].z > 0) { uint32_t b; memcpy(&b, &v[k].z, 4); p.zmax = std::max(p.zmax, b); }
            const int nc = nClampedStep;
            plane(9, zv(v[0].z), zv(v[1].z), zv(v[2].z), 0);
            p.zsat = nClampedStep != nc;    // its steps saturated: the plane is not the corners'
        }
        nTri++;
    } else nRect++;
    prims.push_back(p);
}

static bool isRect(const DVert *q, bool tex, bool gouraud)
{
    auto same = [](float a, float b, float eps) { return fabsf(a - b) <= eps; };
    float xl = q[0].x, xh = q[0].x, yl = q[0].y, yh = q[0].y;
    for (int i = 1; i < 4; i++) {
        xl = std::min(xl, q[i].x); xh = std::max(xh, q[i].x);
        yl = std::min(yl, q[i].y); yh = std::max(yh, q[i].y);
        if (q[i].z != q[0].z) return false;
    }
    if (!(xh - xl > 0.01f && yh - yl > 0.01f)) return false;
    int corners = 0;
    for (int i = 0; i < 4; i++) {
        const bool onX = same(q[i].x, xl, 0.01f) || same(q[i].x, xh, 0.01f);
        const bool onY = same(q[i].y, yl, 0.01f) || same(q[i].y, yh, 0.01f);
        if (!onX || !onY) return false;
        corners |= 1 << ((same(q[i].x, xh, 0.01f) ? 1 : 0) | (same(q[i].y, yh, 0.01f) ? 2 : 0));
    }
    if (corners != 15) return false;
    // the fourth vertex must continue the plane of the first three
    if (tex && (!same(q[3].u, q[1].u + q[2].u - q[0].u, 1e-5f) || !same(q[3].v, q[1].v + q[2].v - q[0].v, 1e-5f))) return false;
    for (int c = 0; c < 4; c++) {
        if (gouraud && abs((int)q[3].col[c] - ((int)q[1].col[c] + q[2].col[c] - q[0].col[c])) > 1) return false;
        if (!gouraud && q[2].col[c] != q[3].col[c]) return false;
    }
    return true;
}

static bool loadDump(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return false; }
    uint32_t head[11];
    if (fread(head, 4, 11, f) != 11 || (head[0] != 0x31445741 && head[0] != 0x32445741)) { fprintf(stderr, "%s: not a frame dump\n", path); return false; }
    if (fread(pal, 4, 1024, f) != 1024) return false;
    palCtrl = head[4] & 3;
    const uint32_t nl[3] = { head[6], head[7], head[8] };
    std::vector<DStrip> strips(nl[0] + nl[1] + nl[2]);
    std::vector<DVert> verts(head[9]);
    if (fread(strips.data(), sizeof(DStrip), strips.size(), f) != strips.size()) return false;
    if (fread(verts.data(), sizeof(DVert), verts.size(), f) != verts.size()) return false;
    std::fill(vram.begin(), vram.end(), 0);
    if (fread(vram.data(), 1, std::min<size_t>(head[10], vram.size()), f) == 0) return false;
    taStream.clear();
    fogCol = fogDen = 0; memset(fogTab, 0, sizeof(fogTab));
    uint32_t n;
    std::vector<uint8_t> regs;
    if (head[0] == 0x32445741 && fread(&n, 4, 1, f) == 1 && (regs.resize(n), fread(regs.data(), 1, n, f) == n) &&
        fread(&n, 4, 1, f) == 1) {
        if (regs.size() >= 0x7c) memcpy(&cullVal, &regs[0x78], 4);      // FPU_CULL_VAL
        if (regs.size() >= 0x9c) {
            // Who sorts the translucent polygons (Flycast's getRegionSettings): ISP_FEED_CFG bit 0 with the short region
            // entries, else bit 29 of the region array's first entry that has a list (the first may be a dummy)
            auto reg = [&](uint32_t a) { uint32_t v; memcpy(&v, &regs[a], 4); return v; };
            auto rd32 = [&](uint32_t a) { uint32_t o = ((a & 0x3ffffc) << 1) | ((a >> 22) & 1) << 2, v; memcpy(&v, &vram[o], 4); return v; };
            if (!((reg(0x7c) >> 21) & 1)) preSort = reg(0x98) & 1;
            else {
                uint32_t a = reg(0x2c) & 0x7ffffc; bool empty = true;
                for (int i = 1; i <= 5; i++) if (!(rd32(a + 4 * i) & 0x80000000u)) empty = false;
                preSort = (rd32(empty ? a + 24 : a) >> 29) & 1;
            }
        }
        if (const char *e = getenv("AW_PRESORT")) preSort = atoi(e) != 0;
        if (regs.size() >= 0x400) {     // the fog's: FOG_COL_RAM, FOG_DENSITY, FOG_TABLE
            auto reg = [&](uint32_t a) { uint32_t v; memcpy(&v, &regs[a], 4); return v; };
            fogCol = reg(0xb0) & 0xffffff; fogDen = reg(0xb8) & 0xffff;
            for (int i = 0; i < 128; i++) fogTab[i] = reg(0x200 + 4 * i) & 0xffff;
        }
        taStream.resize(n / 4);
        if (fread(taStream.data(), 4, taStream.size(), f) != taStream.size()) return false;
    }
    fclose(f);
    if (nl[0] > 0 && strips[0].first + strips[0].count <= verts.size() && strips[0].count >= 3) {
        const DVert *b = &verts[strips[0].first];
        bgPlaneArgb = (uint32_t)b[0].col[3] << 24 | b[0].col[0] << 16 | b[0].col[1] << 8 | b[0].col[2];
        if (!((strips[0].tsp >> 20) & 1)) bgPlaneArgb |= 0xff000000u;   // its TSP's "use alpha" off: alpha 1.0, as holly_pvr.sv
        memcpy(&bgPlaneDepth, &b[0].z, 4);
        if (!(b[0].z > 0)) bgPlaneDepth = 0;
        bgPlaneOdd = (strips[0].pcw >> 3) & 1;
        for (uint32_t i = 1; i < strips[0].count; i++) if (memcmp(b[i].col, b[0].col, 4)) bgPlaneOdd = true;
    }
    prims.clear();
    nRect = nTri = nNotFlat = nUnsupTex = nSkipped = nClampedStep = 0;
    size_t si = 0;
    for (int list = 0; list < 3; list++)
        for (uint32_t n = 0; n < nl[list]; n++, si++) {
            const DStrip& s = strips[si];
            if (s.count < 3 || s.first + s.count > verts.size()) continue;
            const DVert *v = &verts[s.first];
            bool finite = true;
            for (uint32_t i = 0; i < s.count; i++)
                if (!std::isfinite(v[i].x) || !std::isfinite(v[i].y) || fabsf(v[i].x) > 1e6f || fabsf(v[i].y) > 1e6f) finite = false;
            if (!finite) { nSkipped++; continue; }
            if (s.count == 4 && isRect(v, (s.pcw >> 3) & 1, (s.pcw >> 1) & 1)) addPrim(s, v, true, list);
            else for (uint32_t i = 0; i + 2 < s.count; i++) {
                // a strip's odd triangles are wound the other way; the edges take their sign from the area
                DVert t[3] = { v[i], v[i + 1], v[i + 2] };
                addPrim(s, t, false, list);
            }
        }
    return true;
}

// the lists from the frame's polygon stream, as the list builder makes them
static LbModel lbm;
static bool buildFromStream()
{
    if (taStream.empty()) { fprintf(stderr, "the dump holds no polygon stream\n"); return false; }
    lbm.reset();
    lbm.p240 = p240;
    lbm.smallCull = smallCull; lbm.cullVal = cullVal;
    for (uint32_t w : taStream) lbm.word(w);
    lbm.finish();
    lm = lbm.lm;
    hdrBase = lbm.hdrBase;
    prims = lbm.prims;
    recPrim.assign(lm.size(), -1);
    for (size_t i = 0; i < prims.size(); i++) recPrim[lbm.primAddr[i]] = (int)i;
    nRect = lbm.nRect; nTri = lbm.nTri; nNotFlat = lbm.nNotFlat; nUnsupTex = lbm.nUnsupTex; nClampedStep = lbm.nClamped;
    nSkipped = lbm.nDegenerate + lbm.nEmpty + lbm.nBad + lbm.nBig + lbm.nUnsup;
    if (smallCull) printf("small test: %d triangles below FPU_CULL_VAL %g left out\n", lbm.nSmall, cullVal);
    tileInstances = lbm.nEntries; maxEntries = lbm.maxEntries; droppedEntries = lbm.nDropped;
    bgArgb = bgPlaneArgb; bgDepth = bgPlaneDepth;
    listsReady = true;
    printf("stream: %d parameters, %d vertices; left out: %d degenerate, %d outside the screen, %d within 2 x 2 pixels "
           "covering none, %d with a coordinate out of range, %d large triangles, %d vertices of formats not read, %d with "
           "no room for their records; %d tile entries user clipped%s\n",
           lbm.nParams, lbm.nVerts, lbm.nDegenerate, lbm.nEmpty, lbm.nSubpix, lbm.nBad, lbm.nBig, lbm.nUnsup, lbm.nRecFull,
           lbm.nUclip, bgPlaneOdd ? "; the background plane is not one colour" : "");
    printf("textures the core lacks: YUV %d, bump %d, format 7 %d, mipmapped VQ %d, mipmapped 4-bit palette %d, stride %d; "
           "polygons not read: two volumes %d; vertices with float colours (read) %d\n", lbm.nTexWhy[0], lbm.nTexWhy[1],
           lbm.nTexWhy[2], lbm.nTexWhy[3], lbm.nTexWhy[4], lbm.nTexWhy[5], lbm.nPolyWhy[1], lbm.cFloat);
    printf("out of range by cause: a coordinate beyond 2^23 %d, every corner far %d, a sprite with a far corner %d\n",
           lbm.nBadCoord, lbm.nBadAllFar, lbm.nBadSprite);
    printf("vertices out of range, by distance (pixels, up to 2^k):"); for (int k = 12; k < 32; k++) if (lbm.farHist[k]) printf(" 2^%d %d", k, lbm.farHist[k]); printf("\n");
    printf("triangles with their edges scaled down (a corner beyond about 1024 pixels): %d\n", lbm.nScaled);
    { int mx = 0, o1 = 0, o2 = 0, o3 = 0; for (int t = 0; t < 300; t++) { mx = std::max(mx, lbm.want[t]); o1 += lbm.want[t] > 127; o2 += lbm.want[t] > 255; o3 += lbm.want[t] > 511; }
      printf("entries a tile wanted: most %d, tiles over 127 %d, over 255 %d, over 511 %d\n", mx, o1, o2, o3); }
    return true;
}

// the lists as the list builder's RTL wrote them (tb_lb -lmout)
static bool loadLists(const char *path)
{
    FILE *f = fopen(path, "rb");
    uint32_t head[3];
    if (!f || fread(head, 4, 3, f) != 3 || head[0] != 0x314c5741) { fprintf(stderr, "%s: not a list memory\n", path); return false; }
    lm.assign(head[2], 0);
    const bool ok = fread(lm.data(), 8, lm.size(), f) == lm.size();
    fclose(f);
    hdrBase = head[1];
    prims.clear();
    recPrim.assign(lm.size(), -1);
    nRect = nTri = nNotFlat = nUnsupTex = nClampedStep = nSkipped = 0;
    tileInstances = maxEntries = droppedEntries = 0;
    for (int t = 0; t < TW * TH && hdrBase + t < lm.size(); t++) {
        const int n = (int)(lm[hdrBase + t] & 2047) + (int)((lm[hdrBase + t] >> 16) & 2047);
        tileInstances += n; maxEntries = std::max(maxEntries, n);
    }
    bgArgb = bgPlaneArgb; bgDepth = bgPlaneDepth;
    listsReady = listsFromFile = true;
    return ok;
}

// ---------------------------------------------------------------------------------------------- the bench
static Vaw2d_core *top;
static uint64_t cycles;
static std::vector<uint32_t> rtlImg;
struct LmReq { uint32_t at; int wait, left; };
static std::deque<LmReq> lmq;       // list memory reads asked for: answered in order, up to 8 on their way (as the
                                    // board's DDR3 arbiter, aw2d_ddrarb.sv, takes them)
struct TxReq { uint32_t at; int wait, left; };
static std::deque<TxReq> txq;       // texture lines asked for: the memory answers them in order
static uint64_t txFills, txBooks;    // requests to the texture memory; codebooks among them
static int busyPct;
static int lmLat = -1, txLat = -1;      // clocks to the first beat; -1: a few, at random
// where the clocks go: per sequencer state, and what holds the walker or the back of the texture unit
static uint64_t prof[16], profWalkHeld, profBack, profBook;
static uint64_t cvHold[4][4], cvViol, cvCombo[2048][2], cvPairs, cvStall;
static uint64_t laneClash;      // clocks a pixel spent in B2 with its lines there but a lane needed at two words
static const char *stName[16] = { "idle", "next tile", "entry", "settle", "walk", "drain", "tile end", "last", "swap",
    "", "", "", "", "", "", "" };

// AW_ROWT=1 with -dump: when the first field's pixels of each tile row left the core, against the beam (480i: a
// field's line is 5,148 clocks at 81 MHz, the first one shown about 22 lines after the blank's start, 16 lines a tile row)
static bool rowT; static uint64_t rowT0, rowLast[2][15], rowFirst[2][15];
static void tick()
{
    // memories: answer a request some clocks later, then a beat a clock (with pauses when busyPct is set)
    top->lm_ack = 0; top->lm_valid = 0; top->tx_ack = 0; top->tx_valid = 0;
    if (!lmq.empty() && lmq.front().wait == 0 && (int)(rnd() % 100) >= busyPct) {
        LmReq& r = lmq.front();
        top->lm_valid = 1; top->lm_data = r.at < lm.size() ? lm[r.at] : 0; r.at++;
        if (--r.left == 0) lmq.pop_front();
    }
    for (auto& r : lmq) if (r.wait > 0) r.wait--;
    if (top->lm_req && lmq.size() < 8) {
        top->lm_ack = 1;
        lmq.push_back({ (uint32_t)top->lm_addr, lmLat >= 0 ? lmLat : rndi(2, 6), (int)top->lm_len });
    }
    // texture lines: requests overlap; each one's first beat comes txLat clocks after it at the earliest
    for (auto& r : txq) if (r.wait > 0) r.wait--;
    if (!txq.empty() && txq.front().wait == 0 && (int)(rnd() % 100) >= busyPct) {
        TxReq& r = txq.front();
        uint64_t d = 0;
        for (int i = 7; i >= 0; i--) d = d << 8 | vram[(r.at + i) & 0x7fffff];
        top->tx_valid = 1; top->tx_data = d; r.at += 8;
        if (--r.left == 0) txq.pop_front();
    }
    if (top->tx_req && txq.size() < 8 && (int)(rnd() % 100) >= busyPct) {
        top->tx_ack = 1; txFills++;
        txq.push_back({ (uint32_t)top->tx_addr * 8, txLat >= 0 ? txLat : rndi(3, 8), (int)top->tx_beats });
        if (top->tx_beats > 4) txBooks++;
    }
    top->fb_ready = (int)(rnd() % 100) >= busyPct / 2;     // the frame buffer's writer, sometimes full
    top->clk = 0; top->eval();
    {
        const auto *r = top->rootp;
        const int st = r->aw2d_core__DOT__st;
        prof[st & 15]++;
        if (st == 4 && !r->aw2d_core__DOT__fen) profWalkHeld++;      // (S_WALK)
        if (r->aw2d_core__DOT__u_tex__DOT__a_miss) profBack++;
        if (r->aw2d_core__DOT__cb_need && !r->aw2d_core__DOT__cb_ready) profBook++;
        if (r->aw2d_core__DOT__u_tex__DOT__v2 && r->aw2d_core__DOT__u_tex__DOT__t2 && r->aw2d_core__DOT__u_tex__DOT__ben &&
            r->aw2d_core__DOT__u_tex__DOT__clash) laneClash++;
    }
    {
        const auto *r = top->rootp;
#define S(n) r->aw2d_core__DOT__##n
        auto kind = [](int a, int p) { return p ? 2 : a & 1; };
        auto ov = [](int a, int p, int b, int q) { return (a >> 1) == (b >> 1) && ((a & 1) == (b & 1) || p || q); };
        // stage 6 reads its place as it moves on: nobody ahead may still have to write it
        if (S(p6_v) && !S(hold)) {
            if (S(p7_v) && ov(S(p7_a), S(pr7), S(p6_a), S(pr6))) cvViol++;
            if (S(p8_v) && ov(S(p8_a), S(pr8), S(p6_a), S(pr6))) cvViol++;
            if (S(p9_we_e) && ov(S(p9_a) & ~1, 0, S(p6_a), S(pr6))) cvViol++;
            if (S(p9_we_o) && ov(S(p9_a) | 1, 0, S(p6_a), S(pr6))) cvViol++;
        }
        if (S(hold) && S(p6_v)) {
            if (S(p7_v)) cvHold[kind(S(p6_a), S(pr6))][kind(S(p7_a), S(pr7))]++;
            cvStall++;
        }
        if (S(p8_v) && S(pr8)) {
            cvPairs++;
            const uint64_t c = S(bk_ctl)[S(k8)];
            const int id = ((c >> 13) & 7) | ((c >> 12) & 1) << 3 | ((c >> 4) & 3) << 4 | ((c >> 16) & 3) << 6 | ((c >> 8) & 1) << 8 | ((c >> 11) & 1) << 9 | top->presort << 10;
            cvCombo[id][S(zpass1) ? 1 : 0]++;
        }
    }
    top->clk = 1; top->eval();
    cycles++;
    if (top->fb_valid) {
        uint32_t i = top->fb_y * W + top->fb_x;
        if (i < rtlImg.size()) rtlImg[i] = top->fb_rgb | (uint32_t)top->fb_a << 24;
        if (rowT && top->fb_y < 480) { auto &f = rowFirst[top->fb_y & 1][top->fb_y / 32]; if (!f) f = cycles; rowLast[top->fb_y & 1][top->fb_y / 32] = cycles; }
    }
}

static uint64_t differ, checked, alphaOnly;
static bool quiet;

// both fields of the scene in prims: the RTL against the model
static void runScene(int s, const char *ppm)
{
    std::vector<uint32_t> frame(W * H);
    if (!listsReady) buildLists();
    top->pal_ctrl = palCtrl;
    for (int i = 0; i < 1024; i++) { top->pal_we = 1; top->pal_waddr = i; top->pal_wdata = pal[i]; tick(); }
    top->pal_we = 0;
    for (int i = 0; i < 130; i++) {     // the fog: FOG_TABLE, FOG_COL_RAM, FOG_DENSITY
        top->fog_we = 1; top->fog_waddr = i; top->fog_wdata = i < 128 ? fogTab[i] : i == 128 ? fogCol : fogDen; tick();
    }
    top->fog_we = 0;
    for (int field = 0; field < (p240 ? 1 : 2); field++) {
        std::vector<uint32_t> model;
        renderModel(field, model);
        rtlImg.assign(W * H, 0xdeadbeef);
        top->hdr_base = hdrBase; top->bg_argb = bgArgb; top->bg_depth = bgDepth; top->presort = preSort; top->field = field;
        uint64_t c0 = cycles, f0 = txFills;
        top->start = 1; tick(); top->start = 0;
        while (top->busy && cycles - c0 < 80000000) tick();
        for (int i = 0; i < 4; i++) tick();
        uint64_t d = 0;
        for (int i = 0; i < W * H; i++) {
            if (model[i] != rtlImg[i]) {
                if (!((model[i] ^ rtlImg[i]) & 0xffffff)) alphaOnly++;
                if (d < 5 && !quiet)
                    printf("  scene %d field %d (%d,%d): model %08x rtl %08x\n", s, field, i % W, i / W, model[i], rtlImg[i]);
                d++;
            }
            if (((i / W) & 1) == field) frame[i] = rtlImg[i];
            if (p240 && ((i / W) & 1) == 0 && i + W < W * H) frame[i + W] = rtlImg[i];
        }
        if (laneClash && !quiet) printf("  scene %d field %d: %llu clocks with a lane needed at two words\n", s, field, (unsigned long long)laneClash);
        laneClash = 0;
        differ += d; checked += W * H / 2;
        if (!quiet) {
            printf("scene %d field %d: %llu clocks, %llu texture lines fetched, %llu pixels walked (%llu inside), "
                   "%llu record beats, %llu pixels differ%s\n", s, field,
                   (unsigned long long)(cycles - c0), (unsigned long long)(txFills - f0), (unsigned long long)walkPx,
                   (unsigned long long)coverPx, (unsigned long long)recBeats, (unsigned long long)d,
                   top->busy ? "  (timed out)" : "");
            printf("  inside: opaque %llu, translucent %llu (a field %d pixels)\n", (unsigned long long)coverOp, (unsigned long long)coverTr, W * H / 2);
            printf("  depth tests: opaque %llu passed, %llu failed; translucent %llu passed, %llu failed\n",
                   (unsigned long long)zStat[0][1], (unsigned long long)zStat[0][0], (unsigned long long)zStat[1][1], (unsigned long long)zStat[1][0]);
        }
    }
    if (ppm) {
        FILE *f = fopen(ppm, "wb");
        fprintf(f, "P6\n%d %d\n255\n", W, H);
        for (int i = 0; i < W * H; i++) { uint8_t c[3] = { (uint8_t)(frame[i] >> 16), (uint8_t)(frame[i] >> 8), (uint8_t)frame[i] }; fwrite(c, 1, 3, f); }
        fclose(f);
    }
}

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    int scenes = 4, nprims = 400, seed = 1;
    const char *ppm = nullptr, *dump = nullptr, *lists = nullptr;
    bool useTa = false;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-scenes")) scenes = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-prims")) nprims = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-seed")) seed = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-ppm")) ppm = argv[++i];
        else if (!strcmp(argv[i], "-dump")) dump = argv[++i];
        else if (!strcmp(argv[i], "-busy")) busyPct = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-lmlat")) lmLat = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-txlat")) txLat = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-alias")) aliasTex = true;
        else if (!strcmp(argv[i], "-books")) manyBooks = true;
        else if (!strcmp(argv[i], "-pairs")) pairs = true;
        else if (!strcmp(argv[i], "-tiny")) tiny = pairs = true;
        else if (!strcmp(argv[i], "-modes")) modes = pairs = true;
        else if (!strcmp(argv[i], "-fog")) fogRand = true;
        else if (!strcmp(argv[i], "-quiet")) quiet = true;
        else if (!strcmp(argv[i], "-ta")) useTa = true;
        else if (!strcmp(argv[i], "-smallcull")) smallCull = true;
        else if (!strcmp(argv[i], "-p240")) p240 = true;
        else if (!strcmp(argv[i], "-sortop")) sortOp = true;
        else if (!strcmp(argv[i], "-lists")) lists = argv[++i];
        else if (!strcmp(argv[i], "-probe")) sscanf(argv[++i], "%d,%d", &probeX, &probeY);
    }
    rngState = (uint32_t)seed * 2654435761u + 1;
    top = new Vaw2d_core;
    top->rst = 1; top->start = 0;
    for (int i = 0; i < 4; i++) tick();
    top->rst = 0;
    if (dump) {
        // a game's frame: the background plane is the first opaque strip, so the tile background is never seen
        if (!loadDump(dump)) return 2;
        bgArgb = 0; bgDepth = 0;
        if (useTa && !buildFromStream()) return 2;
        if (lists && !loadLists(lists)) return 2;
        uint64_t c0 = cycles;
        memset(prof, 0, sizeof(prof)); profWalkHeld = profBack = profBook = 0;
        rowT = getenv("AW_ROWT") != nullptr; rowT0 = cycles;
        runScene(0, ppm);
        if (rowT) for (int r = 0; r < 15; r++) {
            const int t0 = rowFirst[0][0] < rowFirst[1][0] ? 0 : 1;
            printf("row %2d: first field's first pixel out at %7llu, last at %7llu; the beam reaches the row at %7d\n", r,
                   (unsigned long long)(rowFirst[t0][r] - rowT0), (unsigned long long)(rowLast[t0][r] - rowT0), (22 + 16 * r) * 5148);
        }
        printf("%d rectangles, %d triangles (%d not flat, %d with textures the core lacks, %d steps clamped), %d skipped; "
               "%d tile entries, at most %d a tile, %d dropped; %llu clocks a field; %llu pixels differ\n",
               nRect, nTri, nNotFlat, nUnsupTex, nClampedStep, nSkipped, tileInstances, maxEntries, droppedEntries,
               (unsigned long long)((cycles - c0 - 1024) / (p240 ? 1 : 2)), (unsigned long long)differ);
        if (!quiet) {
            std::vector<uint32_t> d(vqSeq);
            std::sort(d.begin(), d.end());
            d.erase(std::unique(d.begin(), d.end()), d.end());
            printf("VQ in the last field: %d tile entries, %d textures; codebook loads keeping 4/8/16/32: fifo %d %d %d %d, lru %d %d %d %d\n",
                   (int)vqSeq.size(), (int)d.size(), codebookLoads(4, false), codebookLoads(8, false), codebookLoads(16, false),
                   codebookLoads(32, false), codebookLoads(4, true), codebookLoads(8, true), codebookLoads(16, true), codebookLoads(32, true));
            printf("fog: %llu pixels fogged, both fields\n", (unsigned long long)fogPx);
            printf("clocks by state, both fields:");
            for (int i = 0; i < 16; i++) if (prof[i]) printf("  %s %llu", stName[i], (unsigned long long)prof[i]);
            printf("\nwalker held %llu; back waiting for a line %llu; waiting for a codebook %llu; codebooks loaded %llu\n",
                   (unsigned long long)profWalkHeld, (unsigned long long)profBack, (unsigned long long)profBook,
                   (unsigned long long)txBooks);
        }
        delete top;
        return differ ? 1 : 0;
    }
    for (int s = 0; s < scenes; s++) {
        makeTextures();
        palCtrl = rndi(0, 3);
        if (pairs) preSort = rndi(0, 2) == 0;
        bgArgb = rnd(); float bz = 0.0005f; memcpy(&bgDepth, &bz, 4);
        if (fogRand) {      // the depths are about 2^-10 to 2^-6: densities around 2^6 to 2^14 cover the table
            fogCol = rnd() & 0xffffff;
            const int dm = rndi(0, 9) == 0 ? rndi(0, 255) : rndi(128, 255), de = rndi(0, 9) == 0 ? rndi(-128, 127) : rndi(4, 15);
            fogDen = (uint32_t)dm << 8 | (de & 255);
            const int kind = rndi(0, 3);
            for (int i = 0; i < 128; i++)
                fogTab[i] = kind == 0 ? (uint16_t)rnd() : kind == 1 ? (uint16_t)(rndi(0, 255) * 0x101)
                          : (uint16_t)(std::min(255, i * 2 + rndi(0, 3)) << 8 | std::min(255, i * 2 + 2));
        }
        prims.clear();
        if (tiny) { float z = 0.0005f * rndi(1, 6); memcpy(&bgDepth, &z, 4); preSort = rndi(0, 1); makeTiny(nprims); }
        else for (int i = 0; i < nprims; i++) {
            prims.push_back(makePrim(i));
            if (modes) { Prim& p = prims.back(); if (!p.zg) { float z = 0.0005f * rndi(1, 6); memcpy(&p.depth, &z, 4); } p.zmode = rndi(0, 7); p.nozw = rndi(0, 1); p.shade = rndi(0, 3); p.usea = rndi(0, 1); p.igna = rndi(0, 1); }
        }
        if (modes) { float z = 0.0005f * rndi(1, 6); memcpy(&bgDepth, &z, 4); preSort = rndi(0, 1); }
        runScene(s, ppm && s == scenes - 1 ? ppm : nullptr);
        mostEntries = std::max(mostEntries, maxEntries);
    }
    printf("%d scenes of %d primitives, %llu pixels checked, %llu differ; %llu clocks; at most %d entries a tile%s\n", scenes,
           nprims, (unsigned long long)checked, (unsigned long long)differ, (unsigned long long)cycles, mostEntries,
           fogRand ? ("; " + std::to_string(fogPx) + " pixels fogged").c_str() : "");
    int nc = 0, np = 0, nf = 0; for (auto& c : cvCombo) { nc += c[0] || c[1]; np += c[1] != 0; nf += c[0] != 0; }
    printf("alpha-only %llu; pairs through stage 8 %llu, settings hit %d (lane 1 passed in %d, failed in %d); hazard violations %llu; %s\n",
        (unsigned long long)alphaOnly, (unsigned long long)cvPairs, nc, np, nf, (unsigned long long)cvViol, top->busy ? "HUNG" : "idle");
    printf("holds [stage 6 even/odd/pair][stage 7 even/odd/pair]:");
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) printf(" %llu", (unsigned long long)cvHold[i][j]);
    printf("; clocks held %llu\n", (unsigned long long)cvStall);
    delete top;
    return differ || cvViol ? 1 : 0;
}

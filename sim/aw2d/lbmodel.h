// lbmodel.h: the list builder (rtl/aw2d_lb.sv) in software, bit for bit. It reads the polygon stream a game sends to
// the tile accelerator, 32 bits at a time, and writes what the tile core (rtl/aw2d_core.sv) reads: a record per
// primitive, an entry per primitive and tile, and a header per tile.
//
// What it does with the stream:
//   - polygons in the opaque, translucent and punch-through lists (the last drawn as opaque), with packed, float or
//     intensity colours, with or without a texture, float or 16-bit texture coordinates; sprites. Modifier volumes
//     are skipped; polygons with two volumes are counted and left out (an offset intensity is read: the face offset
//     colour times the vertex's offset intensity). A textured vertex's float colours come in its second 32 bytes.
//   - a strip of exactly four vertices that is a screen-aligned rectangle with affine texture coordinates and
//     colours becomes one rectangle; every other strip becomes triangles. A sprite (corners A, B, C, D in turn)
//     becomes one rectangle if it is screen-aligned, else the triangles A B C and A C D.
//   - user clipping by tiles (2026-12-16): a polygon whose PCW asks for it (bits 17-16: 2 inside, 3 outside) gets
//     entries only in the tiles inside (or outside) the user tile clip rectangle in force at its global parameter.
//   - a primitive takes the depth of its first vertex; a translucent triangle with a depth plane is sorted per
//     tile by the plane's value at the tile's middle.
//
// Arithmetic: x and y in pixels with FB fraction bits (saturating at +-32768; a coordinate beyond, below 2^23 pixels,
// also kept at a coarser scale of its own: see emit), u and v in texels with 12 (+-8192), steps and first values with
// 16; all integer, as the hardware does it.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>

struct Prim {
    bool tri, tex, grad, ofs, usea, igna, nozw, vq, twid, clampu, clampv, flipu, flipv, bil, bilv;  // filter u, v
    bool fill;                          // a texel with alpha 0 takes its vertical partner's colour
    bool fog = false;                   // fog by the table (TSP bits 23:22 = 0)
    bool vqmip = false;                 // VQ and mipmapped: the largest level's codes after the smaller levels'
    int src, dst, zmode, shade, fmt, su, sv, palsel;
    uint32_t texaddr, depth, ofsrgb, flat;
    int x0, x1, y0, y1;
    int32_t ref[10], ddx[10], ddy[10];  // u v a r g b e0 e1 e2 z
    bool translucent;
    bool zg = false;                    // a triangle's depth per pixel: plane z, exponent zexp
    uint32_t zmin = 0;                  // with zg: the farthest of its corners' depths (the tile key's floor)
    uint32_t zmax = 0;                  // with zg: the nearest of its corners' depths (beat 1 then holds it)
    bool zsat = false;                  // its depth steps saturated: the plane is not the corners' (depth word bit 58)
    int zexp = 0;
    bool persp = false;                 // u and v planes are u / w and v / w (scaled down by shu, shv bits)
    int shu = 0, shv = 0;
    bool vcl = false;                   // 240p: v kept within texel rows vlo .. vlo + vspan (the rows the corners map)
    int vlo = 0, vspan = 0;
    bool ucl = false;                   // 240p: u kept within texel columns ulo .. ulo + uspan (a sprite on its side)
    int ulo = 0, uspan = 0;
};

// a record's beats; the bits nothing reads are zero
static inline void packRecord(const Prim& p, std::vector<uint64_t>& b)
{
    uint64_t c = 0;
    c |= (uint64_t)p.tri | (uint64_t)p.tex << 1 | (uint64_t)p.grad << 2 | (uint64_t)p.ofs << 3 | (uint64_t)p.usea << 4
       | (uint64_t)p.igna << 5 | (uint64_t)p.src << 6 | (uint64_t)p.dst << 9 | (uint64_t)p.nozw << 12
       | (uint64_t)p.zmode << 13 | (uint64_t)p.shade << 16 | (uint64_t)p.fog << 18;
    c |= (uint64_t)p.fmt << 32 | (uint64_t)p.vq << 35 | (uint64_t)p.twid << 36 | (uint64_t)p.su << 37
       | (uint64_t)p.sv << 40 | (uint64_t)p.clampu << 43 | (uint64_t)p.clampv << 44 | (uint64_t)p.flipu << 45
       | (uint64_t)p.flipv << 46 | (uint64_t)p.palsel << 47 | (uint64_t)p.bil << 53
       | (uint64_t)p.bilv << 54 | (uint64_t)p.fill << 55 | (uint64_t)p.vqmip << 56 | (uint64_t)p.zg << 57
       | (uint64_t)p.persp << 58 | (uint64_t)p.vcl << 59 | (uint64_t)p.translucent << 60 | (uint64_t)p.ucl << 61;
    b.push_back(c);
    b.push_back((uint64_t)p.texaddr | (uint64_t)p.vspan << 21 | (uint64_t)(p.zg ? p.zmax : p.depth) << 32);
    b.push_back((uint64_t)p.x0 | (uint64_t)p.x1 << 10 | (uint64_t)p.y0 << 20 | (uint64_t)p.y1 << 29 | (uint64_t)p.ofsrgb << 38);
    b.push_back(p.flat | (uint64_t)p.zexp << 32 | (uint64_t)p.shu << 40 | (uint64_t)p.shv << 46
              | (uint64_t)(p.vlo & 0xfff) << 52);
    auto attr = [&](int k) {
        b.push_back((uint32_t)p.ref[k] | ((uint64_t)(p.ddx[k] & 0x3ffffff) << 32) | (uint64_t)(k == 9 && p.zsat) << 58);
        b.push_back((uint64_t)(p.ddy[k] & 0x3ffffff)
                    | (k == 0 && p.ucl ? (uint64_t)(p.ulo & 0xfff) << 37 | (uint64_t)p.uspan << 26 : 0));
    };
    if (p.tex) { attr(0); attr(1); }
    if (p.grad) for (int k = 2; k < 6; k++) attr(k);
    if (p.tri) for (int k = 6; k < 9; k++) attr(k);
    if (p.zg) attr(9);
}

// and a record read back, as the core reads it
static inline Prim unpackRecord(const uint64_t *b)
{
    Prim p{};
    const uint64_t c = b[0];
    auto s26 = [](uint64_t v) { return (int32_t)((uint32_t)(v & 0x3ffffff) << 6) >> 6; };
    p.tri = c & 1; p.tex = (c >> 1) & 1; p.grad = (c >> 2) & 1; p.ofs = (c >> 3) & 1; p.usea = (c >> 4) & 1;
    p.igna = (c >> 5) & 1; p.src = (c >> 6) & 7; p.dst = (c >> 9) & 7; p.nozw = (c >> 12) & 1; p.zmode = (c >> 13) & 7;
    p.shade = (c >> 16) & 3; p.fog = (c >> 18) & 1; p.fmt = (c >> 32) & 7; p.vq = (c >> 35) & 1; p.twid = (c >> 36) & 1; p.su = (c >> 37) & 7;
    p.sv = (c >> 40) & 7; p.clampu = (c >> 43) & 1; p.clampv = (c >> 44) & 1; p.flipu = (c >> 45) & 1;
    p.flipv = (c >> 46) & 1; p.palsel = (c >> 47) & 63; p.bil = (c >> 53) & 1;
    p.bilv = (c >> 54) & 1; p.fill = (c >> 55) & 1; p.vqmip = (c >> 56) & 1; p.zg = (c >> 57) & 1;
    p.persp = (c >> 58) & 1; p.vcl = (c >> 59) & 1; p.translucent = (c >> 60) & 1; p.ucl = (c >> 61) & 1;
    p.texaddr = b[1] & 0x1fffff; p.vspan = (b[1] >> 21) & 2047; p.depth = (uint32_t)(b[1] >> 32);
    p.x0 = b[2] & 1023; p.x1 = (b[2] >> 10) & 1023; p.y0 = (b[2] >> 20) & 511; p.y1 = (b[2] >> 29) & 511;
    p.ofsrgb = (b[2] >> 38) & 0xffffff;
    p.flat = (uint32_t)b[3]; p.zexp = (b[3] >> 32) & 255; p.shu = (b[3] >> 40) & 63; p.shv = (b[3] >> 46) & 63;
    p.vlo = (int32_t)((uint32_t)(b[3] >> 52) << 20) >> 20;
    int n = 4;
    auto attr = [&](int k) { p.ref[k] = (int32_t)(uint32_t)b[n]; p.ddx[k] = s26(b[n] >> 32); p.ddy[k] = s26(b[n + 1]); n += 2; };
    if (p.tex) {
        if (p.ucl) { p.ulo = (int32_t)((uint32_t)(b[n + 1] >> 37) << 20) >> 20; p.uspan = (b[n + 1] >> 26) & 2047; }
        attr(0); attr(1);
    }
    if (p.grad) for (int k = 2; k < 6; k++) attr(k);
    if (p.tri) for (int k = 6; k < 9; k++) attr(k);
    if (p.zg) attr(9);
    return p;
}

// a depth plane's value (16 times the vertices' depths on a common scale: the largest vertex's mantissa, 24 bits, has
// biased exponent zexp) as the float bits the depth test compares; 0 for nothing above zero
static inline uint32_t zfloat(int zexp, int32_t v)
{
    if (v <= 0) return 0;
    const int p = 31 - __builtin_clz((uint32_t)v);
    const int e = p + zexp - 27;
    if (e <= 0) return 0;
    if (e >= 255) return 0x7f7fffffu;
    const uint32_t m = p >= 23 ? (uint32_t)v >> (p - 23) : (uint32_t)v << (23 - p);
    return (uint32_t)e << 23 | (m & 0x7fffff);
}

// Fog by the table as the tile core does it (aw2d_core.sv, "fog"): the depth z (float bits, 12 bits of its mantissa)
// times FOG_DENSITY (den: 15:8 a mantissa with 7 fraction bits, 7:0 a signed exponent), clamped to [1, 256); its
// exponent and the first 4 bits of its mantissa pick the entry of FOG_TABLE (tab, 16 bits each), the next 8 bits fr
// weigh the entry's two bytes: b1 + (b0 - b1) * fr / 256, rounded down. 0..255, the fog colour's share in 255ths.
static inline int fogValue(uint32_t z, uint32_t den, const uint16_t *tab)
{
    const int e = (z >> 23) & 255, dm = (den >> 8) & 255, de = (int8_t)(den & 255);
    const uint32_t P = (0x1000u | ((z >> 11) & 0xfff)) * (uint32_t)dm;     // 19 fraction bits
    int idx = 0, fr = 0;
    if (!(z >> 31) && e != 0 && dm != 0) {
        const int L = 31 - __builtin_clz(P);
        const int X = e + de - 146 + L;
        const uint32_t pn = (P << (20 - L)) & 0x1fffff;
        if (X > 7) { idx = 127; fr = 255; }
        else if (X >= 0) { idx = X << 4 | ((pn >> 16) & 15); fr = (pn >> 8) & 255; }
    }
    const int b0 = tab[idx] & 255, b1 = tab[idx] >> 8, d = (b0 - b1) * fr;
    return b1 + (d >= 0 ? d >> 8 : -((-d + 255) >> 8));
}

// The perspective divide as the tile core does it: 1 / Z from a table of 1024 (the reciprocal of each step's middle,
// 17 fraction bits) and one Newton step, times U (u / w as the plane holds it), scaled by the plane's shift and the
// depth's position; texel coordinates with 8 fraction bits, half a texel back when filtered, 24 bits, saturating.
static inline uint32_t recip0(int i) { const uint32_t d = 2048 + 2 * i + 1; return ((1u << 28) + d / 2) / d; }
static inline int32_t perspCoord(int32_t Z, int32_t U, int sh, bool half)
{
    const uint32_t z = Z <= 0 ? 1u : (uint32_t)Z;
    const int p = 31 - __builtin_clz(z);
    const uint32_t zn = z << (30 - p);
    const uint32_t idx = (zn >> 20) & 1023, zm = zn >> 13;          // zm: 18 bits, 17 of them fraction
    const int64_t r0 = recip0(idx);
    const int64_t d = ((int64_t)1 << 34) - (int64_t)zm * r0;        // small: r0 is close to 2^34 / zm
    const int64_t r1 = r0 + ((r0 * d) >> 34);
    const int64_t uu = (int64_t)U * r1;
    const int s = p + 21 - sh;
    int64_t v;
    if (s >= 63) v = uu < 0 ? -1 : 0;
    else if (s >= 0) v = uu >> s;
    else if (s >= -8) v = uu * ((int64_t)1 << -s);
    else v = uu == 0 ? 0 : uu < 0 ? -((int64_t)1 << 23) : ((int64_t)1 << 23) - 1;
    if (half) v -= 128;
    return (int32_t)std::max<int64_t>(-((int64_t)1 << 23), std::min<int64_t>(((int64_t)1 << 23) - 1, v));
}

struct LbModel {
    static const int TW = 20, TH = 15, SCRW = 640, SCRH = 480;
#ifndef LB_FB
#define LB_FB 8
#endif
    static const int FB = LB_FB;            // fraction bits of x and y
    bool p240 = false;                      // 240p: lines sampled at the middle of their pair, textures filtered in v

    // a float as a fixed-point number with f fraction bits, rounded to nearest, saturating at w bits
    static int32_t f2fix(uint32_t fl, int f, int w, bool& sat)
    {
        const int exp = (fl >> 23) & 255;
        const uint64_t mant = (fl & 0x7fffff) | 0x800000;
        const int64_t lim = ((int64_t)1 << (w - 1)) - 1;
        if (exp == 0) return 0;
        const int r = 158 - f - exp;            // the mantissa, 9 places up, goes r places down
        int64_t mag;
        if (r < 0) mag = lim + 1;
        else if (r > 33) mag = 0;
        else { const uint64_t t = (mant << 9) >> r; mag = (int64_t)((t >> 1) + (t & 1)); }
        if (mag > lim) { mag = lim; sat = true; }
        return (int32_t)((fl >> 31) ? -mag : mag);
    }
    // a float colour or intensity as 0..255: the float's upper 16 bits, clamped to 0..1, times 255, rounded down
    static int satu8(uint32_t fl)
    {
        const int exp = (fl >> 23) & 255, m = 0x80 | ((fl >> 16) & 0x7f);
        if (exp == 255 && (m & 0x7f)) return 255;
        if (fl >> 31) return 0;
        if (exp >= 127) return 255;
        const int sh = 126 - exp;
        return sh > 7 ? 0 : ((m * 255) >> 8) >> sh;
    }

    // x, y: saturated at the 24 bits; a far coordinate also as fx, fy at a scale of its own (sx, sy; 0: not far)
    struct Vert { int32_t x, y; uint32_t z; int32_t u, v; uint32_t col, spc; bool bad, eos; int32_t fx, fy; int sx, sy; };
    static bool isFar(const Vert& v) { return v.sx != 0 || v.sy != 0; }

    // where the lists go, in words of the list memory
    uint32_t hdrBase = 0, entBase = 512, recBase = 512 + TW * TH * 1536, recEnd = 0x100000;   // a tile: 1535 entries; 8 MB a buffer
    std::vector<uint64_t> lm;
    std::vector<Prim> prims;                // the primitives kept
    std::vector<uint32_t> primAddr;         // and their records' addresses
    int farHist[32] = {};   // vertices out of range, by log2 of their distance in pixels
    int want[300] = {};     // entries each tile was given, dropped or not
    int nTexWhy[6] = {};    // textures the core lacks: YUV, bump, format 7, mipmapped VQ, mipmapped 4-bit palette, stride
    int nPolyWhy[3] = {};   // polygons not read: [1] two volumes ([0] float colours and [2] an offset intensity are read)
    int nRect = 0, nTri = 0, nDegenerate = 0, nEmpty = 0, nBad = 0, nBig = 0, nUnsup = 0, nUnsupTex = 0, nClamped = 0,
        nNotFlat = 0, nEntries = 0, nDropped = 0, nRecFull = 0, maxEntries = 0, nVerts = 0, nParams = 0;
    // the cull modes' small test (a bench option; the list builder does not do it): a triangle whose polygon has a cull
    // mode, and whose area (det, twice it, 1/65536 pixel squared) is below FPU_CULL_VAL, left out as the chip does
    bool smallCull = false;
    float cullVal = 0.0f;
    int nSmall = 0;
    // which paths the stream took: sprites as one rectangle and as two triangles, primitives with colour
    // gradients, vertices with intensity colours and 16-bit texture coordinates, strips ended by another parameter
    // or by the picture's end, second halves of 64-byte polygon parameters
    int nZscaled = 0;       // depth planes put on a coarser scale (their steps saturated: slivers)
    bool zRescaled = false; // this primitive's
    int nScaled = 0;        // triangles whose edges were scaled down (a corner beyond about 1024 pixels)
    int nSubpix = 0;        // triangles within 2 x 2 pixels covering none of their centres: no entries
    int nFar = 0;           // triangles with a corner beyond 32768 pixels (below 2^23), made from one in range
    int nBadCoord = 0, nBadAllFar = 0, nBadSprite = 0;   // nBad by cause: a coordinate beyond 2^23 (or not a number),
                                                         // a triangle with every corner far, a sprite with a far corner
    int cSpriteRect = 0, cSpriteFan = 0, cGrad = 0, cIntensity = 0, cUv16 = 0, cFlush = 0, cGlobal64 = 0, cModVol = 0;
    int cFloat = 0;         // vertices with float colours

    // the stream's state
    int list = -1;                          // the list being sent; -1 between lists
    int nList[8] = {};                      // primitives emitted per list (0 opaque, 2 translucent, 4 punch-through)
    enum { K_NONE, K_POLY, K_SPRITE, K_SKIP } kind = K_NONE;
    enum { H_NONE, H_GLOBAL, H_SPRITE, H_SKIP, H_FCOL } half = H_NONE;     // a 64-byte parameter's second half is due
    uint32_t gpcw = 0, isp = 0, tsp = 0, tcw = 0, sbase = 0, sofs = 0;
    // user clipping by tiles (2026-12-16): the rectangle in force (first and last tile, inclusive), and the polygon's
    // mode (PCW bits 17-16: 2 inside, 3 outside) with the rectangle in force at its global parameter
    int ucx0 = 0, ucy0 = 0, ucx1 = 39, ucy1 = 14, guc = 0, gx0 = 0, gy0 = 0, gx1 = 39, gy1 = 14;
    int nUclip = 0;                         // tile entries left out by user clipping
    int face[4] = { 255, 255, 255, 255 };   // a r g b
    int fofs[4] = { 0, 0, 0, 0 };           // the face offset colour (intensity with an offset)
    bool unsup = false, vert64 = false;
    Vert S[4];                              // the strip's last three vertices, and the one arriving
    Vert fv;                                // a textured vertex with float colours, waiting for its second half
    int cnt = 0;
    int tri = 0;                            // the strip's triangles so far: every other one's corners turn the other way
    int nCulled = 0;                        // triangles culled by orientation (the ISP word's cull mode 2 or 3)
    uint32_t wbuf[8];
    int wn = 0;
    uint32_t recPtr = 0;
    std::vector<int> nop, ntr;

    void reset()
    {
        lm.assign(recBase, 0);
        prims.clear(); primAddr.clear();
        nop.assign(TW * TH, 0); ntr.assign(TW * TH, 0);
        recPtr = recBase;
        list = -1; kind = K_NONE; half = H_NONE; cnt = 0; tri = 0; wn = 0;
        ucx0 = 0; ucy0 = 0; ucx1 = 39; ucy1 = 14; guc = 0;
    }
    uint64_t nPut = 0;                      // words written
    void put(uint32_t a, uint64_t d) { if (a >= lm.size()) lm.resize(a + 1, 0); lm[a] = d; nPut++; }

    // one word of the stream
    void word(uint32_t w)
    {
        wbuf[wn++] = w;
        if (wn == 8) { wn = 0; nParams++; param(wbuf); }
    }
    // the end of the picture: a header per tile
    void finish()
    {
        flush();
        for (int t = 0; t < TW * TH; t++) {
            put(hdrBase + t, (uint64_t)nop[t] | (uint64_t)ntr[t] << 16 | (uint64_t)(entBase + t * 1536) << 32);
            maxEntries = std::max(maxEntries, nop[t] + ntr[t]);
        }
    }

    // ---------------------------------------------------------------------------------------- parameters
    void flush() { if (cnt == 3) { cFlush++; emitS(false); } cnt = 0; tri = 0; }   // three vertices of a strip that never ended
    void param(const uint32_t *w)
    {
        if (half != H_NONE) {
            const int h = half;
            half = H_NONE;
            if (h == H_GLOBAL) { cGlobal64++; for (int i = 0; i < 4; i++) { face[i] = satu8(w[i]); fofs[i] = satu8(w[4 + i]); } }
            else if (h == H_SPRITE) spriteSecond(w);
            else if (h == H_FCOL) {     // the colour A R G B, then the offset colour (its alpha is not used)
                fv.col = (uint32_t)satu8(w[0]) << 24 | satu8(w[1]) << 16 | satu8(w[2]) << 8 | satu8(w[3]);
                fv.spc = (uint32_t)satu8(w[5]) << 16 | satu8(w[6]) << 8 | satu8(w[7]);
                vertexIn(fv);
            }
            return;
        }
        const uint32_t pcw = w[0];
        const int para = pcw >> 29;
        if (para != 7) flush();
        if (para == 0) { list = -1; kind = K_NONE; }
        else if (para == 1) { ucx0 = w[4] & 63; ucy0 = w[5] & 31; ucx1 = w[6] & 63; ucy1 = w[7] & 31; }
        else if (para == 4 || para == 5) {
            guc = (pcw >> 16) & 3; gx0 = ucx0; gy0 = ucy0; gx1 = ucx1; gy1 = ucy1;
            if (list < 0) list = (pcw >> 24) & 7;
            const int col = (pcw >> 4) & 3;
            const bool vol = (pcw >> 6) & 1, tex = (pcw >> 3) & 1, ofs = (pcw >> 2) & 1, uv16 = pcw & 1;
            gpcw = pcw; isp = w[1]; tsp = w[2]; tcw = w[3];
            if (list == 1 || list == 3) { kind = K_SKIP; vert64 = true; cModVol++; }       // modifier volumes
            else if (para == 5) { kind = K_SPRITE; vert64 = true; sbase = w[4]; sofs = w[5]; unsup = false; }
            else {
                kind = K_POLY;
                // two volumes are not read; their lengths are. A textured vertex with float colours is 64 bytes.
                vert64 = tex && (col == 1 || vol);
                unsup = vol;
                if (unsup) nPolyWhy[1]++;
                (void)uv16;
                const bool global64 = col == 2 && (vol || (tex && ofs));
                if (col == 2 && !global64) for (int i = 0; i < 4; i++) face[i] = satu8(w[4 + i]);
                if (global64) half = (!vol) ? H_GLOBAL : H_SKIP;
            }
        } else if (para == 7) {
            if (kind == K_POLY && !unsup) polyVertex(w);
            else if (kind == K_SPRITE) { spriteFirst(w); half = H_SPRITE; }
            else {
                if (kind == K_POLY) nUnsup++;
                if (kind != K_NONE && vert64) half = H_SKIP;
            }
        }
        // object list set (2) and the reserved kinds are read and ignored
    }

    // A coordinate the 24 bits do not hold (beyond 32768 pixels) but below 2^31 pixels (exponent 141 to 157) is kept
    // as well as its float's mantissa rounded to 23 bits, a step being 2^sc of the 24 bits' (sc = exponent - 141, 1 at
    // 141): a far coordinate. Others out of range are bad.
    static bool farCoord(uint32_t f, bool sat, int32_t& c, int& sc)
    {
        c = 0; sc = 0;
        if (!sat) return true;
        const int e = (f >> 23) & 255;
        if (e < 141 || e > 157) return false;
        sc = e == 141 ? 1 : e - 141;
        const uint32_t mant = 0x800000 | (f & 0x7fffff), t = e == 141 ? mant >> 1 : mant;
        const uint32_t m = std::min<uint32_t>((t >> 1) + (t & 1), 0x7fffff);
        c = (f >> 31) ? -(int32_t)m : (int32_t)m;
        return true;
    }
    Vert xyz(uint32_t fx, uint32_t fy, uint32_t fz)
    {
        Vert v{};
        bool satx = false, saty = false;
        v.x = f2fix(fx, FB, 16 + FB, satx);
        v.y = f2fix(fy, FB, 16 + FB, saty);
        v.z = fz;
        const bool sat = satx || saty;
        v.bad = !farCoord(fx, satx, v.fx, v.sx) || !farCoord(fy, saty, v.fy, v.sy);
        if (sat) {      // how far: log2 of the larger coordinate in pixels
            float fxv, fyv; memcpy(&fxv, &fx, 4); memcpy(&fyv, &fy, 4);
            const float m = std::max(std::fabs(fxv), std::fabs(fyv));
            int k = 0; while (k < 31 && (float)(1u << k) < m) k++;
            farHist[k]++;
        }
        return v;
    }
    void uvFloat(Vert& v, uint32_t fu, uint32_t fv)
    {
        bool sat = false;       // a texture coordinate out of range is clamped and drawn
        v.u = f2fix(fu, 15 + ((tsp >> 3) & 7), 26, sat);
        v.v = f2fix(fv, 15 + (tsp & 7), 26, sat);
    }
    void polyVertex(const uint32_t *w)
    {
        nVerts++;
        Vert v = xyz(w[1], w[2], w[3]);
        const bool tex = (gpcw >> 3) & 1, uv16 = gpcw & 1;
        const int col = (gpcw >> 4) & 3;
        if (tex) {
            if (uv16) { cUv16++; uvFloat(v, w[4] & 0xffff0000, w[4] << 16); }
            else uvFloat(v, w[4], w[5]);
        }
        if (col == 0) { v.col = w[6]; v.spc = w[7]; }
        else if (col == 1) {
            // float colours, as intensities are taken: A R G B after the position, or a textured vertex's in its
            // second half (with the offset colour)
            cFloat++;
            if (tex) { v.eos = (w[0] >> 28) & 1; fv = v; half = H_FCOL; return; }
            v.col = (uint32_t)satu8(w[4]) << 24 | satu8(w[5]) << 16 | satu8(w[6]) << 8 | satu8(w[7]);
            v.spc = 0;
        } else {
            cIntensity++;
            const int k = satu8(w[6]);
            v.col = (uint32_t)face[0] << 24 | ((face[1] * k) >> 8) << 16 | ((face[2] * k) >> 8) << 8 | ((face[3] * k) >> 8);
            v.spc = 0;
            if (tex && ((gpcw >> 2) & 1)) {
                const int k2 = satu8(w[7]);
                v.spc = (uint32_t)((fofs[1] * k2) >> 8) << 16 | ((fofs[2] * k2) >> 8) << 8 | ((fofs[3] * k2) >> 8);
            }
        }
        v.eos = (w[0] >> 28) & 1;
        vertexIn(v);
    }
    // a sprite: corners A, B, C, D in turn around it, in S[0..3]. D's texture coordinates are not sent: A + C - B.
    static int32_t wrap26(int32_t v) { return (int32_t)((uint32_t)v << 6) >> 6; }
    void spriteFirst(const uint32_t *w)
    {
        nVerts += 4;
        S[0] = xyz(w[1], w[2], w[3]);
        S[1] = xyz(w[4], w[5], w[6]);
        S[2] = xyz(w[7], 0, 0);
    }
    void spriteSecond(const uint32_t *w)
    {
        bool sat = false;
        S[2].y = f2fix(w[0], FB, 16 + FB, sat);
        S[2].bad |= sat;
        S[2].z = w[1];
        S[3] = xyz(w[2], w[3], S[0].z);
        if ((gpcw >> 3) & 1) {
            uvFloat(S[0], w[5] & 0xffff0000, w[5] << 16);
            uvFloat(S[1], w[6] & 0xffff0000, w[6] << 16);
            uvFloat(S[2], w[7] & 0xffff0000, w[7] << 16);
            S[3].u = wrap26(S[0].u + S[2].u - S[1].u);
            S[3].v = wrap26(S[0].v + S[2].v - S[1].v);
        }
        for (int i = 0; i < 4; i++) { S[i].col = sbase; S[i].spc = sofs; S[i].eos = false; }
        if (isRect(true)) { cSpriteRect++; emit(true); }
        else {
            cSpriteFan++;
            emit(false);
            S[1] = S[2]; S[2] = S[3];
            emit(false);
        }
        cnt = 0; tri = 0;
    }

    // ---------------------------------------------------------------------------------------- strips
    void shift(const Vert& v) { S[0] = S[1]; S[1] = S[2]; S[2] = v; }
    // a strip's triangle (or its rectangle of two), the odd ones culled the other way round
    void emitS(bool rect) { emit(rect, tri & 1); tri++; }
    void vertexIn(const Vert& v)
    {
        if (cnt < 3) {
            shift(v); cnt++;
            if (cnt == 3 && v.eos) emitS(false);
        } else if (cnt == 3) {
            S[3] = v;
            if (v.eos && isRect(false)) emitS(true);
            else { emitS(false); shift(v); cnt = 4; emitS(false); }
        } else { shift(v); emitS(false); }
        if (v.eos) { cnt = 0; tri = 0; }
    }
    bool gouraud() const { return kind == K_POLY && ((gpcw >> 1) & 1); }
    static int ch(uint32_t c, int k) { return (c >> (24 - 8 * k)) & 255; }     // a r g b
    // Is S[0..3] a screen-aligned rectangle whose fourth vertex continues the plane of the first three? As a strip
    // (S[1] and S[2] next to S[0], S[3] opposite) or, for a sprite, around the perimeter.
    // A strip's rectangle with a far corner is one only if its look is the same everywhere (no texture, one colour, one depth):
    // its corners saturated to the 24 bits then cover the same pixels, the steps all 0 (a fade's full-screen quad,
    // Dolphin Blue's title going white: corners at +-128,000 pixels). Its corners compared exactly: a far coordinate
    // by its mantissa and scale too, as two different far values saturate to the same.
    static bool eqX(const Vert& a, const Vert& b) { return a.x == b.x && a.sx == b.sx && (a.sx == 0 || a.fx == b.fx); }
    static bool eqY(const Vert& a, const Vert& b) { return a.y == b.y && a.sy == b.sy && (a.sy == 0 || a.fy == b.fy); }
    bool isRect(bool perimeter) const
    {
        const Vert *q = S;
        if (q[0].bad || q[1].bad || q[2].bad || q[3].bad) return false;
        if (isFar(q[0]) || isFar(q[1]) || isFar(q[2]) || isFar(q[3]))
            if (perimeter || ((gpcw >> 3) & 1) || (gouraud() &&
                (q[1].col != q[0].col || q[2].col != q[1].col || q[3].col != q[2].col))) return false;
        if (q[1].z != q[0].z || q[2].z != q[0].z) return false;
        if (perimeter) {
            const bool h = eqY(q[0], q[1]) && eqX(q[1], q[2]) && eqY(q[2], q[3]) && eqX(q[3], q[0]) && !eqX(q[0], q[1]) && !eqY(q[1], q[2]);
            const bool v = eqX(q[0], q[1]) && eqY(q[1], q[2]) && eqX(q[2], q[3]) && eqY(q[3], q[0]) && !eqY(q[0], q[1]) && !eqX(q[1], q[2]);
            return h || v;
        }
        if (q[3].z != q[0].z) return false;
        const bool h = eqY(q[1], q[0]) && eqX(q[2], q[0]) && eqX(q[3], q[1]) && eqY(q[3], q[2]) && !eqX(q[1], q[0]) && !eqY(q[2], q[0]);
        const bool v = eqX(q[1], q[0]) && eqY(q[2], q[0]) && eqY(q[3], q[1]) && eqX(q[3], q[2]) && !eqY(q[1], q[0]) && !eqX(q[2], q[0]);
        if (!h && !v) return false;
        if ((gpcw >> 3) & 1) {
            const int32_t du = q[3].u - (q[1].u + q[2].u - q[0].u), dv = q[3].v - (q[1].v + q[2].v - q[0].v);
            if (du > 2 || du < -2 || dv > 2 || dv < -2) return false;
        }
        if (gouraud()) {
            for (int k = 0; k < 4; k++) {
                const int d = ch(q[3].col, k) - (ch(q[1].col, k) + ch(q[2].col, k) - ch(q[0].col, k));
                if (d > 1 || d < -1) return false;
            }
        } else if (q[2].col != q[3].col) return false;
        return true;
    }

    // ---------------------------------------------------------------------------------------- a primitive
    // n / d rounded to nearest, as a signed 26-bit number; d is not zero (n may need 64 bits and more)
    int32_t divr(__int128 n, int64_t d)
    {
        const bool neg = (n < 0) != (d < 0);
        const unsigned __int128 an = n < 0 ? -n : n, ad = d < 0 ? -(__int128)d : d;
        unsigned __int128 q = (an + (ad >> 1)) / ad;
        if (q > 0x1ffffff) { q = 0x1ffffff; nClamped++; }
        return neg ? -(int32_t)q : (int32_t)q;
    }
    // the triangle S[0..2], or the rectangle S[0..3]; odd: an odd triangle of its strip (a sprite's are even)
    void emit(bool rect, bool odd = false)
    {
        const Vert *q = S;
        Prim p{};
        zRescaled = false;
        const bool tr = list == 2, g = gouraud();
        if (q[0].bad || q[1].bad || q[2].bad || (rect && q[3].bad)) { nBad++; nBadCoord++; return; }
        // A triangle with far corners (beyond 32768 pixels: Knights of Valour's sky in its tower intro reaches 2.2
        // million) is worked out from a corner in range: the corners are turned round until the first one is (R; the
        // record's depth and colours stay the first corner's as sent), and its deltas to a far corner are taken at the
        // far corners' largest scale fs, a far corner's coordinates at it and the first corner's shifted down. The
        // products of two deltas keep their scale: the determinant's both have that of delta 1 and delta 2 together,
        // an attribute step's two are put on one before they are subtracted. A sprite with a far corner, or a
        // triangle with no corner in range, is left out.
        const bool far = !rect && (isFar(q[0]) || isFar(q[1]) || isFar(q[2]));
        if (far && (kind == K_SPRITE || (isFar(q[0]) && isFar(q[1]) && isFar(q[2])))) {
            nBad++; if (kind == K_SPRITE) nBadSprite++; else nBadAllFar++; return;
        }
        // (the first corner on the screen if there is one, else the first in range: its sums reach the pixels with
        // the least error, the steps' rounding times the distance)
        auto onScreen = [&](const Vert& v) { return !isFar(v) && v.x >= 0 && v.x < (SCRW << FB) && v.y >= 0 && v.y < (SCRH << FB); };
        const int rot = !far ? 0 : onScreen(q[0]) ? 0 : onScreen(q[1]) ? 1 : onScreen(q[2]) ? 2 : !isFar(q[0]) ? 0 : !isFar(q[1]) ? 1 : 2;
        const Vert R[3] = { q[rot], q[(rot + 1) % 3], q[(rot + 2) % 3] };
        int fs = 0;
        for (int i = 0; i < 3; i++) fs = std::max(fs, std::max(R[i].sx, R[i].sy));
        const bool c1 = far && isFar(R[1]), c2 = far && isFar(R[2]);  // delta 1 (to R[1]), delta 2 (to R[2]) at scale fs
        // (a far triangle's: a rectangle with far corners takes its saturated deltas, as the list builder does)
        auto coarse = [&](int32_t fine, int32_t fc, int sc) -> int64_t { return sc ? fc >> (fs - sc) : fine >> fs; };
        const int64_t dx1 = c1 ? coarse(R[1].x, R[1].fx, R[1].sx) - (R[0].x >> fs) : R[1].x - R[0].x;
        const int64_t dy1 = c1 ? coarse(R[1].y, R[1].fy, R[1].sy) - (R[0].y >> fs) : R[1].y - R[0].y;
        const int64_t dx2 = c2 ? coarse(R[2].x, R[2].fx, R[2].sx) - (R[0].x >> fs) : R[2].x - R[0].x;
        const int64_t dy2 = c2 ? coarse(R[2].y, R[2].fy, R[2].sy) - (R[0].y >> fs) : R[2].y - R[0].y;
        const int64_t det = dx1 * dy2 - dx2 * dy1;
        if (far) nFar++;
        if (det == 0) { nDegenerate++; return; }
        // Culling by orientation, as the chip (and Flycast) does: the ISP word's cull mode 2 drops a triangle whose
        // area (det, corners as sent; the far corners' turning round and scale keep its sign) is negative, 3 one whose
        // area is positive, the other way round for every other triangle of a strip, whose corners turn the other way.
        // A sprite (A B C, A C D) as a strip's first triangle. No captured Atomiswave frame asks for it (their 3D games
        // use mode 1, the small test alone). The small test (|area| below FPU_CULL_VAL, every mode but 0) is a bench
        // option here (smallCull), not in the list builder: such a triangle is a sliver that covers few pixel centres.
        const int cm = (isp >> 27) & 3;
        if (smallCull && cm >= 1 && !far && std::fabs((double)det) < (double)cullVal * 65536.0) { nSmall++; return; }
        if (cm >= 2 && ((odd ^ (cm & 1)) ? det > 0 : det < 0)) { nCulled++; return; }
        // the pixels whose centres are inside the bounding box
        const int32_t xl = std::min(q[0].x, std::min(q[1].x, q[2].x)), xh = std::max(q[0].x, std::max(q[1].x, q[2].x));
        const int32_t yl = std::min(q[0].y, std::min(q[1].y, q[2].y)), yh = std::max(q[0].y, std::max(q[1].y, q[2].y));
        const int32_t hf = (1 << (FB - 1)) - 1;
        p.x0 = std::max(0, (xl + hf) >> FB); p.x1 = std::min(SCRW - 1, ((xh + hf) >> FB) - 1);
        const int32_t yr = p240 ? -1 : hf;      // lines sampled a whole line below their top in 240p
        p.y0 = std::max(0, (yl + yr) >> FB); p.y1 = std::min(SCRH - 1, ((yh + yr) >> FB) - 1);
        if (p.x0 > p.x1 || p.y0 > p.y1) { nEmpty++; return; }
        if (recPtr + 32 > recEnd) { nRecFull++; return; }    // its record could pass the buffer's end
        if (q[1].z != q[0].z || q[2].z != q[0].z) nNotFlat++;

        p.tri = !rect;
        p.translucent = tr;
        p.tex = (gpcw >> 3) & 1;
        p.ofs = p.tex && ((gpcw >> 2) & 1);
        p.zmode = isp >> 29;
        p.nozw = (isp >> 26) & 1;
        p.src = tr ? tsp >> 29 : 1;
        p.dst = tr ? (tsp >> 26) & 7 : 0;
        p.usea = (tsp >> 20) & 1;
        p.igna = (tsp >> 19) & 1;
        p.flipu = (tsp >> 18) & 1; p.flipv = (tsp >> 17) & 1;
        p.clampu = (tsp >> 16) & 1; p.clampv = (tsp >> 15) & 1;
        p.shade = (tsp >> 6) & 3;
        p.fog = ((tsp >> 22) & 3) == 0;
        p.su = (tsp >> 3) & 7; p.sv = tsp & 7;
        p.fmt = (tcw >> 27) & 7;
        p.vq = (tcw >> 30) & 1;
        const bool pal8 = p.fmt == 6, pal = p.fmt == 5 || pal8, mip = tcw >> 31;
        p.twid = pal || mip || !((tcw >> 26) & 1);
        p.palsel = (tcw >> 21) & 63;
        p.texaddr = tcw & 0x1fffff;
        p.bil = p.tex && ((tsp >> 13) & 3) != 0;
        p.bilv = p.tex && (p.bil || p240);
        p.fill = p.tex && p240 && tr;
        p.vqmip = mip && p.vq;
        if (mip) p.sv = p.su;                   // mipmapped textures are square
        // 240p: the texel rows the corners' v span (the first: floor; the last: ceiling - 1, at least the first), which
        // the core keeps the vertical filter within: a primitive's first line, sampled at its top edge, would otherwise
        // take half its colour from the texel row above its picture (another picture in the texture: a line across it)
        if (p.tex && p240) {
            const int32_t vl = std::min(q[0].v, std::min(q[1].v, q[2].v)), vh = std::max(q[0].v, std::max(q[1].v, q[2].v));
            const int32_t lo = vl >> 12, hi = std::max(lo, ((vh + 4095) >> 12) - 1);
            if (lo >= -2048 && lo <= 2047 && hi - lo <= 2047) { p.vcl = true; p.vlo = lo; p.vspan = hi - lo; }
            // and the columns its u spans: a sprite turned on its side runs u down the screen
            const int32_t ul = std::min(q[0].u, std::min(q[1].u, q[2].u)), uh = std::max(q[0].u, std::max(q[1].u, q[2].u));
            const int32_t ulo = ul >> 12, uhi = std::max(ulo, ((uh + 4095) >> 12) - 1);
            if (ulo >= -2048 && ulo <= 2047 && uhi - ulo <= 2047) { p.ucl = true; p.ulo = ulo; p.uspan = uhi - ulo; }
        }
        if (p.tex && (p.fmt == 3 || p.fmt == 4 || p.fmt == 7 || (mip && !p.vq && p.fmt == 5) || (!p.twid && ((tcw >> 25) & 1)))) {
            nUnsupTex++;
            nTexWhy[p.fmt == 3 ? 0 : p.fmt == 4 ? 1 : p.fmt == 7 ? 2 : (mip && p.vq) ? 3 : (mip && p.fmt == 5) ? 4 : 5]++;
        }
        if (mip && !p.vq && p.fmt != 5) {       // the largest level follows the smaller ones
            static const uint32_t mip8[8] = { 0x3, 0xb, 0x2b, 0xab, 0x2ab, 0xaab, 0x2aab, 0xaaab };
            static const uint32_t mip16[8] = { 0x6, 0x16, 0x56, 0x156, 0x556, 0x1556, 0x5556, 0x15556 };
            p.texaddr = (p.texaddr + (pal8 ? mip8[p.su] : mip16[p.su])) & 0x1fffff;
        }
        // the depth the entries are sorted by: the first corner's as sent (a far triangle's corner in range instead was
        // tried, 2026-12-04: Knights of Valour's summon glow right, its beast hidden and its swirl holed)
        p.depth = (q[0].z >> 31) ? 0 : q[0].z;

        const Vert& last = rect ? q[3] : q[2];
        const bool same = q[1].col == q[0].col && q[2].col == q[0].col && (!rect || q[3].col == q[0].col);
        p.grad = g && !same;
        p.flat = g ? q[0].col : last.col;
        p.ofsrgb = (g ? q[0].spc : last.spc) & 0xffffff;

        // the first pixel's centre from the first vertex (R[0], in range)
        const int64_t ex = (p.x0 << FB) + (1 << (FB - 1)) - R[0].x, ey = (p.y0 << FB) + (p240 ? 1 << FB : 1 << (FB - 1)) - R[0].y;
        auto plane = [&](int k, int64_t a0, int64_t a1, int64_t a2, uint32_t bias) {
            const int64_t da1 = a1 - a0, da2 = a2 - a0;
            // a product's scale is its delta's: each is shifted down by the other delta's (the determinant has both)
            const int64_t nx = ((da1 * dy2) >> (c1 ? fs : 0)) - ((da2 * dy1) >> (c2 ? fs : 0));
            const int64_t ny = ((da2 * dx1) >> (c2 ? fs : 0)) - ((da1 * dx2) >> (c1 ? fs : 0));
            p.ddx[k] = divr((__int128)nx * ((int64_t)16 << FB), det);
            p.ddy[k] = divr((__int128)ny * ((int64_t)16 << FB), det);
            p.ref[k] = (int32_t)((uint32_t)(a0 << 4)
                     + (uint32_t)(((int64_t)p.ddx[k] * ex + (int64_t)p.ddy[k] * ey + (1 << (FB - 1))) >> FB) + bias);
        };
        // a polygon triangle whose corners' depths differ: depth per pixel. The depths as integers on the scale of the
        // largest exponent, as the largest one's 24-bit mantissa; a depth below zero is zero. A sprite keeps one depth.
        const bool zgp = p.tri && kind != K_SPRITE && !(q[1].z == q[0].z && q[2].z == q[0].z);
        auto ze = [](uint32_t z) { return (z >> 31) ? 0 : (int)((z >> 23) & 255); };
        const int E = std::max(ze(q[0].z), std::max(ze(q[1].z), ze(q[2].z)));
        auto zfn = [&](uint32_t z) -> int64_t {
            const int e = ze(z);
            if (e == 0 || E - e >= 24) return 0;
            return (int64_t)(((z & 0x7fffff) | 0x800000) >> (E - e));
        };
        const int64_t zf[3] = { zfn(R[0].z), zfn(R[1].z), zfn(R[2].z) };
        if (p.tex && zgp) {
            // perspective: planes of u / w and v / w, u and v times the depth (1 / w), each scaled down so that it
            // stays below 2^24 (by the bit lengths of the two factors); the core divides by the depth plane per pixel
            auto bl = [](int64_t x) { x = x < 0 ? -x : x; int n = 0; while (x >> n) n++; return n; };
            int Lu = 0, Lv = 0;
            for (int i = 0; i < 3; i++) { Lu = std::max(Lu, bl(R[i].u) + bl(zf[i])); Lv = std::max(Lv, bl(R[i].v) + bl(zf[i])); }
            p.persp = true; p.shu = std::max(0, Lu - 24); p.shv = std::max(0, Lv - 24);
            plane(0, ((int64_t)R[0].u * zf[0]) >> p.shu, ((int64_t)R[1].u * zf[1]) >> p.shu, ((int64_t)R[2].u * zf[2]) >> p.shu, 0);
            plane(1, ((int64_t)R[0].v * zf[0]) >> p.shv, ((int64_t)R[1].v * zf[1]) >> p.shv, ((int64_t)R[2].v * zf[2]) >> p.shv, 0);
        } else if (p.tex) {
            // filtered: half a texel back
            plane(0, R[0].u, R[1].u, R[2].u, p.bil ? 0xffff8000u : 0);
            plane(1, R[0].v, R[1].v, R[2].v, p.bilv ? 0xffff8000u : 0);
        }
        if (p.grad)
            for (int k = 0; k < 4; k++)
                plane(2 + k, (int64_t)ch(R[0].col, k) << 12, (int64_t)ch(R[1].col, k) << 12, (int64_t)ch(R[2].col, k) << 12, 0x8000);
        if (p.tri) {
            // edge k runs from vertex k to the next; positive on the triangle's side. Its value at a pixel centre has
            // 2 * FB fraction bits and the core keeps 8: rounding down keeps the sign, and the steps stay whole. The
            // core's edge values are 32 bits: an edge whose steps reach 2^19 (a corner beyond about 1024 pixels) is
            // scaled down by s bits (up to 6) until they do not; the value at the first pixel is clamped to +-2^30 (the steps
            // change it by less than 2^29.2 over the screen, so its sign there stays right). The edge moves by a few
            // thousandths of a pixel at most.
            // Each edge is measured from a corner it has in range: edges 0 and 2 from corner 0 (edge 2 from its end, the
            // same numbers), edge 1 from corner 1, or corner 2 where 1 is far. Edge 1 between two far corners is
            // measured from corner 1 at their scale (the pixel's offset shifted down, the value fs bits less down). An
            // edge's two deltas are put on one scale (edge 1 with one far corner: the other delta shifted down); the
            // edge as a whole may be scaled, only its sign counts.
            const int al1 = c2 && !c1 ? fs : 0, al2 = c1 && !c2 ? fs : 0;
            const bool cf = c1 && c2;
            const int64_t ea[3] = { -dy1, (dy1 >> al1) - (dy2 >> al2), dy2 }, eb[3] = { dx1, (dx2 >> al2) - (dx1 >> al1), -dx2 };
            const int64_t ox[3] = { 0, c1 && !c2 ? dx2 : dx1, 0 }, oy[3] = { 0, c1 && !c2 ? dy2 : dy1, 0 };
            bool scaled = false;
            for (int k = 0; k < 3; k++) {
                const int64_t A = det < 0 ? -ea[k] : ea[k], B = det < 0 ? -eb[k] : eb[k];
                const bool topLeft = A > 0 || (A == 0 && B > 0);
                const int64_t A8 = A << (8 - FB), B8 = B << (8 - FB);
                const int64_t am = std::max(A8 < 0 ? -A8 : A8, B8 < 0 ? -B8 : B8);
                int s = 0;
                while ((am >> s) >= (1 << 19)) s++;
                const bool kf = k == 1 && cf;
                // (edge 1 between far corners beyond 2^23 pixels: its shift goes below zero, a left shift: 2026-12-05)
                const int64_t v = A * ((kf ? ex >> fs : ex) - ox[k]) + B * ((kf ? ey >> fs : ey) - oy[k]) - (topLeft ? 0 : 1);
                const int sh = 2 * FB - 8 + s - (kf ? fs : 0);
                int64_t r = sh >= 0 ? v >> sh : v * ((int64_t)1 << -sh);
                r = std::max<int64_t>(-(1 << 30), std::min<int64_t>(1 << 30, r));
                // a scaled edge's steps rounded up (2026-12-05): the walk goes only right and down from the first
                // pixel, so each edge errs outward and two neighbours sharing it overlap by a unit a pixel instead of
                // cracking apart (floored, the negated steps of the shared edge summed to -1 a pixel)
                p.ddx[6 + k] = (int32_t)((A8 + ((1 << s) - 1)) >> s);
                p.ddy[6 + k] = (int32_t)((B8 + ((1 << s) - 1)) >> s);
                p.ref[6 + k] = (int32_t)r;
                scaled |= s != 0;
            }
            nScaled += scaled;
            nTri++;
            // a triangle whose corners' depths differ: depth per pixel. The depths as integers on the largest one's
            // scale (its mantissa: 24 bits), a plane like the colours', no rounding bias; a depth below zero is zero
            // A sliver's depth can change faster than the steps hold (2^25 a pixel, an eighth of the scale): its steps
            // saturated and its depth came out far too near away from its first corner (slivers at a horizon,
            // 2026-12-04: dots of what lies behind through the opaque plane in front of them). While a step saturates, the
            // divisor doubles (the steps halve, rounded to nearest), the first corner's depth halves (down), the scale
            // goes one up and a perspective triangle's shu and shv one down (u / w over the depth comes out the same);
            // not past a divisor of 2^49, a scale of 255 or a shift of 0. The list builder then writes beat 3 again.
            if (zgp) {
                p.zg = true; p.zexp = E;
                for (int k = 0; k < 3; k++) if (!(q[k].z >> 31)) p.zmax = std::max(p.zmax, (uint32_t)q[k].z);
                p.zmin = 0x7f7fffffu; for (int k = 0; k < 3; k++) p.zmin = std::min(p.zmin, (q[k].z >> 31) ? 0u : (uint32_t)q[k].z);
                const int nc = nClamped;
                plane(9, zf[0], zf[1], zf[2], 0);
                if (nClamped != nc) {
                    const int64_t da1 = zf[1] - zf[0], da2 = zf[2] - zf[0];
                    const int64_t nx = ((da1 * dy2) >> (c1 ? fs : 0)) - ((da2 * dy1) >> (c2 ? fs : 0));
                    const int64_t ny = ((da2 * dx1) >> (c2 ? fs : 0)) - ((da1 * dx2) >> (c1 ? fs : 0));
                    const int64_t ad = det < 0 ? -det : det;
                    int s = 0;
                    bool sat = true;
                    while (sat && !((ad << s) >> 49) && E + s != 255 && !(p.persp && (p.shu == 0 || p.shv == 0))) {
                        s++;
                        if (p.persp) { p.shu--; p.shv--; }
                        const int nc1 = nClamped;
                        p.ddx[9] = divr((__int128)nx * ((int64_t)16 << FB), det * ((int64_t)1 << s));
                        p.ddy[9] = divr((__int128)ny * ((int64_t)16 << FB), det * ((int64_t)1 << s));
                        p.ref[9] = (int32_t)((uint32_t)((zf[0] >> s) << 4)
                                 + (uint32_t)(((int64_t)p.ddx[9] * ex + (int64_t)p.ddy[9] * ey + (1 << (FB - 1))) >> FB));
                        sat = nClamped != nc1;
                    }
                    p.zexp = E + s;
                    p.zsat = sat;
                    zRescaled = s != 0;
                    nZscaled += zRescaled;
                }
            }
            // (debug: LBDBG=x,y prints every far triangle whose box holds that pixel: corners, scale, the planes there)
            if (far) if (const char* dbg = getenv("LBDBG")) {
                int px = -1, py = -1;
                if (sscanf(dbg, "%d,%d", &px, &py) == 2 && px >= p.x0 && px <= p.x1 && py >= p.y0 && py <= p.y1) {
                    auto at = [&](int k) { return (int64_t)p.ref[k] + (int64_t)p.ddx[k] * (px - p.x0) + (int64_t)p.ddy[k] * (py - p.y0); };
                    printf("far tri: rot %d fs %d c1 %d c2 %d det %lld", rot, fs, c1, c2, (long long)det);
                    for (int i = 0; i < 3; i++)
                        printf(" | R%d x %.1f y %.1f%s z %08x u %d v %d", i, isFar(R[i]) && R[i].sx ? (double)R[i].fx * std::ldexp(1.0, R[i].sx - 141) : R[i].x / (double)(1 << FB),
                               isFar(R[i]) && R[i].sy ? (double)R[i].fy * std::ldexp(1.0, R[i].sy - 141) : R[i].y / (double)(1 << FB), isFar(R[i]) ? " far" : "", R[i].z, R[i].u, R[i].v);
                    printf("\n   d1 (%lld,%lld) d2 (%lld,%lld) E %d zf %lld %lld %lld; at (%d,%d): depth %lld (ddx %d ddy %d)", (long long)dx1, (long long)dy1,
                           (long long)dx2, (long long)dy2, E, (long long)zf[0], (long long)zf[1], (long long)zf[2], px, py, (long long)at(9), p.ddx[9], p.ddy[9]);
                    if (p.persp) printf(" u/w %lld v/w %lld (shu %d shv %d) -> u %.2f v %.2f", (long long)at(0), (long long)at(1), p.shu, p.shv,
                                        (double)at(0) / at(9) * std::ldexp(1.0, p.shu) / 256.0, (double)at(1) / at(9) * std::ldexp(1.0, p.shv) / 256.0);
                    printf("\n   edges at it:");
                    for (int k = 6; k < 9; k++)
                        printf(" %lld (ref %d ddx %d ddy %d)", (long long)((int64_t)(int32_t)((uint32_t)p.ref[k] + (uint32_t)(px - p.x0) * (uint32_t)p.ddx[k] + (uint32_t)(py - p.y0) * (uint32_t)p.ddy[k])),
                               p.ref[k], p.ddx[k], p.ddy[k]);
                    printf("\n");
                }
            }
        } else nRect++;

        cGrad += p.grad;
        if (list >= 0 && list < 8) nList[list]++;
        // the record, then an entry in every tile the bounding box touches
        std::vector<uint64_t> b;
        packRecord(p, b);
        const uint32_t addr = recPtr;
        for (size_t i = 0; i < b.size(); i++) put(addr + (uint32_t)i, b[i]);
        if (zRescaled) put(addr + 3, b[3]);     // the list builder writes beat 3 again after the depth's words
        // A triangle whose bounding box is within 2 x 2 pixels and holds no pixel centre it covers draws nothing (the
        // tile core tests the same edge values): it gets no entries, and the next record takes its place. A distant
        // model is mostly such triangles: Demolish Fist's helicopter in its intro wanted up to 1,349 entries of one
        // tile (the sky after it was dropped: a black box), of which 744 are these.
        if (p.tri && p.x1 - p.x0 <= 1 && p.y1 - p.y0 <= 1) {
            bool any = false;
            for (int j = 0; j <= p.y1 - p.y0; j++)
                for (int i = 0; i <= p.x1 - p.x0; i++) {
                    bool in = true;
                    for (int k = 6; k < 9; k++)
                        if ((int64_t)p.ref[k] + (int64_t)i * p.ddx[k] + (int64_t)j * p.ddy[k] < 0) in = false;
                    any |= in;
                }
            if (!any) { nSubpix++; return; }
        }
        recPtr += (uint32_t)b.size();
        // an opaque entry: its nearest depth, and bit 61 where the game's order counts (aw2d_core.sv sorts them)
        const bool ord = !tr && !((p.zmode == 4 || p.zmode == 6) && !p.nozw);
        const uint64_t e = (!tr && p.zg ? (p.zsat || zRescaled ? 0x7f7fffffu : p.zmax) : p.depth) | (uint64_t)addr << 32 | (uint64_t)b.size() << 56 | (uint64_t)ord << 61;
        for (int ty = p.y0 >> 5; ty <= p.y1 >> 5; ty++)
            for (int tx = p.x0 >> 5; tx <= p.x1 >> 5; tx++) {
                const int t = ty * TW + tx;
                if (guc >= 2 && (guc & 1) == (int)(tx >= gx0 && tx <= gx1 && ty >= gy0 && ty <= gy1)) { nUclip++; continue; }
                want[t]++;
                if (nop[t] + ntr[t] >= 1535) { nDropped++; continue; }
                // a translucent triangle with a depth plane is sorted per tile by the plane's value at the tile's
                // middle (wherever the triangle lies in it), kept within its corners' depths (2026-12-11; see aw2d_lb.sv)
                if (tr && p.zg) {
                    const int64_t zp = (int64_t)p.ref[9] + (int64_t)(tx * 32 + 16 - p.x0) * p.ddx[9] + (int64_t)(ty * 32 + 16 - p.y0) * p.ddy[9];
                    const uint32_t f = zp <= 0 ? 0 : zfloat(p.zexp, (int32_t)std::min<int64_t>(zp, 0x7fffffff));
                    put(entBase + t * 1536 + 1535 - ntr[t]++, std::max(p.zmin, std::min(f, p.zmax)) | (uint64_t)addr << 32 | (uint64_t)b.size() << 56);
                } else
                if (tr) put(entBase + t * 1536 + 1535 - ntr[t]++, e);
                else put(entBase + t * 1536 + nop[t]++, e);
                nEntries++;
            }
        prims.push_back(p);
        primAddr.push_back(addr);
    }
};

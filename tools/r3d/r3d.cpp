// r3d.cpp: what a lean 3D tile renderer would make of a captured frame (../work/awprof/tool frame dumps, AWD2), as a study for
// the games the 2D renderer cannot draw. A software renderer in floating point with MAME's feature set (no modifier
// volumes, the largest mip level, colours affine, textures perspective-correct; fog with -fog), and two ways to order
// the translucent polygons:
//   pixel   per pixel, far to near (the chip's auto-sort): a tile renderer would need several passes ("peeling")
//   tri     per triangle by its first vertex's depth, as the 2D renderer sorts its entries
// It also counts what a tile renderer drawing a pixel a clock would walk per 480i field.
//
// usage: r3d <frame.bin> <out.ppm> [-sort pixel|tri] [-point] [-stats] [-fixed zbits,rbits] [-fog]
//   -point: one texel everywhere (else bilinear where the game asks)
//   -fog:   table and per-vertex fog, from the frame's registers (see fogValue)
//   -pcol:  Gouraud colours perspective-correct, as Flycast draws them (MAME's and the default are affine)
//   -mip pixel|tri: mipmapped textures drawn from the level of detail of each pixel (as a GPU, and Flycast with it),
//           or of each triangle at its centroid; the default is the largest level only, as MAME
//   -fixed: depth and the perspective divide as a tile renderer would compute them, to choose their widths. Depth
//           (1 / w), u / w and v / w are planes in block floating point: per triangle, each has the exponent of its
//           largest vertex value and zbits + 8 bits below it, and is stepped from the bounding box's corner in exact
//           integer arithmetic. Depth is then kept (tested and stored) as a float with zbits mantissa bits; u and v
//           are u / w and v / w times a reciprocal of 1 / w with rbits bits. Colours stay in floating point.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static const int W = 640, H = 480;
static int prbX = -1, prbY = -1;
struct Strip { uint32_t pcw, isp, tsp, tcw, tileclip, first, count; };
struct Vert { float x, y, z; uint8_t col[4], spc[4]; float u, v; };
static std::vector<uint8_t> vram;
static uint32_t pal[1024];
static int palCtrl;

// ------------------------------------------------------------------ textures (as the 2D renderer's model)
static uint32_t expand(uint16_t t, int f)
{
    auto r5 = [](int v) { return (v << 3) | (v >> 2); };
    if (f == 0) return ((t & 0x8000) ? 0xff000000u : 0) | (r5((t >> 10) & 31) << 16) | (r5((t >> 5) & 31) << 8) | r5(t & 31);
    if (f == 1) { int g = (t >> 5) & 63; return 0xff000000u | (r5(t >> 11) << 16) | (((g << 2) | (g >> 4)) << 8) | r5(t & 31); }
    int a = t >> 12, r = (t >> 8) & 15, g = (t >> 4) & 15, b = t & 15;
    return (uint32_t)(a * 17) << 24 | (r * 17) << 16 | (g * 17) << 8 | (b * 17);
}
static uint32_t twiddle(int u, int v, int nu, int nv)
{
    int m = std::min(nu, nv);
    uint32_t r = 0;
    for (int i = 0; i < 10; i++) {
        if (i < m) { r |= ((v >> i) & 1u) << (2 * i); r |= ((u >> i) & 1u) << (2 * i + 1); }
        else if (i < nu) r |= ((u >> i) & 1u) << (m + i);
        else if (i < nv) r |= ((v >> i) & 1u) << (m + i);
    }
    return r;
}
static int wrapc(int c, int s, bool clamp, bool flip)
{
    int size = 8 << s, mask = size - 1;
    if (clamp) return c < 0 ? 0 : c >= size ? mask : c;
    int t = c & mask;
    if (flip && (c & size)) t = ~c & mask;
    return t;
}
static uint16_t rd16(uint32_t a) { a &= 0x7ffffe; return vram[a] | (vram[a + 1] << 8); }
struct Tex {
    bool on, vq, twid, clampu, clampv, flipu, flipv; int fmt, su, sv, palsel; uint32_t addr, mipofs;
    int lg = -1;            // -mip: the level drawn, 1 << lg texels square (else the size from su, sv)
    uint32_t mipnib = 0;    // -mip, 4-bit textures: the level's offset in nibbles (levels start mid-byte)
};
static uint32_t texel(const Tex& t, int ui, int vi)
{
    int nu = t.lg >= 0 ? t.lg : t.su + 3, nv = t.lg >= 0 ? t.lg : t.sv + 3;
    int tu, tv;
    if (t.lg >= 0) {        // the same wrap, clamp and flip for any power-of-two size
        auto wr = [](int c, int n, bool clamp, bool flip) {
            int size = 1 << n, mask = size - 1;
            if (clamp) return c < 0 ? 0 : c >= size ? mask : c;
            int r = c & mask;
            if (flip && (c & size)) r = ~c & mask;
            return r;
        };
        tu = wr(ui, nu, t.clampu, t.flipu); tv = wr(vi, nv, t.clampv, t.flipv);
    } else { tu = wrapc(ui, t.su, t.clampu, t.flipu); tv = wrapc(vi, t.sv, t.clampv, t.flipv); }
    uint32_t idx = t.twid ? twiddle(tu, tv, nu, nv) : ((uint32_t)tv << nu) | tu;
    uint32_t base = ((t.addr << 3) + t.mipofs) & 0x7fffff;     // the texels (VQ: the codes) of the level
    bool pal4 = t.fmt == 5, pal8 = t.fmt == 6;
    uint16_t d;
    if (t.vq) {
        int code = vram[(base + 2048 + (nu > 0 ? twiddle(tu >> 1, tv >> 1, nu - 1, nv - 1) : 0)) & 0x7fffff];
        d = rd16((t.addr << 3) + code * 8 + (((tu & 1) << 1) | (tv & 1)) * 2);
    } else if (pal4) { idx += t.mipnib; d = vram[(base + (idx >> 1)) & 0x7fffff]; }
    else if (pal8) d = vram[(base + idx) & 0x7fffff];
    else d = rd16(base + idx * 2);
    if (pal4 || pal8) {
        int n = (idx & 1) ? (d >> 4) & 15 : d & 15;
        uint32_t e = pal[pal4 ? (t.palsel << 4) | n : ((t.palsel >> 4) << 8) | (d & 255)];
        return palCtrl == 3 ? e : expand((uint16_t)e, palCtrl);
    }
    return expand(d, t.fmt & 3);
}
static uint32_t sample(const Tex& t, float u, float v, bool bil)
{
    if (!bil) return texel(t, (int)floorf(u), (int)floorf(v));
    float fu = u - 0.5f, fv = v - 0.5f;
    int u0 = (int)floorf(fu), v0 = (int)floorf(fv);
    int wu = (int)((fu - u0) * 256), wv = (int)((fv - v0) * 256);
    uint32_t a = texel(t, u0, v0), b = texel(t, u0 + 1, v0), c = texel(t, u0, v0 + 1), d = texel(t, u0 + 1, v0 + 1), r = 0;
    for (int k = 0; k < 4; k++) {
        int A = (a >> 8 * k) & 255, B = (b >> 8 * k) & 255, C = (c >> 8 * k) & 255, D = (d >> 8 * k) & 255;
        int h0 = A * (256 - wu) + B * wu, h1 = C * (256 - wu) + D * wu;
        r |= (uint32_t)((h0 * (256 - wv) + h1 * wv + 32768) >> 16) << 8 * k;
    }
    return r;
}

// ------------------------------------------------------------------ pixels
static int mul8(int x, int f) { return ((x * (f + (f >> 7))) >> 8) & 255; }
static int add8(int a, int b) { return std::min(255, a + b); }
static int factor(int f, int other, int sa, int da)
{
    switch (f) { case 0: return 0; case 1: return 255; case 2: return other; case 3: return 255 - other;
                 case 4: return sa; case 5: return 255 - sa; case 6: return da; default: return 255 - da; }
}
struct Frag { float z; uint32_t argb; int src, dst; uint32_t order; };
struct Tri {
    Vert v[3];
    uint32_t pcw, isp, tsp, tcw;
    uint32_t tileclip;                  // Flycast's: mode << 28, first x, last x << 6, first y << 12, last y << 17 (tiles)
    int list;
    uint32_t order;
};
// user clipping by tiles (2026-12-16): mode 2 draws only in the rectangle's tiles, 3 only outside them
static bool clipped(uint32_t tc, int x, int y)
{
    const uint32_t m = tc >> 28;
    if (m < 2) return false;
    const int tx = x >> 5, ty = y >> 5;
    const bool in = tx >= (int)(tc & 63) && tx <= (int)((tc >> 6) & 63) && ty >= (int)((tc >> 12) & 31) && ty <= (int)((tc >> 17) & 31);
    return (m & 1) == (uint32_t)in;
}
static bool pointOnly;
static int mipMode;                     // -mip: 0 the largest level (as MAME), 1 a level per pixel, 2 one per triangle
static float pixLod;                    // log2 of texels per pixel at this pixel (or the triangle's), largest level
// Offset of the mip level 1 << lg texels square from the texture's start: bytes for 16-bit (kind 0) and 8-bit (1)
// texels, nibbles for 4-bit (2), code bytes for VQ (3). The smallest level comes first.
static uint32_t mipOffset(int kind, int lg)
{
    if (lg == 0) return kind == 0 ? 6 : kind == 3 ? 0 : 3;
    uint32_t off = kind == 0 ? 8 : kind == 3 ? 1 : 4;
    for (uint32_t s = 2; s < (1u << lg); s <<= 1) off += kind == 0 ? s * s * 2 : kind == 3 ? (s / 2) * (s / 2) : s * s;
    return off;
}
static bool perspCol;                  // -pcol: colours perspective-correct (as Flycast), not affine (as MAME)
static int zBits, rBits;               // -fixed: mantissa bits of depth and of the reciprocal; 0: floating point
static const int GUARD = 8;             // extra bits a plane's value and steps carry below its kept bits

// a float with only `bits` mantissa bits (truncated); bits = 0 leaves it alone
static double keep(double v, int bits)
{
    if (bits <= 0 || v == 0 || !std::isfinite(v)) return v;
    int e;
    double m = frexp(v, &e);                    // v = m * 2^e, 0.5 <= |m| < 1
    double s = ldexp(1.0, bits);
    return ldexp(std::trunc(m * s) / s, e);
}
// A plane a * x + b * y + c in block floating point: integers scaled by 2^(bits + GUARD - e), e the exponent of
// the largest of the three vertex values; the value at (x0, y0) and the steps are rounded once, then stepped
// exactly. Gives the value at pixel (x0 + dx, y0 + dy).
struct Plane { int64_t v0, sx, sy; int sh; };
static Plane makePlane(const float val[3], const Vert* v, int x0, int y0, int bits)
{
    double vx[3], vy[3];
    for (int k = 0; k < 3; k++) { vx[k] = v[k].x; vy[k] = v[k].y; }
    double det = (vx[1] - vx[0]) * (vy[2] - vy[0]) - (vx[2] - vx[0]) * (vy[1] - vy[0]);
    double a = ((val[1] - val[0]) * (vy[2] - vy[0]) - (val[2] - val[0]) * (vy[1] - vy[0])) / det;
    double b = ((vx[1] - vx[0]) * (val[2] - val[0]) - (vx[2] - vx[0]) * (val[1] - val[0])) / det;
    double c0 = val[0] + a * (x0 + 0.5 - vx[0]) + b * (y0 + 0.5 - vy[0]);
    double mx = std::max({ fabs((double)val[0]), fabs((double)val[1]), fabs((double)val[2]) });
    int e = 0;
    if (mx > 0) frexp(mx, &e);
    Plane p;
    p.sh = bits + GUARD - e;
    double s = ldexp(1.0, p.sh);
    p.v0 = llround(c0 * s); p.sx = llround(a * s); p.sy = llround(b * s);
    return p;
}
static double planeAt(const Plane& p, int dx, int dy)
{
    return ldexp((double)(p.v0 + p.sx * dx + p.sy * dy), -p.sh);
}
// -fixed: depth, u and v of the pixel being shaded, as the hardware would give them
static bool fxOn;
static double fxZ, fxU, fxV;

// -fog: the chip's fog as Flycast draws it (TSP bits 23:22: 0 table, 1 per vertex, 2 none, 3 table mode 2). The
// table's index is FOG_DENSITY times 1 / w, clamped to [1, 256): its exponent (3 bits) and the first 4 bits of its
// mantissa pick one of 128 entries, the next 8 bits weigh the entry's two bytes (byte 1 at 0, byte 0 at 1).
static bool fogOn;
static uint32_t fogColRam, fogColVert, fogTable[128];
static float fogDensity;
static float pixZ;                      // 1 / w of the pixel being shaded
static int fogValue(float iw)
{
    float z = std::min(std::max(fogDensity * iw, 1.0f), 255.9999f);
    int e;
    float m = frexpf(z, &e);            // z = m * 2^e, 0.5 <= m < 1: exponent e - 1, mantissa 2m - 1
    int mant = (int)((2 * m - 1) * 4096);   // 12 bits
    int idx = (e - 1) * 16 + (mant >> 8), fr = mant & 255;
    int b0 = fogTable[idx] & 255, b1 = (fogTable[idx] >> 8) & 255;
    return (b1 * (256 - fr) + b0 * fr) >> 8;
}

// colour of a fragment of triangle t at the pixel centre (px, py), with barycentrics l0..l2 (screen space)
static uint32_t shade(const Tri& t, float l0, float l1, float l2)
{
    const Vert* v = t.v;
    const bool tex = (t.pcw >> 3) & 1, gour = (t.pcw >> 1) & 1, ofs = tex && ((t.pcw >> 2) & 1);
    const bool usea = (t.tsp >> 20) & 1, igna = (t.tsp >> 19) & 1;
    const int shade = (t.tsp >> 6) & 3;
    float col[4], oc[4];
    const float w0 = perspCol ? l0 * v[0].z : l0, w1 = perspCol ? l1 * v[1].z : l1, w2 = perspCol ? l2 * v[2].z : l2;
    const float ws = w0 + w1 + w2;
    for (int k = 0; k < 4; k++) {
        if (gour && perspCol && ws != 0) {
            col[k] = (w0 * v[0].col[k] + w1 * v[1].col[k] + w2 * v[2].col[k]) / ws;
            oc[k] = (w0 * v[0].spc[k] + w1 * v[1].spc[k] + w2 * v[2].spc[k]) / ws;
        }
        else if (gour) { col[k] = l0 * v[0].col[k] + l1 * v[1].col[k] + l2 * v[2].col[k]; oc[k] = l0 * v[0].spc[k] + l1 * v[1].spc[k] + l2 * v[2].spc[k]; }
        else { col[k] = v[2].col[k]; oc[k] = v[2].spc[k]; }
    }
    int c[4] = { (int)col[2], (int)col[1], (int)col[0], usea ? (int)col[3] : 255 };     // b g r a
    const int fogCtl = fogOn ? (t.tsp >> 22) & 3 : 2;
    if (fogCtl == 3) {          // table mode 2: the base colour is the fog colour, its alpha the table's value
        c[0] = fogColRam & 255; c[1] = (fogColRam >> 8) & 255; c[2] = (fogColRam >> 16) & 255; c[3] = fogValue(pixZ);
    }
    int s[4];
    if (!tex) for (int k = 0; k < 4; k++) s[k] = std::max(0, std::min(255, c[k]));
    else {
        Tex x{};
        x.on = true; x.fmt = (t.tcw >> 27) & 7; x.vq = (t.tcw >> 30) & 1;
        bool pal = x.fmt == 5 || x.fmt == 6, mip = t.tcw >> 31;
        x.twid = pal || mip || !((t.tcw >> 26) & 1);
        x.palsel = (t.tcw >> 21) & 63; x.addr = t.tcw & 0x1fffff;
        x.su = (t.tsp >> 3) & 7; x.sv = t.tsp & 7;
        x.clampu = (t.tsp >> 16) & 1; x.clampv = (t.tsp >> 15) & 1; x.flipu = (t.tsp >> 18) & 1; x.flipv = (t.tsp >> 17) & 1;
        if (mip) {          // the largest level follows the smaller ones (MAME's offsets, in bytes)
            static const uint32_t o48[8] = { 0x00018, 0x00058, 0x00158, 0x00558, 0x01558, 0x05558, 0x15558, 0x55558 };
            static const uint32_t onp[8] = { 0x00030, 0x000B0, 0x002B0, 0x00AB0, 0x02AB0, 0x0AAB0, 0x2AAB0, 0xAAAB0 };
            static const uint32_t ovq[8] = { 0x00006, 0x00016, 0x00056, 0x00156, 0x00556, 0x01556, 0x05556, 0x15556 };
            x.sv = x.su;    // mipmapped textures are square
            x.mipofs = x.vq ? ovq[x.su] : x.fmt == 5 ? o48[x.su] >> 1 : x.fmt == 6 ? o48[x.su] : onp[x.su];
        }
        // perspective: u / w, v / w and 1 / w are linear in screen space (z is 1 / w)
        float iw = l0 * v[0].z + l1 * v[1].z + l2 * v[2].z;
        float uw = l0 * v[0].u * v[0].z + l1 * v[1].u * v[1].z + l2 * v[2].u * v[2].z;
        float vw = l0 * v[0].v * v[0].z + l1 * v[1].v * v[1].z + l2 * v[2].v * v[2].z;
        float u = iw != 0 ? uw / iw : 0, vv = iw != 0 ? vw / iw : 0;
        if (fxOn) { u = (float)fxU; vv = (float)fxV; }
        const bool bil = !pointOnly && ((t.tsp >> 13) & 3) != 0;
        uint32_t tx;
        if (mip && mipMode != 0) {      // the level for this pixel (or triangle), with the D adjust's bias as Flycast
            static const float bias[16] = { 0, -4, -2, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
            const int maxlg = x.su + 3;
            const float lam = pixLod + bias[(t.tsp >> 8) & 15];
            const int lvl = lam <= 0.5f ? 0 : std::min(maxlg, (int)ceilf(lam + 0.5f) - 1);
            x.lg = maxlg - lvl;
            const int kind = x.vq ? 3 : x.fmt == 5 ? 2 : x.fmt == 6 ? 1 : 0;
            const uint32_t off = mipOffset(kind, x.lg);
            if (kind == 2) { x.mipofs = 0; x.mipnib = off; } else x.mipofs = off;
            tx = sample(x, u * (1 << x.lg), vv * (1 << x.lg), bil);
        } else tx = sample(x, u * (8 << x.su), vv * (8 << x.sv), bil);
        int ta = igna ? 255 : tx >> 24;
        s[3] = shade == 3 ? mul8(ta, std::max(0, std::min(255, c[3]))) : shade == 2 ? ta : ta;
        for (int k = 0; k < 3; k++) {
            int tc = (tx >> 8 * k) & 255;
            s[k] = shade == 0 ? tc : mul8(tc, std::max(0, std::min(255, c[k])));
        }
        if (ofs) { int o[3] = { (int)oc[2], (int)oc[1], (int)oc[0] }; for (int k = 0; k < 3; k++) s[k] = add8(s[k], std::max(0, std::min(255, o[k]))); }
    }
    if (fogCtl == 0 || (fogCtl == 1 && ofs)) {     // table fog, or per vertex by the offset colour's alpha
        const int f = fogCtl == 0 ? fogValue(pixZ) : std::max(0, std::min(255, (int)oc[3]));
        const uint32_t fc = fogCtl == 0 ? fogColRam : fogColVert;
        for (int k = 0; k < 3; k++) s[k] = add8(mul8(s[k], 255 - f), mul8((fc >> 8 * k) & 255, f));
    }
    return (uint32_t)s[3] << 24 | s[2] << 16 | s[1] << 8 | s[0];
}
static uint32_t blend(uint32_t s, uint32_t d, int src, int dst)
{
    int sa = s >> 24, da = d >> 24;
    uint32_t r = 0;
    for (int k = 0; k < 4; k++) {
        int sc = (s >> 8 * k) & 255, dc = (d >> 8 * k) & 255;
        r |= (uint32_t)add8(mul8(sc, factor(src, dc, sa, da)), mul8(dc, factor(dst, sc, sa, da))) << 8 * k;
    }
    return r;
}

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: r3d <frame.bin> <out.ppm> [-sort pixel|tri] [-point] [-stats]\n"); return 2; }
    bool sortPixel = true, stats = false;
    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "-sort")) sortPixel = strcmp(argv[++i], "tri") != 0;
        else if (!strcmp(argv[i], "-point")) pointOnly = true;
        else if (!strcmp(argv[i], "-stats")) stats = true;
        else if (!strcmp(argv[i], "-fixed")) { fxOn = sscanf(argv[++i], "%d,%d", &zBits, &rBits) == 2; }
        else if (!strcmp(argv[i], "-fog")) fogOn = true;
        else if (!strcmp(argv[i], "-pcol")) perspCol = true;
        else if (!strcmp(argv[i], "-mip")) { const char *m = argv[++i]; mipMode = !strcmp(m, "pixel") ? 1 : !strcmp(m, "tri") ? 2 : 0; }
    }
    {   // the level offsets must give MAME's offsets of the largest level
        static const uint32_t o48[8] = { 0x00018, 0x00058, 0x00158, 0x00558, 0x01558, 0x05558, 0x15558, 0x55558 };
        static const uint32_t onp[8] = { 0x00030, 0x000B0, 0x002B0, 0x00AB0, 0x02AB0, 0x0AAB0, 0x2AAB0, 0xAAAB0 };
        static const uint32_t ovq[8] = { 0x00006, 0x00016, 0x00056, 0x00156, 0x00556, 0x01556, 0x05556, 0x15556 };
        for (int s = 0; s < 8; s++)
            if (mipOffset(0, s + 3) != onp[s] || mipOffset(1, s + 3) != o48[s] || mipOffset(2, s + 3) != o48[s]
                || mipOffset(3, s + 3) != ovq[s]) { fprintf(stderr, "mip offsets wrong at size %d\n", 8 << s); return 2; }
    }
    if (getenv("R3D_PROBE")) sscanf(getenv("R3D_PROBE"), "%d,%d", &prbX, &prbY);
    FILE *f = fopen(argv[1], "rb");
    uint32_t head[11];
    if (!f || fread(head, 4, 11, f) != 11 || (head[0] != 0x31445741 && head[0] != 0x32445741)) { fprintf(stderr, "not a frame dump\n"); return 2; }
    if (fread(pal, 4, 1024, f) != 1024) return 2;
    palCtrl = head[4] & 3;
    std::vector<Strip> strips(head[6] + head[7] + head[8]);
    std::vector<Vert> verts(head[9]);
    if (fread(strips.data(), sizeof(Strip), strips.size(), f) != strips.size()) return 2;
    if (fread(verts.data(), sizeof(Vert), verts.size(), f) != verts.size()) return 2;
    vram.assign(8 << 20, 0);
    if (fread(vram.data(), 1, std::min<size_t>(head[10], vram.size()), f) == 0) return 2;
    if (head[10] > vram.size()) fseek(f, head[10] - vram.size(), SEEK_CUR);
    {   // the chip's registers (AWD2): the fog's
        uint32_t n = 0;
        std::vector<uint8_t> regs;
        if (fread(&n, 4, 1, f) == 1 && n >= 0x400 && n <= 0x10000) {
            regs.resize(n);
            if (fread(regs.data(), 1, n, f) != n) regs.clear();
        }
        auto reg = [&](uint32_t a) { uint32_t v; memcpy(&v, &regs[a], 4); return v; };
        if (regs.empty()) fogOn = false;
        else {
            fogColRam = reg(0xb0) & 0xffffff; fogColVert = reg(0xb4) & 0xffffff;
            const uint32_t d = reg(0xb8);
            fogDensity = ldexpf((float)((d >> 8) & 255) / 128.0f, (int8_t)(d & 255));
            for (int i = 0; i < 128; i++) fogTable[i] = reg(0x200 + 4 * i);
        }
    }
    fclose(f);

    // triangles; the first opaque strip is the background plane
    std::vector<Tri> tris;
    uint32_t bg = 0; float bgz = 0;
    size_t si = 0;
    for (int list = 0; list < 3; list++)
        for (uint32_t n = 0; n < head[6 + list]; n++, si++) {
            const Strip& s = strips[si];
            if (s.count < 3 || s.first + s.count > verts.size()) continue;
            if (list == 0 && n == 0) {
                const Vert& b = verts[s.first];
                bg = 0xff000000u | b.col[0] << 16 | b.col[1] << 8 | b.col[2]; bgz = b.z;
                continue;
            }
            for (uint32_t i = 0; i + 2 < s.count; i++) {
                Tri t;
                for (int k = 0; k < 3; k++) t.v[k] = verts[s.first + i + k];
                t.pcw = s.pcw; t.isp = s.isp; t.tsp = s.tsp; t.tcw = s.tcw; t.tileclip = s.tileclip; t.list = list; t.order = (uint32_t)tris.size();
                tris.push_back(t);
            }
        }

    // rasterise: opaque and punch-through with a depth buffer (the games' depth test is >=), translucent fragments kept
    std::vector<uint32_t> col(W * H, bg);
    std::vector<float> zb(W * H, fxOn ? (float)keep(bgz, zBits) : bgz);
    std::vector<std::vector<Frag>> fr(W * H);
    uint64_t walkBox = 0, covered[3] = { 0, 0, 0 }, entries = 0;
    for (int pass = 0; pass < 2; pass++)
        for (const Tri& t : tris) {
            const bool tr = t.list == 2;
            if ((pass == 0) == tr) continue;
            const Vert* v = t.v;
            float area = (v[1].x - v[0].x) * (v[2].y - v[0].y) - (v[2].x - v[0].x) * (v[1].y - v[0].y);
            if (area == 0 || !std::isfinite(area)) continue;
            float xl = std::min({ v[0].x, v[1].x, v[2].x }), xh = std::max({ v[0].x, v[1].x, v[2].x });
            float yl = std::min({ v[0].y, v[1].y, v[2].y }), yh = std::max({ v[0].y, v[1].y, v[2].y });
            int x0 = std::max(0, (int)ceilf(xl - 0.5f)), x1 = std::min(W - 1, (int)ceilf(xh - 0.5f) - 1);
            int y0 = std::max(0, (int)ceilf(yl - 0.5f)), y1 = std::min(H - 1, (int)ceilf(yh - 0.5f) - 1);
            if (x0 > x1 || y0 > y1) continue;
            // what a tile renderer walks: the bounding box in each tile it touches, one field's lines
            for (int ty = y0 >> 5; ty <= y1 >> 5; ty++)
                for (int tx = x0 >> 5; tx <= x1 >> 5; tx++) {
                    int a = std::max(x0, tx * 32), b = std::min(x1, tx * 32 + 31), c = std::max(y0, ty * 32), d = std::min(y1, ty * 32 + 31);
                    walkBox += (uint64_t)(b - a + 1) * (d - c + 1);
                    entries++;
                }
            const int zm = t.isp >> 29;
            // -mip: u / w, v / w and 1 / w as planes, for the derivatives of u and v (in texels of the largest level)
            double lp[3][3] = {};               // [1/w, u/w, v/w][a, b, c]: value = a x + b y + c at pixel centres
            const bool mipTri = mipMode != 0 && ((t.pcw >> 3) & 1) && (t.tcw >> 31);
            auto lodAt = [&](double px, double py) {
                const double iw = lp[0][0] * px + lp[0][1] * py + lp[0][2];
                if (iw == 0) return 0.0f;
                const double uu = (lp[1][0] * px + lp[1][1] * py + lp[1][2]) / iw;
                const double vv = (lp[2][0] * px + lp[2][1] * py + lp[2][2]) / iw;
                const double s = 8 << ((t.tsp >> 3) & 7);
                const double dux = (lp[1][0] - uu * lp[0][0]) / iw * s, duy = (lp[1][1] - uu * lp[0][1]) / iw * s;
                const double dvx = (lp[2][0] - vv * lp[0][0]) / iw * s, dvy = (lp[2][1] - vv * lp[0][1]) / iw * s;
                const double rho = std::max(std::sqrt(dux * dux + dvx * dvx), std::sqrt(duy * duy + dvy * dvy));
                return rho > 0 ? (float)std::log2(rho) : -100.0f;
            };
            if (mipTri) {
                const double det = (double)(v[1].x - v[0].x) * (v[2].y - v[0].y) - (double)(v[2].x - v[0].x) * (v[1].y - v[0].y);
                for (int k = 0; k < 3; k++) {
                    double f[3];
                    for (int j = 0; j < 3; j++) f[j] = k == 0 ? v[j].z : k == 1 ? (double)v[j].u * v[j].z : (double)v[j].v * v[j].z;
                    const double a = ((f[1] - f[0]) * (v[2].y - v[0].y) - (f[2] - f[0]) * (v[1].y - v[0].y)) / det;
                    const double b = ((v[1].x - v[0].x) * (f[2] - f[0]) - (v[2].x - v[0].x) * (f[1] - f[0])) / det;
                    lp[k][0] = a; lp[k][1] = b; lp[k][2] = f[0] - a * v[0].x - b * v[0].y;
                }
                if (mipMode == 2)
                    pixLod = lodAt((v[0].x + v[1].x + v[2].x) / 3.0, (v[0].y + v[1].y + v[2].y) / 3.0);
            }
            Plane pz{}, pu{}, pv{};
            if (fxOn) {
                float zv[3], uv[3], vv[3];
                for (int k = 0; k < 3; k++) { zv[k] = v[k].z; uv[k] = v[k].u * v[k].z; vv[k] = v[k].v * v[k].z; }
                pz = makePlane(zv, v, x0, y0, zBits);
                pu = makePlane(uv, v, x0, y0, zBits);
                pv = makePlane(vv, v, x0, y0, zBits);
            }
            for (int y = y0; y <= y1; y++)
                for (int x = x0; x <= x1; x++) {
                    float px = x + 0.5f, py = y + 0.5f;
                    float l1 = ((px - v[0].x) * (v[2].y - v[0].y) - (v[2].x - v[0].x) * (py - v[0].y)) / area;
                    float l2 = ((v[1].x - v[0].x) * (py - v[0].y) - (px - v[0].x) * (v[1].y - v[0].y)) / area;
                    float l0 = 1 - l1 - l2;
                    if (l0 < 0 || l1 < 0 || l2 < 0) continue;
                    if (clipped(t.tileclip, x, y)) continue;
                    covered[t.list]++;
                    float z = l0 * v[0].z + l1 * v[1].z + l2 * v[2].z;
                    if (fxOn) {
                        double zh = planeAt(pz, x - x0, y - y0);
                        double r = zh > 0 ? keep(1.0 / keep(zh, rBits), rBits) : 0;
                        fxU = planeAt(pu, x - x0, y - y0) * r;
                        fxV = planeAt(pv, x - x0, y - y0) * r;
                        z = (float)keep(zh, zBits);
                    }
                    pixZ = z;
                    if (mipTri && mipMode == 1) pixLod = lodAt(px, py);
                    int i = y * W + x;
                    bool pass_z;
                    switch (zm) { case 0: pass_z = false; break; case 1: pass_z = z < zb[i]; break; case 2: pass_z = z == zb[i]; break;
                                  case 3: pass_z = z <= zb[i]; break; case 4: pass_z = z > zb[i]; break; case 5: pass_z = z != zb[i]; break;
                                  case 6: pass_z = z >= zb[i]; break; default: pass_z = true; }
                    if (prbX == x && prbY == y)      // R3D_PROBE=x,y: what is drawn at one pixel
                        printf("probe (%d,%d): list %d depth %.6g (corners %.6g %.6g %.6g) test %d against %.6g: %s; blend %d/%d\n", x, y, t.list, z, v[0].z, v[1].z, v[2].z,
                               zm, zb[i], pass_z ? "pass" : "fail", (int)(t.tsp >> 29), (int)((t.tsp >> 26) & 7));
                    if (!pass_z) continue;
                    uint32_t c = shade(t, l0, l1, l2);
                    if (!tr) {
                        if (t.list == 1 && (c >> 24) < 128) continue;       // punch-through: alpha test (PT_ALPHA_REF unread)
                        col[i] = c;
                        if (!((t.isp >> 26) & 1)) zb[i] = z;
                    } else
                        fr[i].push_back({ sortPixel ? z : t.v[0].z, c, (int)(t.tsp >> 29), (int)((t.tsp >> 26) & 7), t.order });
                }
        }
    uint64_t maxLayers = 0, layers = 0;
    for (int i = 0; i < W * H; i++) {
        auto& L = fr[i];
        layers += L.size();
        maxLayers = std::max<uint64_t>(maxLayers, L.size());
        std::stable_sort(L.begin(), L.end(), [](const Frag& a, const Frag& b) { return a.z < b.z; });
        for (const Frag& g : L) col[i] = blend(g.argb, col[i], g.src, g.dst);
    }
    f = fopen(argv[2], "wb");
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) { uint8_t c[3] = { (uint8_t)(col[i] >> 16), (uint8_t)(col[i] >> 8), (uint8_t)col[i] }; fwrite(c, 1, 3, f); }
    fclose(f);
    if (stats) {
        uint64_t tl = 0;
        for (const Tri& t : tris) tl += t.list == 2;
        // a field: half of what the frame walks; per entry about 30 clocks of record, set-up and drain (2D renderer)
        printf("triangles %zu (translucent %llu); entries %llu; walked a field %llu; covered a field: opaque %llu, punch-through %llu, "
               "translucent %llu; translucent layers per pixel mean %.2f max %llu; estimate %llu clocks a field\n",
               tris.size(), (unsigned long long)tl, (unsigned long long)entries, (unsigned long long)(walkBox / 2),
               (unsigned long long)(covered[0] / 2), (unsigned long long)(covered[1] / 2), (unsigned long long)(covered[2] / 2),
               (double)layers / (W * H), (unsigned long long)maxLayers, (unsigned long long)(walkBox / 2 + 30 * entries));
    }
    return 0;
}

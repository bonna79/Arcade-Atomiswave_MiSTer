// aw2d_lb.sv: the list builder of the 2D renderer. It reads the polygon stream a game sends to the tile accelerator,
// a 32-bit word at a time, and writes what the tile core (aw2d_core.sv) reads from the list memory: a record per
// primitive, an entry per primitive and tile it touches, and at the end of the picture a header per tile.
//
// What it reads:
//   - polygons of the opaque, translucent and punch-through lists (the last are drawn as opaque), with packed, float
//     or intensity colours, with or without a texture, with float or 16-bit texture coordinates; sprites. Float
//     colours become 8 bits as intensities do; a textured vertex's (and its offset colour) come in its second 32
//     bytes (Block Pong-Pong's ball and shadows, Bass Fishing's are such polygons).
//   - modifier volumes are skipped. Polygons with two volumes are skipped too (an offset intensity is read: the face
//     offset colour times the vertex's offset intensity, the first vertex's for the primitive); their parameters are
//     read with the right length.
// What it makes of it:
//   - a strip of exactly four vertices that is a screen-aligned rectangle whose fourth vertex continues the texture
//     coordinates and colours of the first three becomes one rectangle; every other strip becomes triangles.
//   - a sprite (corners A, B, C, D in turn) becomes one rectangle if it is screen-aligned, else the triangles A B C
//     and A C D. D's texture coordinates are not sent: A + C - B.
//   - a primitive takes the depth of its first vertex (its entries are sorted by it; a translucent triangle with a
//     depth plane is sorted per tile, by the plane at the tile's middle: see kz); a triangle whose corners'
//     depths differ also gets a depth plane (block floating point: the corners' depths as integers on the scale
//     of the largest, whose 24-bit mantissa they become; its exponent in the record) and is tested per pixel. Its
//     record's depth (beat 1) is then its nearest corner's, for the tile core's early depth check, which skips it
//     when its depth's steps saturated (bit 58 of the depth's first word).
//     Culling by orientation is done (the ISP word's cull modes 2 and 3; not the "small" test).
//   - user clipping, by tiles (2026-12-16): a user tile clip parameter sets a rectangle of tiles (words 4 to 7: x and
//     y of the first tile, x and y of the last; the whole screen at a picture's start), and a polygon or sprite takes
//     the one in force at its global parameter, whose PCW bits 17-16 say how (Group_En not needed, as Flycast has
//     it): 2 its entries only in tiles inside it, 3 only in tiles outside it. Faster Than Speed draws its rear-view
//     mirror in the same picture as the race, the mirror's scene inside the mirror's tiles and the race outside them;
//     without the clipping the scene behind the car covered the screen (the owner's "view from back window").
//   - with p240 the picture is for 240p: the tile core draws the even lines only, every frame, so each is sampled
//     one line further down than its centre, in the middle of the line pair it stands for, and every texture is
//     filtered vertically. A sprite drawn a texel a pixel then shows the average of the pair's two lines. In a
//     translucent primitive a texel with alpha 0 then takes the colour of the texel above or below it, so that a
//     sprite's edge comes out as half sprite and half what is behind, as the two lines would, not tinted by the
//     colour the game keyed out. The record names the texel rows the corners' v spans, and the core keeps v within
//     them: a primitive whose top edge falls on a sampled line would otherwise filter in the texel row above its
//     picture, another picture's, a line across it (KOF NeoWave's attract on the board, 2026-11-30). The texel
//     columns the corners' u spans likewise, for a sprite turned on its side, whose u runs down the screen.
//   - a triangle with a corner beyond 32768 pixels (a far corner, below 2^23 pixels) is worked out from a corner in
//     range, its deltas to the far ones at a coarser scale ("far corners" below).
//   - left out: a primitive with a corner beyond 2^23 pixels from the origin, a rectangle or sprite with one beyond
//     32768, a triangle with no corner within 32768, one without area, one that covers no pixel centre (its bounding
//     box holds none, or it is a triangle within 2 x 2 pixels covering none of them), one whose record could pass
//     rec_end, an entry for a tile that holds 1535.
//
// Numbers: x and y in pixels with 8 fraction bits (24 bits: +-32768 pixels; a far one also as its mantissa at a scale
// of its own), u and v in texels with 12, the record's first values and steps
// with 16. A bilinear primitive's u and v start half a texel back, as the tile core's filter expects. One multiplier does a primitive's products in turn: per attribute four for the steps, two more for the value
// at the first pixel; two dividers (aw2d_lb_div, two quotient bits a clock) make its two steps side by side.
//
// sim/aw2d/lbmodel.h is the same thing in software, bit for bit; the bench (tb_lb.cpp) compares the two.
module aw2d_lb (
    input             clk,
    input             rst,
    input             start,            // one clock: a new picture; the tiles' counts are cleared first
    input             p240,             // the picture is for 240p (held for the whole picture)
    input      [23:0] hdr_base,         // where the picture's lists go, in words of the list memory:
    input      [23:0] ent_base,         //   300 headers, 300 blocks of 1536 entries, the records up to rec_end
    input      [23:0] rec_base,
    input      [23:0] rec_end,
    input             ta_valid,         // the polygon stream
    output            ta_ready,
    input      [31:0] ta_data,
    input             finish,           // one clock, after the picture's last word was taken
    output reg        done,             // one clock: the headers are written
    output reg        lw_valid,         // a word for the list memory, held until lw_ready
    output reg [23:0] lw_addr,
    output reg [63:0] lw_data,
    input             lw_ready,
    output reg        lw_ent,           // the word is a tile's entry (aw2d_wcomb gathers those apart)
    output reg [15:0] dropped,          // entries left out because their tile was full (stops at 65535)
    output reg        eol,              // one clock: an end-of-list word was read, for the list `eol_list` (the
    output reg  [2:0] eol_list,         //   current list, else the word's own type: Flycast's ta_handle_cmd)
    output            lopen             // a list is open (a global parameter read, its end-of-list word not yet)
);
    // ------------------------------------------------------------------------------------------------ states
    typedef enum logic [5:0] {
        M_CLEAR, M_RX, M_X2, M_PCW, M_SETTLE, M_SHIFT, M_UVROT, M_VDONE, M_CHK0, M_CHK1, M_CHK2, M_CHK3, M_CHK4,
        E_START, E_MM, E_BOX, E_DET1, E_DET2, E_DET3, E_CHK, P_SH, P_M, E_H0, E_H1, E_H2, E_H3,
        A_M0, A_M1, A_M2, A_M3, A_M4, A_M5, A_D0, A_D2, A_R0, A_R1, A_R2, A_R3, A_W0,
        G_M0, G_M1, G_M2, G_M3, G_W0,
        B_INIT, B_RD, B_CK, B_NEXT, E_DONE, F_RD, F_WR, F_NEXT,
        E_ROT, E_FD0, E_FD1, E_FD2, E_FD3, Z_W3, B_Z0, B_Z1, B_Z2, B_K0, B_K1, B_K2
    } state_t;
    state_t      st;
    // A word for the list memory is put out in one clock and the sequencer goes on; the next word waits until the
    // last one has been taken (wr_ok: a register, so that the memory's ready reaches lw_valid alone). A record's
    // words go out in any order: an attribute's or an edge's second word first, where nothing else is written.
    wire         wr_ok = !lw_valid;

    // a 64-byte parameter's second half: a polygon's face colours, a sprite's, one not read, a vertex's float colours
    localparam H_NONE = 3'd0, H_GLOBAL = 3'd1, H_SPRITE = 3'd2, H_SKIP = 3'd3, H_FCOL = 3'd4;
    localparam K_NONE = 2'd0, K_POLY = 2'd1, K_SPRITE = 2'd2, K_SKIP = 2'd3;        // what the vertices belong to
    localparam C_IGN = 3'd0, C_GPOLY = 3'd1, C_GSPR = 3'd2, C_VPOLY = 3'd3, C_VSPR = 3'd4,  // the parameter being read
               C_UCLIP = 3'd5;
    localparam ACT_VTX = 3'd0, ACT_SHIFT = 3'd1, ACT_UVROT = 3'd2, ACT_UVROTQ = 3'd3, ACT_QUAD = 3'd4;
    localparam AF_RX = 2'd0, AF_VDONE = 2'd1, AF_EMIT = 2'd2;
    localparam R_RX = 2'd0, R_PCW = 2'd1, R_FIN = 2'd2;

    // ------------------------------------------------------------------------------------------------ the stream
    reg   [2:0]  wi;                    // word of the 32 bytes
    reg   [2:0]  half, nhalf;
    reg  [31:0]  pcw;
    reg          in_list, list_tr, list_skip;
    assign lopen = in_list;
    reg   [2:0]  list_r;
    reg   [1:0]  kind;
    reg   [2:0]  cur;
    reg          g_tex, g_ofs, g_gour, g_uv16, g_int, g_flt;   // the polygon's format
    reg   [5:0]  uc_x0, uc_x1;          // the user clip rectangle in force, in tiles (first and last, inclusive)
    reg   [4:0]  uc_y0, uc_y1;
    reg   [1:0]  g_uc;                  // the polygon's user clip mode (2 inside, 3 outside) and its rectangle
    reg   [5:0]  g_ucx0, g_ucx1;
    reg   [4:0]  g_ucy0, g_ucy1;
    reg          uc_out;                // B_RD: the tile is clipped away
    reg          unsup, vert64, face_ld;
    reg  [31:0]  isp_r, tsp_r, tcw_r, sbase;
    reg  [23:0]  sofs;
    reg   [7:0]  face [0:3];            // a r g b
    reg   [7:0]  fofs [0:3];            // the face offset colour (intensity polygons with an offset), a r g b
    reg          s_o, s_ko, ofs_pend;   // its word, a vertex's offset intensity: to convert, converted
    reg   [7:0]  kofs;
    reg   [7:0]  kint;
    reg          int_pend;
    reg   [31:0] sraw;                  // a float on its way to 8 bits: saturated a clock after it is taken
    reg          s_k, s_f;
    reg   [1:0]  s_fi;
    reg          s_c, s_cv;             // a float colour's channel: into the vertex's colour (or offset colour, s_cv)
    reg   [1:0]  s_ci;                  //   byte s_ci
    reg          eos;
    reg          fin_pend;
    reg   [2:0]  act;
    reg   [1:0]  after, ret;
    reg          fan, again;
    reg   [2:0]  cnt;                   // vertices of the strip so far (4: four or more)
    wire         gour   = kind == K_POLY && g_gour;
    wire         sprite = kind == K_SPRITE;

    assign ta_ready = st == M_RX && !fin_pend;
    wire         take = ta_valid && ta_ready;
    wire  [2:0]  pc_para = pcw[31:29];
    wire  [1:0]  pc_col  = pcw[5:4];
    wire         pc_vol  = pcw[6], pc_tex = pcw[3], pc_ofs = pcw[2];
    wire  [2:0]  pc_list = in_list ? list_r : pcw[26:24];
    wire         pc_g64  = pc_col == 2'd2 && (pc_vol || (pc_tex && pc_ofs));

    // a float colour or intensity as 0..255: the float's upper 16 bits, clamped to 0..1, times 255, rounded down
    function automatic [7:0] satu8(input [31:0] f);
        reg [7:0]  m, sh, y;
        reg [15:0] p;
        begin
            m  = {1'b1, f[22:16]};
            p  = {m, 8'd0} - {8'd0, m};
            y  = p[15:8];
            sh = 8'd126 - f[30:23];
            if (f[30:23] == 8'hff && f[22:16] != 7'd0) satu8 = 8'hff;
            else if (f[31])                             satu8 = 8'd0;
            else if (f[30:23] >= 8'd127)                satu8 = 8'hff;
            else if (sh > 8'd7)                         satu8 = 8'd0;
            else                                        satu8 = y >> sh[2:0];
        end
    endfunction
    function automatic [7:0] mulhi(input [7:0] a, input [7:0] b);
        reg [15:0] p;
        begin
            p = a * b;
            mulhi = p[15:8];
        end
    endfunction

    // ------------------------------------------------------------------------------------------------ float to fixed
    // Two stages. A float becomes a number with c1_fb fraction bits, rounded to nearest, saturating at 21 bits
    // (x, y) or 26 bits (u, v), and lands in the arriving vertex.
    localparam D_X = 2'd0, D_Y = 2'd1, D_U = 2'd2, D_V = 2'd3;
    reg          c1_v, c2_v;
    reg  [31:0]  c1_f;
    reg   [4:0]  c1_fb;
    reg   [1:0]  c1_dst, c2_dst;
    reg  [15:0]  x2_f;                  // the second of two conversions from one word
    reg          x2_settle;
    wire signed [9:0] c_r = 10'sd158 - $signed({5'd0, c1_fb}) - $signed({2'd0, c1_f[30:23]});
    wire [32:0]  c_sh = {1'b1, c1_f[22:0], 9'd0} >> c_r[5:0];
    reg  [32:0]  c2_t;
    reg          c2_zero, c2_ovf, c2_neg;
    wire [32:0]  c_mag  = {1'b0, c2_t[32:1]} + {32'd0, c2_t[0]};
    wire         c_wide = c2_dst[1];
    wire [24:0]  c_lim  = c_wide ? 25'h1ffffff : 25'h07fffff;
    wire         c_sat  = c2_ovf || c_mag > {8'd0, c_lim};
    wire [24:0]  c_m    = c_sat ? c_lim : c_mag[24:0];
    wire signed [25:0] c_val = c2_zero ? 26'sd0 : c2_neg ? -$signed({1'b0, c_m}) : $signed({1'b0, c_m});
    wire         conv_busy = c1_v || c2_v || int_pend || s_k || s_f || s_o || s_ko || ofs_pend || s_c;
    // a far x or y (exponent 141 to 157): the mantissa rounded to 23 bits (at 141 to 22), saturating; its scale
    reg          c2_fok;
    reg   [4:0]  c2_fs;
    reg  [22:0]  c2_fm;
    wire  [7:0]  c1_e  = c1_f[30:23];
    wire [23:0]  f_t   = (c1_e == 8'd141) ? {2'b01, c1_f[22:1]} : {1'b1, c1_f[22:0]};
    wire [23:0]  f_sum = {1'b0, f_t[23:1]} + {23'd0, f_t[0]};
    wire  [7:0]  f_sc  = c1_e - 8'd141;
    wire  [4:0]  fb_u = 5'd15 + {2'd0, tsp_r[5:3]};
    wire  [4:0]  fb_v = 5'd15 + {2'd0, tsp_r[2:0]};

    // ------------------------------------------------------------------------------------------------ vertices
    // 0..2: the strip's last three; 3: the one arriving
    reg signed [23:0] vx [0:3];
    reg signed [23:0] vy [0:3];
    reg  [31:0]  vz [0:3];
    reg signed [25:0] vu [0:3];
    reg signed [25:0] vv [0:3];
    reg  [31:0]  vc [0:3];
    reg  [23:0]  vs [0:3];
    reg   [3:0]  vbad;
    // A coordinate the 24 bits do not hold (beyond 32768 pixels) but below 2^31 pixels is far: vx / vy keep it
    // saturated (for the bounding box), vfx / vfy its float's mantissa rounded to 23 bits, a step 2^vsx (2^vsy) of
    // the 24 bits' (vsx = exponent - 141, 1 at 141; 0: not far). A triangle with far corners: see "far corners" below.
    reg signed [23:0] vfx [0:3];
    reg signed [23:0] vfy [0:3];
    reg   [4:0]  vsx [0:3];
    reg   [4:0]  vsy [0:3];
    wire  [3:0]  vfar = {|vsx[3] || |vsy[3], |vsx[2] || |vsy[2], |vsx[1] || |vsy[1], |vsx[0] || |vsy[0]};
    reg   [2:1]  vzq, vcq;              // the vertex's depth, colour equal the one before it

    // could the four be one rectangle?
    wire         zq3 = vz[3] == vz[2];
    wire         cq3 = vc[3] == vc[2];
    // corners compared exactly: a far coordinate by its mantissa and scale too (two far values saturate alike)
    function automatic ceq(input [23:0] a, input [23:0] b, input [4:0] sa, input [4:0] sb, input [23:0] fa,
                           input [23:0] fb);
        ceq = a == b && sa == sb && (sa == 5'd0 || fa == fb);
    endfunction
    wire         x30 = ceq(vx[3], vx[0], vsx[3], vsx[0], vfx[3], vfx[0]);
    wire         x31 = ceq(vx[3], vx[1], vsx[3], vsx[1], vfx[3], vfx[1]), x32 = ceq(vx[3], vx[2], vsx[3], vsx[2], vfx[3], vfx[2]);
    wire         y30 = ceq(vy[3], vy[0], vsy[3], vsy[0], vfy[3], vfy[0]);
    wire         y31 = ceq(vy[3], vy[1], vsy[3], vsy[1], vfy[3], vfy[1]), y32 = ceq(vy[3], vy[2], vsy[3], vsy[2], vfy[3], vfy[2]);
    // corners 0..2 compared among themselves: flags that follow the corners as they move (M_SHIFT, rot_go), the only
    // places corners 0..2 change (2026-12-19, room: 6 comparators instead of 12). Power-up 1: the corners are all 0
    reg          x10 = 1'b1, x20 = 1'b1, x21 = 1'b1, y10 = 1'b1, y20 = 1'b1, y21 = 1'b1;
    // A strip's rectangle with a far corner is one only if it looks the same everywhere (no texture; one colour if
    // Gouraud shaded): saturated to the 24 bits, its corners cover the same pixels and its steps are all 0 (a fade's
    // full-screen quad: Dolphin Blue's title going white, corners at +-128,000 pixels). A sprite with a far corner is
    // still left out (its third corner's y is converted on its own, saturating to a bad corner).
    wire         far_ok = !sprite && !g_tex && (!gour || (vcq[1] && vcq[2] && cq3));
    wire         strip_rect = (y10 && x20 && x31 && y32 && !x10 && !y20) || (x10 && y20 && y31 && x32 && !y10 && !x20);
    wire         perim_rect = (y10 && x21 && y32 && x30 && !x10 && !y21) || (x10 && y21 && x32 && y30 && !y10 && !x21);
    function automatic col_cont(input [7:0] c0, input [7:0] c1, input [7:0] c2, input [7:0] c3);
        reg signed [10:0] d;
        begin
            d = $signed({3'd0, c3}) + $signed({3'd0, c0}) - $signed({3'd0, c1}) - $signed({3'd0, c2});
            col_cont = d == 11'sd0 || d == 11'sd1 || d == -11'sd1;
        end
    endfunction
    wire         cols_cont = col_cont(vc[0][31:24], vc[1][31:24], vc[2][31:24], vc[3][31:24])
                          && col_cont(vc[0][23:16], vc[1][23:16], vc[2][23:16], vc[3][23:16])
                          && col_cont(vc[0][15:8],  vc[1][15:8],  vc[2][15:8],  vc[3][15:8])
                          && col_cont(vc[0][7:0],   vc[1][7:0],   vc[2][7:0],   vc[3][7:0]);
    // the test takes five clocks: the corners, depths and colours; then u and v in turn, each in two steps
    reg          pos_ok, cc_ok, cu_ok, cv_ok;
    reg signed [26:0] c_s1;
    reg signed [27:0] c_s2;

    // the attribute being worked on: 0 u, 1 v, 2 a, 3 r, 4 g, 5 b, 6 depth; texels or colour steps with 12 fraction
    // bits, depth as an integer (zf: on the scale of the largest of the three)
    reg   [2:0]  ak;                    // the next attribute whose products are made (7: none left)
    // The attributes overlap: while one's steps are being divided, the next one's products are made (and wait in
    // pn_* if the dividers are still busy) and the one before has its first value made and written. dk: the
    // attribute being divided; rk: the one whose first value and steps are being written.
    // (its numerators wait where they are made, nxr and ny: no other attribute's products are made while one waits,
    // 2026-12-17, room)
    reg   [2:0]  dk, rk, pn_k;
    reg          dv_inf, pn_v;
    reg  [23:0]  zf [0:2];
    // perspective (a textured triangle with a depth plane): its u and v planes are of u / w and v / w, u and v times
    // the depth, scaled down by shu_r / shv_r bits so that they stay below 2^24 (the bit lengths of the two factors
    // say how far)
    reg          pz_r;
    reg   [5:0]  shu_r, shv_r;
    reg signed [25:0] pu_s [0:2];
    reg signed [25:0] pv_s [0:2];
    function automatic signed [25:0] attr(input [2:0] k, input signed [25:0] u, input signed [25:0] v, input [31:0] c,
                                          input [23:0] z);
        begin
            case (k)
                3'd0:    attr = u;
                3'd1:    attr = v;
                3'd2:    attr = {6'd0, c[31:24], 12'd0};
                3'd3:    attr = {6'd0, c[23:16], 12'd0};
                3'd4:    attr = {6'd0, c[15:8],  12'd0};
                3'd5:    attr = {6'd0, c[7:0],   12'd0};
                default: attr = {2'd0, z};
            endcase
        end
    endfunction
    wire signed [25:0] a0 = attr(ak, pz_r ? pu_s[0] : vu[0], pz_r ? pv_s[0] : vv[0], vc[0], zf[0]);
    wire signed [25:0] a1 = attr(ak, pz_r ? pu_s[1] : vu[1], pz_r ? pv_s[1] : vv[1], vc[1], zf[1]);
    wire signed [25:0] a2 = attr(ak, pz_r ? pu_s[2] : vu[2], pz_r ? pv_s[2] : vv[2], vc[2], zf[2]);
    wire signed [25:0] ar0 = attr(rk, pz_r ? pu_s[0] : vu[0], pz_r ? pv_s[0] : vv[0], vc[0], zf[0]);
    function automatic [5:0] blen(input [25:0] x);      // bit length (0 for 0)
        integer i;
        begin
            blen = 6'd0;
            for (i = 0; i < 26; i = i + 1) if (x[i]) blen = i[5:0] + 6'd1;
        end
    endfunction
    function automatic [25:0] mag26(input signed [25:0] x);
        begin
            mag26 = x[25] ? -x : x;
        end
    endfunction
    // the scales, a corner a clock (P_SH, pk = the corner): the largest bit length of u (v) plus the depth's; each
    // corner's registered first (lui_r: the corner pk - 1's), then the largest kept (timing)
    wire  [5:0]  lz = blen({2'd0, zf[pv]});
    wire  [5:0]  lui = blen(mag26(vu[pv])) + lz, lvi = blen(mag26(vv[pv])) + lz;
    reg   [5:0]  lui_r, lvi_r;
    always_ff @(posedge clk) begin lui_r <= lui; lvi_r <= lvi; end
    reg   [5:0]  lu, lv;
    wire  [5:0]  lu_n = (pk == 3'd1 || lui_r > lu) ? lui_r : lu, lv_n = (pk == 3'd1 || lvi_r > lv) ? lvi_r : lv;
    reg   [2:0]  pk;                    // P_M: product pk asked for (0..5: u0 u1 u2 v0 v1 v2), pk - 2 landing
    wire  [2:0]  pk3 = pk - 3'd3;
    wire  [1:0]  pv  = (pk < 3'd3) ? pk[1:0] : (pk < 3'd6) ? pk3[1:0] : 2'd0;      // its corner
    wire signed [25:0] a3 = ak[0] ? vv[3] : vu[3];
    wire signed [26:0] da1 = a1 - a0;
    wire signed [26:0] da2 = a2 - a0;
    // the fourth vertex continues the plane of the first three: a3 - a0 = (a1 - a0) + (a2 - a0), give or take 2
    wire signed [28:0] cont = $signed({c_s1[26], c_s1[26], c_s1}) - $signed({c_s2[27], c_s2});
    wire         cont_ok = cont >= -29'sd2 && cont <= 29'sd2;
    wire         is_rect = pos_ok && (sprite || ((!g_tex || (cu_ok && cv_ok)) && cc_ok));
    // the corner the fan's second triangle adds
    wire signed [25:0] fan_u = vu[0] + vu[2] - vu[1];
    wire signed [25:0] fan_v = vv[0] + vv[2] - vv[1];

    // ------------------------------------------------------------------------------------------------ a primitive
    reg          rect_r, grad_r, bad_r, empty_r, sdet, zg_r;
    reg   [7:0]  zexp_r;
    reg  [31:0]  flat_r, depth_r;
    reg          znk_r;                  // they saturated once (the scale went up, or saturated still): its pixels' depths
                                         // may pass its corners' by more than the tile core allows for: an opaque
                                         // entry's depth is then the nearest there is (never left out)
    reg          zsat_r;                 // its steps saturated (no rescale left): bit 58 of the depth's first word
    reg  [31:0]  zmx_r;                  // a depth plane's nearest corner (beat 1 holds it: the tile core's early depth check)
    reg  [23:0]  ofs_r;
    reg signed [24:0] dx1, dy1, dx2, dy2, ex, ey;
    // the corners' least and greatest x and y kept as the pixel columns and rows they round to (2026-12-19, room: were
    // positions): (x + 127) / 256 is x[23:8] plus x[7:0] >= 129, and 240p's (y - 1) / 256 is y[23:8] plus y[7:0] != 0,
    // less 1. {x[23:8], that bit} orders as x does, so its least and greatest are those of x
    reg signed [16:0] xl, xh, yl, yh;
    reg signed [16:0] xl01, xh01, yl01, yh01;   // E_START: vertices 0 and 1; E_MM: with vertex 2 (timing)
    function automatic signed [16:0] kx(input [23:0] x);
        kx = {x[23:8], x[7:0] >= 8'd129};
    endfunction
    function automatic signed [16:0] ky(input [23:0] y, input p);
        ky = {y[23:8], p ? y[7:0] != 8'd0 : y[7:0] >= 8'd129};
    endfunction
    // 240p: the texel rows the primitive maps, which the core keeps the vertical filter within: the corners' least and
    // greatest v (E_START, E_MM), the first row (floor) and the last (ceiling - 1) at E_BOX, the record's at E_DET2:
    // the first row (12 bits, beat 3 [63:52]) and how many follow (11 bits, beat 1 [31:21]), or neither (beat 0 [59])
    // (the least v kept as v[25:12], its floor; the greatest as {v[25:12], v[11:0] != 0}, its ceiling's two parts: both
    // order as v does, 2026-12-19, room: were 26 bits)
    reg signed [13:0] vl01, vl;
    reg signed [14:0] vh01, vh;
    function automatic signed [14:0] kc(input [25:0] v);
        kc = {v[25:12], v[11:0] != 12'd0};
    endfunction
    reg signed [13:0] vlo14;
    reg signed [14:0] vhi15, vhm15;
    reg  [11:0]  vlo_r;
    reg  [10:0]  vspan_r;
    reg          vcl_r;
    wire signed [15:0] vsp16 = {vhm15[14], vhm15} - {{2{vlo14[13]}}, vlo14};
    wire         vcl_ok = p240 && g_tex && vlo14 >= -14'sd2048 && vlo14 <= 14'sd2047 && vsp16 <= 16'sd2047;
    // and the texel columns, the same way: a sprite turned on its side runs u down the screen, so its first line,
    // sampled at its top edge, would take half a texel from the far side of its texture (a white dot on Block
    // Pong-Pong's logo, the owner, 2026-12-13). The first column and how many follow go in u's step-down word
    // ([48:37] and [36:26]; zero without), the flag in beat 0 [61]
    reg signed [13:0] ul01, ul;
    reg signed [14:0] uh01, uh;
    // E_START's least and greatest of corners 0 and 1 from one compare each (2026-12-17, room: there were a < and a >;
    // when the two are equal either is both)
    wire         x01_lt = kx(vx[0]) < kx(vx[1]), y01_lt = ky(vy[0], p240) < ky(vy[1], p240);
    wire         v01_lt = vv[0] < vv[1], u01_lt = vu[0] < vu[1];
    reg signed [13:0] ulo14;
    reg signed [14:0] uhi15, uhm15;
    reg  [11:0]  ulo_r;
    reg  [10:0]  uspan_r;
    reg          ucl_r;
    wire signed [15:0] usp16 = {uhm15[14], uhm15} - {{2{ulo14[13]}}, ulo14};
    wire         ucl_ok = p240 && g_tex && ulo14 >= -14'sd2048 && ulo14 <= 14'sd2047 && usp16 <= 16'sd2047;
    reg   [7:0]  ze_r [0:2];
    reg   [7:0]  zE_r;
    reg   [9:0]  x0p, x1p;
    reg   [8:0]  y0p, y1p;
    // det, the triangle's doubled area, is ny's low bits from E_DET3 until E_CHK, which reads it: ny is the y divider's
    // numerator, taken at go only, and no division is waiting or starting then (2026-12-19, room: det was a register and
    // a subtractor of its own; A_M5's makes it)
    wire signed [50:0] det;
    // Culling by orientation (the ISP word's cull mode 2 drops a triangle whose area, det, is negative, 3 one whose
    // area is positive; the other way round for an odd triangle of its strip, whose corners turn the other way; a
    // sprite's two as a strip's first): spar is the triangle's place in its strip, odd or even. The far corners'
    // turning round and scale keep det's sign. The mode's "small" test (|area| below FPU_CULL_VAL) is not done.
    reg          spar;
    wire         c_odd  = !sprite && spar;
    wire         culled = isp_r[28] && ((c_odd ^ isp_r[27]) ? !det[50] : det[50]);
    reg  [49:0]  den;
    reg   [1:0]  ek;
    reg   [4:0]  beats;
    reg  [23:0]  rec_ptr;
    // the record's words are at rec_ptr and a small offset: one adder for all of them (2026-12-17, room: there was
    // one a state): the header beats 0..3 (beat 3 again in Z_W3), a step pair's two words at beats + 1 and beats
    // (beats is even), the next record's place at rec_ptr + beats (B_NEXT)
    wire  [4:0]  rec_o  = (st == A_D2 || st == G_M3) ? (beats | 5'd1) :
                          (st == A_W0 || st == G_W0 || st == B_NEXT) ? beats :
                          (st == E_H1) ? 5'd1 : (st == E_H2) ? 5'd2 : (st == E_H3 || st == Z_W3) ? 5'd3 : 5'd0;
    wire [23:0]  rec_a  = rec_ptr + {19'd0, rec_o};

    // Far corners (beyond 32768 pixels, below 2^23: Knights of Valour's sky in its tower intro reaches 2.2 million). A
    // triangle with one or two is worked out from a corner in range: the corners are turned round (E_ROT, a place a
    // clock) until corner 0 is that one (rot_t), and E_START is done again (rotd: the record's depth and colours stay
    // the first corner's as sent); its deltas to a far corner are taken at the far corners' largest scale fs_r (E_FD0..3: the
    // far corner's coordinates at it, corner 0's shifted down). The determinant's two products then both have the
    // scale of delta 1 and delta 2 together; an attribute step's two are each shifted down by the other delta's scale
    // before they are subtracted (mp_f); the edges below. The corners are turned back in E_DONE. A sprite with a far
    // corner, or a triangle with no corner in range, is left out. lbmodel.h does the same.
    reg          c1_r, c2_r;            // delta 1 (to corner 1), delta 2 (to corner 2) at scale fs_r
    reg   [4:0]  fs_r;
    reg          rotd;                  // the corners were turned round: E_START's second time
    reg   [1:0]  rot_c;                 // places turned, modulo 3
    wire         far_any = !rect_r && (vfar[0] || vfar[1] || vfar[2]);
    wire         far_bad = far_any && (sprite || (vfar[0] && vfar[1] && vfar[2]));
    wire         far_go  = far_any && !far_bad && !(vbad[0] || vbad[1] || vbad[2]);
    function automatic [4:0] max4(input [4:0] a, input [4:0] b);
        begin
            max4 = a > b ? a : b;
        end
    endfunction
    wire  [4:0]  fs_n = max4(max4(max4(vsx[0], vsy[0]), max4(vsx[1], vsy[1])), max4(vsx[2], vsy[2]));
    // the corner the sums start from: the first on the screen if there is one (the steps' rounding times the
    // distance to the pixels is least), else the first in range; rot_t places to turn
    function automatic on_scr(input signed [23:0] x, input signed [23:0] y, input far);
        begin
            on_scr = !far && !x[23] && x < 24'sd163840 && !y[23] && y < 24'sd122880;
        end
    endfunction
    wire  [2:0]  on_s = {on_scr(vx[2], vy[2], vfar[2]), on_scr(vx[1], vy[1], vfar[1]), on_scr(vx[0], vy[0], vfar[0])};
    wire  [1:0]  rot_n = on_s[0] ? 2'd0 : on_s[1] ? 2'd1 : on_s[2] ? 2'd2 : !vfar[0] ? 2'd0 : !vfar[1] ? 2'd1 : 2'd2;
    reg   [1:0]  rot_t;
    wire         rot_go = (st == E_ROT && rot_c != rot_t) || (st == E_DONE && rot_c != 2'd0);
    // E_FD0..3: dx1, dy1, dx2, dy2
    // (which one, in flip-flops: E_FD0 to E_FD3 follow each other clock by clock after E_START. 2026-12-28: decoded from st they
    // headed the system clock's longest paths, through the shifter to dx1..dy2)
    reg          fd_i2, fd_y;
    always_ff @(posedge clk) begin
        fd_i2 <= st == E_FD1 || st == E_FD2;
        fd_y  <= st == E_FD0 || st == E_FD2;
    end
    // synthesis translate_off
    always_ff @(posedge clk)
        if ((st == E_FD0 && {fd_i2, fd_y} != 2'd0) || (st == E_FD1 && {fd_i2, fd_y} != 2'd1) ||
            (st == E_FD2 && {fd_i2, fd_y} != 2'd2) || (st == E_FD3 && {fd_i2, fd_y} != 2'd3))
            $fatal(1, "aw2d_lb: fd_i2, fd_y do not follow the state");
    // synthesis translate_on
    wire signed [23:0] fd_c = fd_y ? (fd_i2 ? vy[2] : vy[1]) : (fd_i2 ? vx[2] : vx[1]);
    wire signed [23:0] fd_f = fd_y ? (fd_i2 ? vfy[2] : vfy[1]) : (fd_i2 ? vfx[2] : vfx[1]);
    wire  [4:0]  fd_s = fd_y ? (fd_i2 ? vsy[2] : vsy[1]) : (fd_i2 ? vsx[2] : vsx[1]);
    wire signed [23:0] fd_0 = fd_y ? vy[0] : vx[0];
    // (one shifter for the far coordinate and the near, 2026-12-19, room: there were two)
    wire         fd_far = fd_s != 5'd0;
    wire signed [23:0] fd_a = (fd_far ? fd_f : fd_c) >>> (fd_far ? fs_r - fd_s : fs_r);
    wire signed [23:0] fd_0s = fd_0 >>> fs_r;
    wire signed [24:0] fd_d = $signed({fd_a[23], fd_a}) - $signed({fd_0s[23], fd_0s});

    function automatic signed [23:0] min3(input signed [23:0] a, input signed [23:0] b, input signed [23:0] c);
        reg signed [23:0] m;
        begin
            m = a < b ? a : b;
            min3 = m < c ? m : c;
        end
    endfunction
    function automatic signed [23:0] max3(input signed [23:0] a, input signed [23:0] b, input signed [23:0] c);
        reg signed [23:0] m;
        begin
            m = a > b ? a : b;
            max3 = m > c ? m : c;
        end
    endfunction
    // the pixels whose centres are inside [lo, hi)
    wire signed [16:0] bx_a = $signed({xl[16], xl[16:1]}) + $signed({16'd0, xl[0]});
    wire signed [16:0] bx_b = $signed({xh[16], xh[16:1]}) + $signed({16'd0, xh[0]}) - 17'sd1;
    // lines are sampled half a line below their top (480i) or a whole line (240p)
    wire signed [16:0] by_a = $signed({yl[16], yl[16:1]}) + $signed({16'd0, yl[0]}) - $signed({16'd0, p240});
    wire signed [16:0] by_b = $signed({yh[16], yh[16:1]}) + $signed({16'd0, yh[0]}) - $signed({16'd0, p240}) - 17'sd1;
    wire signed [16:0] bx_0 = bx_a < 17'sd0 ? 17'sd0 : bx_a;
    wire signed [16:0] bx_1 = bx_b > 17'sd639 ? 17'sd639 : bx_b;
    wire signed [16:0] by_0 = by_a < 17'sd0 ? 17'sd0 : by_a;
    wire signed [16:0] by_1 = by_b > 17'sd479 ? 17'sd479 : by_b;

    // one multiplier
    reg signed [26:0] ma;
    reg signed [24:0] mb;
    reg signed [51:0] mp;
    always_ff @(posedge clk) mp <= ma * mb;
    // far corners: an attribute step's products (A_M2 da1 * dy2, A_M3 da2 * dy1, A_M4 da2 * dx1, A_M5 da1 * dx2), each
    // shifted down by the scale of the delta it does not hold
    // One shifter for both (2026-12-17, room): P_M's products by shu_r / shv_r, A_M2..A_M5's by m_sh. Its amount is a
    // register, set a clock ahead from the state the product lands in (P_M at pk: the product of corner pk - 2; A_M1 ->
    // A_M2 and A_M4 -> A_M5 take c1_r's scale, A_M2 -> A_M3 and A_M3 -> A_M4 c2_r's): none of those states waits.
    reg   [5:0]  mp_sa;
    always_ff @(posedge clk)
        mp_sa <= (st == P_M) ? ((pk < 3'd4) ? shu_r : shv_r) :
                 (st == A_M1 || st == A_M4) ? (c1_r ? {1'b0, fs_r} : 6'd0) :
                 (st == A_M2 || st == A_M3) ? (c2_r ? {1'b0, fs_r} : 6'd0) : 6'd0;
    // (0 after every other state, 2026-12-19, room: so every product lands through mp_x, and acc takes mp_x always)
    wire signed [51:0] mp_x = mp >>> mp_sa;
    wire signed [51:0] mp_s = mp_x;     // a product landing in P_M, scaled
    wire signed [51:0] mp_f = mp_x;
    reg signed [52:0] acc, nxr, sum_r;
    reg signed [25:0] ddx_r, ddy_r;
    reg  [31:0]  ref_r;

    // two dividers, one for each step of an attribute: n * 4096 / det rounded to nearest, as a signed 26-bit number
    // that saturates; three times det for their quotient digits, ready long before the first division
    // The numerators are taken at go only: x's is nxr (made at A_M3, kept until the next attribute's A_M3), y's is ny
    // (made at A_M5). An attribute's division starts at A_M5 or, if it waited, at A_D0, before any other attribute's
    // products are made (disp: none while pn_v); z_halve's runs again are the depth's, the last attribute's (2026-12-17,
    // room: the numbers were copied into dvx_n / dvy_n and pnx / pny, 159 registers)
    reg          dv_go;
    reg signed [52:0] ny;
    assign det = ny[50:0];
    reg  [51:0]  den3;
    always_ff @(posedge clk) den3 <= {2'd0, den} + {1'd0, den, 1'b0};
    wire         dvx_done, dvy_done;
    wire signed [25:0] dvx_res, dvy_res;
    wire         dvx_sat, dvy_sat;          // the quotient saturated
    reg          dvx_ok, dvy_ok;            // its quotient is there
    aw2d_lb_div u_dvx (.clk(clk), .rst(rst), .go(dv_go), .n(nxr), .neg_d(sdet), .den(den), .den3(den3),
                       .done(dvx_done), .res(dvx_res), .sat_o(dvx_sat));
    aw2d_lb_div u_dvy (.clk(clk), .rst(rst), .go(dv_go), .n(ny), .neg_d(sdet), .den(den), .den3(den3),
                       .done(dvy_done), .res(dvy_res), .sat_o(dvy_sat));
    // A sliver's depth plane (a triangle a tenth of a pixel high whose depth changes by a tenth across it, as at a
    // horizon) can change faster than the steps hold (2^25 a pixel, an eighth of its scale): its steps saturated, its
    // depth came out far too near a pixel or two from its first corner, and it showed through what hides it (dots of
    // what lies behind on an opaque plane in front, 2026-12-04). While a depth step saturates
    // (z_halve), the divisor doubles and the division runs again (the steps halve), the first corner's depth halves,
    // the scale goes one up (zexp_r) and a perspective triangle's shu_r and shv_r one down (u / w over the depth comes
    // out the same); beat 3 is written again after the depth's words (zrs, Z_W3). Not past a divisor of 2^49, a zexp
    // of 255 or a shift of 0. lbmodel.h does the same.
    reg          zrs;
    wire         z_halve = dk == 3'd6 && (dvx_sat || dvy_sat) && !pn_v && !den[49] && zexp_r != 8'd255 &&
                           !(pz_r && (shu_r == 6'd0 || shv_r == 6'd0));
    wire         dv_both = !dv_go && (dvx_ok || dvx_done) && (dvy_ok || dvy_done);
    always_ff @(posedge clk) begin
        if (dv_go) begin dvx_ok <= 1'b0; dvy_ok <= 1'b0; end
        else begin
            if (dvx_done) dvx_ok <= 1'b1;
            if (dvy_done) dvy_ok <= 1'b1;
        end
    end

    // the depth plane's scale: the largest exponent of the three corners' depths (below zero counts as zero), each
    // depth's mantissa shifted down to it
    function automatic [7:0] zex(input [31:0] z);
        begin
            zex = z[31] ? 8'd0 : z[30:23];
        end
    endfunction
    wire  [7:0]  ze0 = zex(vz[0]), ze1 = zex(vz[1]), ze2 = zex(vz[2]);
    wire  [7:0]  ze01 = ze0 > ze1 ? ze0 : ze1;
    wire  [7:0]  zE = ze01 > ze2 ? ze01 : ze2;
    function automatic [23:0] zfx(input [31:0] z, input [7:0] e, input [7:0] emax);
        reg [7:0] sh;
        begin
            sh  = emax - e;
            zfx = (e == 8'd0 || sh >= 8'd24) ? 24'd0 : {1'b1, z[22:0]} >> sh[4:0];
        end
    endfunction
    // one shifter for the three corners' depths (2026-12-19, room: there were three): zf[0] at E_MM, zf[1] at E_BOX, zf[2]
    // at E_DET1. Their inputs are set at E_START; nothing reads zf[1] or zf[2] before P_SH
    // (zf_k in flip-flops, a clock ahead of the state, 2026-12-28: as fd_y)
    reg   [1:0]  zf_k;
    always_ff @(posedge clk) zf_k <= (st == E_MM) ? 2'd1 : (st == E_BOX) ? 2'd2 : 2'd0;
    wire [23:0]  zf_n = zfx(vz[zf_k], ze_r[zf_k], zE_r);
    wire [31:0]  zc0 = vz[0][31] ? 32'd0 : vz[0], zc1 = vz[1][31] ? 32'd0 : vz[1], zc2 = vz[2][31] ? 32'd0 : vz[2];
    // the largest of three: the three compares side by side, then one choice (two compares in a row were the system
    // clock's worst path in build 20261209c)
    wire         zg01 = zc0 > zc1, zg02 = zc0 > zc2, zg12 = zc1 > zc2;
    wire [31:0]  zcmax = (zg01 && zg02) ? zc0 : (!zg01 && zg12) ? zc1 : zc2;
    // the smallest, the tile key's floor, from the same three compares (2026-12-17, room: it had its own three; corner
    // 0 when not above either, else 1 when below 0 and not above 2, else 2: always a smallest value)
    wire [31:0]  zcmin = (!zg01 && !zg02) ? zc0 : (zg01 && !zg12) ? zc1 : zc2;
    wire         zg_now = !rect_r && !sprite && !(vz[1] == vz[0] && vz[2] == vz[0]);     // a sprite keeps one depth

    // the edges of the triangle: edge k runs from vertex k to the next and is positive on the triangle's side. Their
    // numbers are registers (timing), loaded for the edge about to be worked on: edge 0 at E_H3, the next at G_W0; the
    // scale a clock later (es_q), the scaled steps a clock after that (G_M2 on: G_M3 and G_W0 use them)
    reg signed [25:0] eA, eB, eox, eoy;
    wire signed [25:0] dx1w = dx1, dy1w = dy1, dx2w = dx2, dy2w = dy2;
    wire  [1:0]  ek_ld = (st == E_H3) ? 2'd0 : (st == G_W0 && wr_ok) ? ek + 2'd1 : ek;
    // Each edge is measured from a corner it has in range: edges 0 and 2 from corner 0 (edge 2 from its end: the same
    // numbers), edge 1 from corner 1, or from corner 2 where 1 is far. Far corners (c1_r, c2_r: deltas 1 and 2 at scale
    // fs_r): edge 1's two deltas are put on one scale (the one to a corner in range shifted down); edge 1 between two
    // far corners is measured from corner 1 at their scale (e_cf: the pixel's offset shifted down, the value fs_r bits
    // less down). An edge may be scaled as a whole: only its sign counts.
    // (only one of the two deltas is ever shifted, delta 1 when only corner 2 is far, delta 2 when only corner 1 is:
    // one shifter for x and one for y, 2026-12-17, room)
    wire         al_1 = c2_r && !c1_r;
    wire  [4:0]  al   = (c1_r ^ c2_r) ? fs_r : 5'd0;
    wire signed [25:0] dxs = (al_1 ? dx1w : dx2w) >>> al, dys = (al_1 ? dy1w : dy2w) >>> al;
    wire signed [25:0] dx1a = al_1 ? dxs : dx1w, dy1a = al_1 ? dys : dy1w, dx2a = al_1 ? dx2w : dxs, dy2a = al_1 ? dy2w : dys;
    // eA and eB are A = -dy1, B = dx1 (edge 0), A = dy1 - dy2, B = dx2 - dx1 (edge 1), A = dy2, B = -dx2 (edge 2), all
    // negated when sdet: each one subtraction of its two terms, swapped when negated (2026-12-19, room: there were
    // the edges' negations and then sdet's)
    always_ff @(posedge clk) begin
        logic signed [25:0] pa, qa, pb, qb;
        case (ek_ld)
            2'd0:    begin
                pa = sdet ? dy1w : 26'sd0; qa = sdet ? 26'sd0 : dy1w; pb = sdet ? 26'sd0 : dx1w; qb = sdet ? dx1w : 26'sd0;
                eox <= 26'sd0; eoy <= 26'sd0;
            end
            2'd1:    begin
                pa = sdet ? dy2a : dy1a; qa = sdet ? dy1a : dy2a; pb = sdet ? dx1a : dx2a; qb = sdet ? dx2a : dx1a;
                eox <= (c1_r && !c2_r) ? dx2w : dx1w; eoy <= (c1_r && !c2_r) ? dy2w : dy1w;
            end
            default: begin
                pa = sdet ? 26'sd0 : dy2w; qa = sdet ? dy2w : 26'sd0; pb = sdet ? dx2w : 26'sd0; qb = sdet ? 26'sd0 : dx2w;
                eox <= 26'sd0; eoy <= 26'sd0;
            end
        endcase
        eA <= pa - qa;
        eB <= pb - qb;
    end
    wire         e_tl = eA > 26'sd0 || (eA == 26'sd0 && eB > 26'sd0);
    // one adder for acc and the product landing (2026-12-19, room: there were four): x's and y's numerators (A_M3,
    // A_M5) and the area (E_DET3) take acc - mp_f, an attribute's value at the first pixel (A_R2) acc + mp_f + 128 (0.5
    // of its 8 low bits, rounding) and an edge's (G_M3) acc + mp_f, less 1 off an edge that is not top or left. mp_sa is
    // 0 for A_R2's and G_M3's products, so mp_f is mp there
    wire         ad_sub = st == A_M3 || st == A_M5 || st == E_DET3;
    wire signed [52:0] ad_k = ad_sub ? 53'sd1 : (st == A_R2) ? 53'sd128 : e_tl ? 53'sd0 : -53'sd1;
    wire signed [52:0] ad_s = acc + (ad_sub ? ~{mp_f[51], mp_f} : {mp_f[51], mp_f}) + ad_k;
    // The core's edge values are 32 bits: an edge whose steps reach 2^19 (a corner beyond about 1024 pixels) is
    // scaled down by es bits until they do not; the value at the first pixel is clamped to +-2^30 (the steps change it by
    // less than 2^29.2 over the screen, so its sign there stays right). The edge moves a few thousandths of a pixel.
    wire  [25:0] eAm = eA[25] ? -eA : eA;
    wire  [25:0] eBm = eB[25] ? -eB : eB;
    wire  [25:0] eOr = eAm | eBm;
    wire  [2:0]  es  = eOr[24] ? 3'd6 : eOr[23] ? 3'd5 : eOr[22] ? 3'd4 : eOr[21] ? 3'd3 : eOr[20] ? 3'd2 :
                       eOr[19] ? 3'd1 : 3'd0;
    reg   [2:0]  es_q;
    always_ff @(posedge clk) es_q <= es;
    // The scaled steps are rounded up (2026-12-05): the walk goes only right and down from the first pixel, so each edge
    // errs outward and two triangles sharing a far edge overlap by a unit a pixel stepped instead of cracking apart (the
    // shared edge's steps are the negated ones: floored, the pair lost a unit a pixel, isolated pixels between them).
    wire  [5:0]  es_m = (6'd1 << es_q) - 6'd1;
    wire signed [26:0] eAs = ($signed({eA[25], eA}) + $signed({21'd0, es_m})) >>> es_q;
    wire signed [26:0] eBs = ($signed({eB[25], eB}) + $signed({21'd0, es_m})) >>> es_q;
    reg signed [21:0] eAs_r, eBs_r;     // up to 2^19
    reg   [2:0]  es_r;
    always_ff @(posedge clk) begin eAs_r <= eAs[21:0]; eBs_r <= eBs[21:0]; es_r <= es_q; end
    wire         e_cf = c1_r && c2_r && ek == 2'd1;
    // the shift's amount as a register: its inputs are the edge's (es_r from G_M2 on, ek, the far scale) and settled
    // a clock before G_W0 uses it (it took the shift's adder off the system clock's tightest list builder path)
    // Edge 1 between far corners beyond 2^23 pixels shifts its value left (8 + es - fs below zero, to -8): the sum
    // with 8 bits below it, shifted right by 16 + es - fs (0 to 22), then clamped (2026-12-05: Demolish Fist's corners
    // at 2^25 to 2^27 pixels)
    reg   [4:0]  e_sa;
    always_ff @(posedge clk) e_sa <= 5'd16 + {2'd0, es_r} - (e_cf ? fs_r : 5'd0);
    // (the clamp from sum_r's bits, 2026-12-19, room: there were two 61-bit compares on the shifted sum): the shifted
    // sum's bits 60:30 are sum_r's from 22 + e_sa up, then its sign; it is beyond +-2^30 (+-2^30 itself clamps to
    // itself) unless they all equal the sign. e_so[i]: a bit of sum_r at 22 + i or above differs from the sign
    wire signed [60:0] e_sh = $signed({sum_r, 8'd0}) >>> e_sa;
    wire         e_s  = sum_r[52];
    wire [52:0]  e_d  = sum_r ^ {53{e_s}};
    reg  [31:0]  e_so;
    always_comb begin
        e_so[31] = 1'b0;
        for (int i = 30; i >= 0; i--) e_so[i] = e_so[i + 1] | e_d[22 + i];
    end
    wire  [31:0] e_ref = e_so[e_sa] ? {e_s, 1'b1, 30'd0} : e_sh[31:0];      // 0x40000000 or 0xC0000000
    wire signed [24:0] ex_f = e_cf ? ex >>> fs_r : ex, ey_f = e_cf ? ey >>> fs_r : ey;
    wire signed [25:0] e_x = $signed({ex_f[24], ex_f}) - eox;  // a pixel from a corner: within 25 bits
    wire signed [25:0] e_y = $signed({ey_f[24], ey_f}) - eoy;
    // A triangle whose bounding box is within 2 x 2 pixels and holds no pixel centre it covers draws nothing (the tile
    // core tests the same edge values): it gets no entries, and the next record takes its place. A distant model is
    // mostly such triangles (Demolish Fist's helicopter in its intro wanted up to 1,349 entries of one tile, and the
    // sky drawn after it was dropped: a black box). Each edge's values at the box's four pixels are tested as the edge
    // is written (cv_*: its value at the first pixel and its steps; a clock later their sums' signs); cov keeps the
    // pixels that every edge so far has at or above zero.
    reg          sub_r;                 // a triangle whose box is within 2 x 2 pixels
    reg   [3:0]  cov;                   // its pixels (0,0) (1,0) (0,1) (1,1), those in the box, covered so far
    reg          cv_go;
    reg  [31:0]  cv_e;
    // (the steps read from eAs_r and eBs_r, which still hold the edge's at cv_go: the next edge's reach them two clocks
    // after G_W0, 2026-12-19, room: they were copied)
    wire signed [32:0] cv_e33 = {cv_e[31], cv_e};
    wire signed [32:0] cv_s1 = cv_e33 + eAs_r;
    wire signed [32:0] cv_s2 = cv_e33 + eBs_r;
    wire signed [32:0] cv_s3 = cv_s1 + eBs_r;
    // synthesis translate_off
    reg signed [21:0] cv_a_c, cv_b_c;
    always_ff @(posedge clk) begin
        if (st == G_W0 && wr_ok) begin cv_a_c <= eAs_r; cv_b_c <= eBs_r; end
        if (!rst && cv_go && (eAs_r != cv_a_c || eBs_r != cv_b_c)) $fatal(1, "aw2d_lb: an edge's steps moved before cv_go");
    end
    // synthesis translate_on
    always_ff @(posedge clk) begin
        cv_go <= st == G_W0 && wr_ok;
        if (st == G_W0 && wr_ok) cv_e <= e_ref;
        if (st == E_DET1) begin
            sub_r <= !rect_r && x1p - x0p <= 10'd1 && y1p - y0p <= 9'd1;
            cov   <= {x1p != x0p && y1p != y0p, y1p != y0p, x1p != x0p, 1'b1};
        end else if (cv_go) cov <= cov & {!cv_s3[32], !cv_s2[32], !cv_s1[32], !cv_e[31]};
    end

    // the record's first four beats
    wire  [2:0]  t_fmt = tcw_r[29:27];
    wire         t_pal = t_fmt == 3'd5 || t_fmt == 3'd6;
    wire         t_mip = tcw_r[31];
    reg  [16:0]  mip_ofs;
    always_comb begin
        case ({t_fmt == 3'd6, tsp_r[5:3]})
            4'h0: mip_ofs = 17'h00006;  4'h1: mip_ofs = 17'h00016;  4'h2: mip_ofs = 17'h00056;  4'h3: mip_ofs = 17'h00156;
            4'h4: mip_ofs = 17'h00556;  4'h5: mip_ofs = 17'h01556;  4'h6: mip_ofs = 17'h05556;  4'h7: mip_ofs = 17'h15556;
            4'h8: mip_ofs = 17'h00003;  4'h9: mip_ofs = 17'h0000b;  4'ha: mip_ofs = 17'h0002b;  4'hb: mip_ofs = 17'h000ab;
            4'hc: mip_ofs = 17'h002ab;  4'hd: mip_ofs = 17'h00aab;  4'he: mip_ofs = 17'h02aab;  default: mip_ofs = 17'h0aaab;
        endcase
        if (!(t_mip && !tcw_r[30] && t_fmt != 3'd5)) mip_ofs = 17'd0;
    end
    wire [20:0]  tex_addr = tcw_r[20:0] + {4'd0, mip_ofs};
    wire         bil   = g_tex && tsp_r[14:13] != 2'd0;   // bilinear (trilinear too: there is one level only)
    wire         bilv  = g_tex && (tsp_r[14:13] != 2'd0 || p240);  // filtered vertically
    wire         fillv = g_tex && p240 && list_tr;      // transparent texels take their vertical partner's colour
    // a mipmapped texture is square (its height from the width's field), a VQ one's codes after the smaller levels
    wire [63:0]  beat0 = {2'd0, ucl_r, list_tr, vcl_r, pz_r, zg_r, t_mip && tcw_r[30], fillv, bilv, bil, tcw_r[26:21], tsp_r[17], tsp_r[18], tsp_r[15], tsp_r[16],
                          t_mip ? tsp_r[5:3] : tsp_r[2:0], tsp_r[5:3],
                          t_pal || t_mip || !tcw_r[26], tcw_r[30], t_fmt,
                          13'd0, tsp_r[23:22] == 2'd0, tsp_r[7:6], isp_r[31:29], isp_r[26],
                          list_tr ? tsp_r[28:26] : 3'd0, list_tr ? tsp_r[31:29] : 3'd1,
                          tsp_r[19], tsp_r[20], g_tex && g_ofs, grad_r, g_tex, !rect_r};
    // an opaque polygon whose depth test or missing depth write needs the game's order (its entries' bit 61)
    wire         op_ord = !list_tr && !((isp_r[31:29] == 3'd4 || isp_r[31:29] == 3'd6) && !isp_r[26]);
    wire [63:0]  beat1 = {zg_r ? zmx_r : depth_r, vspan_r, tex_addr};
    wire [63:0]  beat2 = {2'd0, ofs_r, y1p, y0p, x1p, x0p};

    // which attributes the record holds: u v, a r g b, depth (after the edges)
    wire  [6:0]  present = {zg_r, {4{grad_r}}, {2{g_tex}}};
    function automatic [2:0] nxt(input [6:0] m, input [2:0] s);     // first present attribute at or after s; 7: none
        integer i;
        begin
            nxt = 3'd7;
            for (i = 6; i >= 0; i = i - 1)
                if (m[i] && i >= s) nxt = i[2:0];
        end
    endfunction

    // After the headers, an attribute's products, its writes or an edge's: the record's order is u v a r g b, the
    // edges, depth. Next: an attribute's products if there is room for them; else the attribute being divided, its
    // value and its steps (depth only after the edges); else the edges; else the tiles. (a, pv, inf, d, e: ak, pn_v,
    // dv_inf, dk, ek as they are after this clock)
    function automatic state_t disp(input [2:0] a, input pv, input inf, input [2:0] d, input [1:0] e, input rect);
        begin
            if (a != 3'd7 && !pv)                           disp = A_M0;
            else if (inf && (d != 3'd6 || rect || e == 2'd3)) disp = A_D0;
            else if (!rect && e != 2'd3)                    disp = G_M0;
            else                                            disp = B_INIT;
        end
    endfunction
    wire  [2:0]  ak_n = nxt(present, ak + 3'd1);         // A_M5: the attribute after this one

    // ------------------------------------------------------------------------------------------------ tiles
    reg  [21:0]  cram [0:511];          // per tile: {translucent entries, opaque entries}
    reg  [21:0]  cq;
    reg   [8:0]  ci;                    // the tile when clearing and when writing headers
    reg   [4:0]  tx;
    reg   [3:0]  ty;
    reg   [8:0]  trow;                  // ty * 20
    wire  [8:0]  tile = trow + {4'd0, tx};
    wire         c_idx = st == M_CLEAR || st == F_RD || st == F_WR || st == F_NEXT;
    wire  [8:0]  ca = c_idx ? ci : tile;
    reg          cwe;
    reg  [21:0]  cwd;
    always_ff @(posedge clk) begin
        if (cwe) cram[ca] <= cwd;
        cq <= cram[ca];
    end
    // (1535 a tile, 2026-12-06: Dolphin Blue's first stage wants up to 1,116 entries of one tile, its intro picture
    // drawn last over the stage built under it, and 1023 dropped the picture there: a box of the stage on the left)
    wire [10:0]  n_op = cq[10:0], n_tr = cq[21:11];
    wire         t_full = {1'b0, n_op} + {1'b0, n_tr} >= 12'd1535;
    reg  [19:0]  blk;                   // the tile's block, tile * 1536 (B_RD: the tile is set by then)
    // The depth a translucent triangle with a depth plane is sorted by, per tile (2026-12-11): its plane's value at
    // the tile's middle (wherever the triangle lies in it), kept within its corners' depths, not its first corner's.
    // A large triangle (a ground or a water surface drawn translucent, a veil over the screen) sorted by one corner
    // went before or after everything else whole, and where it then lay behind what was drawn before it, it failed
    // its depth test: Clay Challenge's black shapes on the ground and around its explosions, Bass Fishing's water
    // surface missing at the docks, a hole in Block Pong-Pong's tile (the owner, 2026-12-10). The value: at the first
    // tile from the record's (B_INIT .. B_Z2, the multiplier), then a step of 32 pixels a tile; as float bits in
    // three clocks a tile (B_K0 .. B_K2), as the tile core makes a pixel's depth.
    wire         kz = zg_r && list_tr;
    reg signed [39:0] zrow, zt;         // the plane at the row's first tile, at this tile
    reg  [30:0]  zc_r;
    reg          zcp_r;
    reg   [4:0]  zp_r;
    reg  [31:0]  zkf_r, key_r, zmn_r;
    function automatic [4:0] msb31(input [30:0] v);
        integer i;
        begin
            msb31 = 5'd0;
            for (i = 0; i < 31; i = i + 1) if (v[i]) msb31 = i[4:0];
        end
    endfunction
    wire signed [9:0] zk_e = $signed({5'd0, zp_r}) + $signed({2'd0, zexp_r}) - 10'sd27;
    wire [53:0]  zk_m = {zc_r, 23'd0} >> zp_r;
    wire signed [39:0] zstx = {{9{ddx_r[25]}}, ddx_r, 5'd0}, zsty = {{9{ddy_r[25]}}, ddy_r, 5'd0};
    // the next tile's depth, along the row or down to the next (one adder, 2026-12-19, room: there were two)
    wire         zb_x = tx != x1p[9:5];
    wire signed [39:0] zb_s = (zb_x ? zt : zrow) + (zb_x ? zstx : zsty);
    always_comb begin
        cwe = 1'b0;
        cwd = 22'd0;
        if (st == M_CLEAR) cwe = 1'b1;
        else if (st == B_CK && !uc_out && !t_full && wr_ok) begin
            cwe = 1'b1;
            cwd = list_tr ? {n_tr + 11'd1, n_op} : {n_tr, n_op + 11'd1};
        end
    end

    // ------------------------------------------------------------------------------------------------ the sequencer
    wire [31:0]  w = ta_data;
    wire         second = half != H_NONE;
    integer      i;
    always_ff @(posedge clk) begin
        done  <= 1'b0;
        dv_go <= 1'b0;
        c1_v  <= 1'b0;
        c2_v  <= c1_v;
        // float to fixed, second stage and landing
        c2_t    <= c_sh;
        c2_zero <= c1_f[30:23] == 8'd0 || (!c_r[9] && c_r > 10'sd33);
        c2_ovf  <= c1_f[30:23] != 8'd0 && c_r[9];
        c2_neg  <= c1_f[31];
        c2_dst  <= c1_dst;
        c2_fok  <= c1_e >= 8'd141 && c1_e <= 8'd157;
        c2_fs   <= (c1_e == 8'd141) ? 5'd1 : f_sc[4:0];
        c2_fm   <= f_sum[23] ? 23'h7fffff : f_sum[22:0];
        if (c2_v) begin
            case (c2_dst)
                D_X: begin
                    vx[3] <= c_val[23:0];
                    vfx[3] <= c2_neg ? -$signed({1'b0, c2_fm}) : $signed({1'b0, c2_fm});
                    vsx[3] <= (c_sat && !c2_zero && c2_fok) ? c2_fs : 5'd0;
                    if (c_sat && !c2_zero && !c2_fok) vbad[3] <= 1'b1;
                end
                D_Y: begin
                    vy[3] <= c_val[23:0];
                    vfy[3] <= c2_neg ? -$signed({1'b0, c2_fm}) : $signed({1'b0, c2_fm});
                    vsy[3] <= (c_sat && !c2_zero && c2_fok) ? c2_fs : 5'd0;
                    if (c_sat && !c2_zero && !c2_fok) vbad[3] <= 1'b1;
                end
                D_U: vu[3] <= c_val;
                D_V: vv[3] <= c_val;
            endcase
        end
        if (int_pend) begin
            int_pend <= 1'b0;
            vc[3] <= {face[0], mulhi(face[1], kint), mulhi(face[2], kint), mulhi(face[3], kint)};
        end
        s_k <= 1'b0; s_f <= 1'b0; s_o <= 1'b0; s_ko <= 1'b0; s_c <= 1'b0;
        if (s_c) begin
            if (s_cv) vs[3][8 * s_ci +: 8] <= satu8(sraw);
            else      vc[3][8 * s_ci +: 8] <= satu8(sraw);
        end
        if (s_k) begin kint <= satu8(sraw); int_pend <= 1'b1; end
        if (s_f) face[s_fi] <= satu8(sraw);
        if (s_o) fofs[s_fi] <= satu8(sraw);
        if (s_ko) begin kofs <= satu8(sraw); ofs_pend <= 1'b1; end
        if (ofs_pend) begin
            ofs_pend <= 1'b0;
            vs[3] <= {mulhi(fofs[1], kofs), mulhi(fofs[2], kofs), mulhi(fofs[3], kofs)};
        end
        if (finish) fin_pend <= 1'b1;
        eol <= 1'b0;
        if (lw_valid && lw_ready) lw_valid <= 1'b0;         // taken (a write below puts out the next)
        if (!lw_valid) lw_ent <= st == B_CK;                // held with the word

        if (rst) begin
            st <= M_RX; lw_valid <= 1'b0; in_list <= 1'b0; kind <= K_NONE; half <= H_NONE; wi <= 3'd0; cnt <= 3'd0;
            spar <= 1'b0; dv_inf <= 1'b0; pn_v <= 1'b0;
            fin_pend <= 1'b0; int_pend <= 1'b0; s_k <= 1'b0; s_f <= 1'b0; c2_v <= 1'b0; dropped <= 16'd0; vbad <= 4'd0;
            s_o <= 1'b0; s_ko <= 1'b0; ofs_pend <= 1'b0; s_c <= 1'b0;
            rot_c <= 2'd0; rotd <= 1'b0; c1_r <= 1'b0; c2_r <= 1'b0; zrs <= 1'b0;
            for (i = 0; i < 4; i = i + 1) begin face[i] <= 8'hff; fofs[i] <= 8'h00; end
            uc_x0 <= 6'd0; uc_x1 <= 6'd39; uc_y0 <= 5'd0; uc_y1 <= 5'd14; g_uc <= 2'd0;
        end else if (start) begin
            st <= M_CLEAR; ci <= 9'd0; in_list <= 1'b0; kind <= K_NONE; half <= H_NONE; wi <= 3'd0; cnt <= 3'd0;
            spar <= 1'b0; fin_pend <= 1'b0; rec_ptr <= rec_base; dropped <= 16'd0;
            uc_x0 <= 6'd0; uc_x1 <= 6'd39; uc_y0 <= 5'd0; uc_y1 <= 5'd14; g_uc <= 2'd0;
        end else begin
        case (st)
            M_CLEAR: begin
                ci <= ci + 9'd1;
                if (&ci) st <= M_RX;
            end
            // ---------------------------------------------------------------------------------------- words
            M_RX: begin
                if (fin_pend) begin
                    // three vertices of a strip that never ended are a triangle still
                    if (cnt == 3'd3) begin rect_r <= 1'b0; again <= 1'b0; ret <= R_FIN; st <= E_START; end
                    else begin ci <= 9'd0; st <= F_RD; end
                end else if (take) begin
                    wi <= wi + 3'd1;
                    if (wi == 3'd7) half <= second ? H_NONE : nhalf;
                    if (!second && wi == 3'd0) begin pcw <= w; st <= M_PCW; end
                    else if (half == H_GLOBAL) begin
                        // the face colour, then the face offset colour
                        sraw <= w; s_fi <= wi[1:0];
                        if (!wi[2]) s_f <= 1'b1; else s_o <= 1'b1;
                    end else if (half == H_SPRITE) begin
                        // C's y and depth, D's x and y, then the texture coordinates of A, B and C
                        case (wi)
                            3'd0: begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_Y; end
                            3'd1: begin vz[3] <= w; act <= ACT_SHIFT; st <= M_SETTLE; end
                            3'd2: begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_X; end
                            3'd3: begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_Y; end
                            3'd4: ;
                            default: begin
                                if (g_tex) begin
                                    c1_v <= 1'b1; c1_f <= {w[31:16], 16'd0}; c1_fb <= fb_u; c1_dst <= D_U;
                                    x2_f <= w[15:0]; x2_settle <= 1'b1; st <= M_X2;
                                    act <= wi == 3'd7 ? ACT_UVROTQ : ACT_UVROT;
                                end else if (wi == 3'd7) begin act <= ACT_QUAD; st <= M_SETTLE; end
                            end
                        endcase
                    end else if (half == H_FCOL) begin
                        // a textured vertex's float colours: A R G B, then the offset colour (its alpha not used)
                        if (wi != 3'd4) begin sraw <= w; s_c <= 1'b1; s_cv <= wi[2]; s_ci <= 2'd3 - wi[1:0]; end
                        if (wi == 3'd7) begin act <= ACT_VTX; st <= M_SETTLE; end
                    end else if (second) begin
                        // the second half of something not read
                    end else begin
                        case (cur)
                            C_UCLIP: case (wi)
                                3'd4: uc_x0 <= w[5:0];
                                3'd5: uc_y0 <= w[4:0];
                                3'd6: uc_x1 <= w[5:0];
                                3'd7: uc_y1 <= w[4:0];
                                default: ;
                            endcase
                            C_GPOLY, C_GSPR: begin
                                if (wi == 3'd1) isp_r <= w;
                                if (wi == 3'd2) tsp_r <= w;
                                if (wi == 3'd3) tcw_r <= w;
                                if (cur == C_GSPR) begin
                                    if (wi == 3'd4) sbase <= w;
                                    if (wi == 3'd5) sofs <= w[23:0];
                                end else if (face_ld && wi[2]) begin sraw <= w; s_f <= 1'b1; s_fi <= wi[1:0]; end
                            end
                            C_VPOLY: begin
                                case (wi)
                                    3'd1: begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_X; end
                                    3'd2: begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_Y; end
                                    3'd3: vz[3] <= w;
                                    3'd4: if (g_tex) begin
                                        c1_v <= 1'b1; c1_fb <= fb_u; c1_dst <= D_U;
                                        c1_f <= g_uv16 ? {w[31:16], 16'd0} : w;
                                        if (g_uv16) begin x2_f <= w[15:0]; x2_settle <= 1'b0; st <= M_X2; end
                                    end else if (g_flt) begin sraw <= w; s_c <= 1'b1; s_cv <= 1'b0; s_ci <= 2'd3; end
                                    3'd5: if (g_tex && !g_uv16) begin
                                        c1_v <= 1'b1; c1_f <= w; c1_fb <= fb_v; c1_dst <= D_V;
                                    end else if (!g_tex && g_flt) begin sraw <= w; s_c <= 1'b1; s_cv <= 1'b0; s_ci <= 2'd2; end
                                    // without a texture, float colours A R G B are words 4 to 7; with one they
                                    // follow in the second half
                                    3'd6: begin
                                        if (g_int) begin sraw <= w; s_k <= 1'b1; end
                                        else if (g_flt) begin
                                            if (!g_tex) begin sraw <= w; s_c <= 1'b1; s_cv <= 1'b0; s_ci <= 2'd1; end
                                        end else vc[3] <= w;
                                    end
                                    default: begin
                                        vs[3] <= (g_int || g_flt) ? 24'd0 : w[23:0];
                                        if (g_int && g_ofs && g_tex) begin sraw <= w; s_ko <= 1'b1; end
                                        if (g_flt && !g_tex) begin sraw <= w; s_c <= 1'b1; s_cv <= 1'b0; s_ci <= 2'd0; end
                                        if (!(g_flt && g_tex)) begin act <= ACT_VTX; st <= M_SETTLE; end
                                    end
                                endcase
                            end
                            C_VSPR: begin
                                // A, B and C's x
                                case (wi)
                                    3'd1, 3'd4, 3'd7: begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_X; end
                                    3'd2, 3'd5:       begin c1_v <= 1'b1; c1_f <= w; c1_fb <= 5'd8; c1_dst <= D_Y; end
                                    default:          begin vz[3] <= w; act <= ACT_SHIFT; st <= M_SETTLE; end
                                endcase
                            end
                            default: ;
                        endcase
                    end
                end
            end
            // the v of a 16-bit pair
            M_X2: begin
                c1_v <= 1'b1; c1_f <= {x2_f, 16'd0}; c1_fb <= fb_v; c1_dst <= D_V;
                st <= x2_settle ? M_SETTLE : M_RX;
            end
            // a parameter's first word
            M_PCW: begin
                if (pc_para != 3'd7 && cnt == 3'd3) begin
                    rect_r <= 1'b0; again <= 1'b0; ret <= R_PCW; st <= E_START;
                end else begin
                    st    <= M_RX;
                    cur   <= C_IGN;
                    nhalf <= H_NONE;
                    if (pc_para != 3'd7) begin cnt <= 3'd0; spar <= 1'b0; end
                    case (pc_para)
                        3'd0: begin in_list <= 1'b0; kind <= K_NONE; eol <= 1'b1; eol_list <= pc_list; end
                        3'd1: cur <= C_UCLIP;
                        3'd4, 3'd5: begin
                            g_uc <= pcw[17:16]; g_ucx0 <= uc_x0; g_ucx1 <= uc_x1; g_ucy0 <= uc_y0; g_ucy1 <= uc_y1;
                            in_list   <= 1'b1;
                            list_r    <= pc_list;
                            list_tr   <= pc_list == 3'd2;
                            list_skip <= pc_list == 3'd1 || pc_list == 3'd3;
                            if (pc_list == 3'd1 || pc_list == 3'd3) begin kind <= K_SKIP; vert64 <= 1'b1; end
                            else begin
                                g_tex <= pc_tex; g_ofs <= pc_ofs; g_gour <= pcw[1]; g_uv16 <= pcw[0]; g_int <= pc_col[1];
                                g_flt <= pc_col == 2'd1;
                                if (pc_para == 3'd5) begin
                                    kind <= K_SPRITE; vert64 <= 1'b1; unsup <= 1'b0; cur <= C_GSPR;
                                end else begin
                                    kind    <= K_POLY;
                                    vert64  <= pc_tex && (pc_col == 2'd1 || pc_vol);
                                    unsup   <= pc_vol;
                                    face_ld <= pc_col == 2'd2 && !pc_g64;
                                    cur     <= C_GPOLY;
                                    if (pc_g64) nhalf <= pc_vol ? H_SKIP : H_GLOBAL;
                                end
                            end
                        end
                        3'd7: begin
                            if (kind == K_POLY && !unsup) begin
                                cur <= C_VPOLY; eos <= pcw[28]; vbad[3] <= 1'b0;
                                if (g_flt && g_tex) nhalf <= H_FCOL;
                            end
                            else if (kind == K_SPRITE) begin cur <= C_VSPR; nhalf <= H_SPRITE; eos <= 1'b1; vbad[3] <= 1'b0; end
                            else if (kind != K_NONE && vert64) nhalf <= H_SKIP;
                        end
                        default: ;
                    endcase
                end
            end
            // the vertex's numbers have landed
            M_SETTLE: if (!conv_busy) begin
                ret <= R_RX;
                case (act)
                    ACT_SHIFT:  begin fan <= 1'b0; after <= AF_RX; st <= M_SHIFT; end
                    ACT_UVROT:  st <= M_UVROT;
                    ACT_UVROTQ: st <= M_UVROT;
                    ACT_QUAD:   begin cnt <= 3'd3; st <= M_CHK0; end
                    default: begin
                        if (cnt < 3'd3) begin
                            cnt <= cnt + 3'd1; fan <= 1'b0; st <= M_SHIFT;
                            after <= (cnt == 3'd2 && eos) ? AF_EMIT : AF_VDONE;
                            again <= 1'b0;
                        end else if (cnt == 3'd3) begin
                            // the fourth vertex: with the strip's end it may close a rectangle
                            if (eos) st <= M_CHK0;
                            else begin rect_r <= 1'b0; again <= 1'b1; st <= E_START; end
                        end else begin
                            fan <= 1'b0; after <= AF_EMIT; again <= 1'b0; st <= M_SHIFT;
                        end
                    end
                endcase
            end
            M_SHIFT: begin
                rect_r <= 1'b0;
                st <= after == AF_RX ? M_RX : after == AF_VDONE ? M_VDONE : E_START;
            end
            M_UVROT: begin
                if (act == ACT_UVROTQ) begin cnt <= 3'd3; st <= M_CHK0; end
                else st <= M_RX;
            end
            M_VDONE: begin
                if (eos) begin cnt <= 3'd0; spar <= 1'b0; end
                st <= M_RX;
            end
            // a strip of four or a sprite: one rectangle?
            M_CHK0: begin
                pos_ok <= vbad == 4'd0 && (vfar == 4'd0 || far_ok) && vzq[1] && vzq[2] && (sprite ? perim_rect : zq3 && strip_rect);
                cc_ok  <= gour ? cols_cont : cq3;
                ak <= 3'd0; st <= M_CHK1;
            end
            M_CHK1: begin c_s1 <= a3 - a0; c_s2 <= da1 + da2; ak <= 3'd1; st <= M_CHK2; end
            M_CHK2: begin cu_ok <= cont_ok; c_s1 <= a3 - a0; c_s2 <= da1 + da2; st <= M_CHK3; end
            M_CHK3: begin cv_ok <= cont_ok; st <= M_CHK4; end
            M_CHK4: begin
                rect_r <= is_rect;
                again  <= !is_rect;
                st     <= E_START;
            end
            // ---------------------------------------------------------------------------------------- a primitive
            // the triangle of vertices 0..2, or the rectangle they and the arriving vertex make
            E_START: begin
                dx1 <= vx[1] - vx[0]; dy1 <= vy[1] - vy[0];
                dx2 <= vx[2] - vx[0]; dy2 <= vy[2] - vy[0];
                xl01 <= x01_lt ? kx(vx[0]) : kx(vx[1]); xh01 <= x01_lt ? kx(vx[1]) : kx(vx[0]);
                yl01 <= y01_lt ? ky(vy[0], p240) : ky(vy[1], p240); yh01 <= y01_lt ? ky(vy[1], p240) : ky(vy[0], p240);
                vl01 <= v01_lt ? $signed(vv[0][25:12]) : $signed(vv[1][25:12]); vh01 <= v01_lt ? kc(vv[1]) : kc(vv[0]);
                ul01 <= u01_lt ? $signed(vu[0][25:12]) : $signed(vu[1][25:12]); uh01 <= u01_lt ? kc(vu[1]) : kc(vu[0]);
                // (after the corners were turned round: the depth and colours stay the first corner's as sent. Sorting a
                // far triangle by its corner in range instead fixed Knights of Valour's summon glow at 5,410 vblanks but
                // hid its beast at 5,320 and holed its swirl at 5,210: tried and taken out, 2026-12-04)
                if (!rotd) begin
                    bad_r   <= vbad[0] || vbad[1] || vbad[2] || (rect_r && vbad[3]) || far_bad;
                    grad_r  <= gour && !(vcq[1] && vcq[2] && (!rect_r || cq3));
                    flat_r  <= sprite ? sbase : gour ? vc[0] : rect_r ? vc[3] : vc[2];
                    ofs_r   <= sprite ? sofs  : gour ? vs[0] : rect_r ? vs[3] : vs[2];
                    depth_r <= vz[0][31] ? 32'd0 : vz[0];
                end
                zg_r    <= zg_now;
                zmx_r   <= zcmax;
                zmn_r   <= zcmin;
                pz_r    <= zg_now && g_tex;
                shu_r   <= 6'd0; shv_r <= 6'd0;
                zexp_r  <= zg_now ? zE : 8'd0;
                znk_r   <= 1'b0;
                zrs     <= 1'b0;
                ze_r[0] <= ze0; ze_r[1] <= ze1; ze_r[2] <= ze2; zE_r <= zE;
                c1_r <= far_go && vfar[1]; c2_r <= far_go && vfar[2]; fs_r <= fs_n;
                if (!rotd) rot_t <= rot_n;
                st <= !far_go ? E_MM : (!rotd && rot_n != 2'd0) ? E_ROT : E_FD0;
            end
            // far corners: turned round rot_t places, then E_START again
            E_ROT: if (rot_c == rot_t) begin rotd <= 1'b1; st <= E_START; end
                   else rot_c <= (rot_c == 2'd2) ? 2'd0 : rot_c + 2'd1;
            // far corners: the deltas to them at scale fs_r (the far coordinate's at it, corner 0's shifted down)
            E_FD0: begin if (c1_r) dx1 <= fd_d; st <= E_FD1; end
            E_FD1: begin if (c1_r) dy1 <= fd_d; st <= E_FD2; end
            E_FD2: begin if (c2_r) dx2 <= fd_d; st <= E_FD3; end
            E_FD3: begin if (c2_r) dy2 <= fd_d; st <= E_MM; end
            E_MM: begin
                xl <= xl01 < kx(vx[2]) ? xl01 : kx(vx[2]); xh <= xh01 > kx(vx[2]) ? xh01 : kx(vx[2]);
                yl <= yl01 < ky(vy[2], p240) ? yl01 : ky(vy[2], p240); yh <= yh01 > ky(vy[2], p240) ? yh01 : ky(vy[2], p240);
                vl <= vl01 < $signed(vv[2][25:12]) ? vl01 : $signed(vv[2][25:12]); vh <= vh01 > kc(vv[2]) ? vh01 : kc(vv[2]);
                ul <= ul01 < $signed(vu[2][25:12]) ? ul01 : $signed(vu[2][25:12]); uh <= uh01 > kc(vu[2]) ? uh01 : kc(vu[2]);
                zf[0] <= zf_n;
                st <= E_BOX;
            end
            E_BOX: begin
                x0p <= bx_0[9:0]; x1p <= bx_1[9:0]; y0p <= by_0[8:0]; y1p <= by_1[8:0];
                empty_r <= bx_0 > bx_1 || by_0 > by_1;
                vlo14 <= vl; vhi15 <= $signed({vh[14], vh[14:1]}) + $signed({14'd0, vh[0]}) - 15'sd1;
                ulo14 <= ul; uhi15 <= $signed({uh[14], uh[14:1]}) + $signed({14'd0, uh[0]}) - 15'sd1;
                ma <= {{2{dx1[24]}}, dx1}; mb <= dy2;
                zf[1] <= zf_n;
                st <= E_DET1;
            end
            E_DET1: begin
                ex <= $signed({7'd0, x0p, 8'h80}) - $signed({vx[0][23], vx[0]});
                ey <= (p240 ? $signed({7'd0, {1'b0, y0p} + 10'd1, 8'h00}) : $signed({8'd0, y0p, 8'h80}))
                      - $signed({vy[0][23], vy[0]});
                ma <= {{2{dx2[24]}}, dx2}; mb <= dy1;
                zf[2] <= zf_n;
                vhm15 <= (vhi15 < $signed({vlo14[13], vlo14})) ? $signed({vlo14[13], vlo14}) : vhi15;
                uhm15 <= (uhi15 < $signed({ulo14[13], ulo14})) ? $signed({ulo14[13], ulo14}) : uhi15;
                st <= E_DET2;
            end
            E_DET2: begin
                acc <= mp_f;
                vcl_r <= vcl_ok; vlo_r <= vcl_ok ? vlo14[11:0] : 12'd0; vspan_r <= vcl_ok ? vsp16[10:0] : 11'd0;
                ucl_r <= ucl_ok; ulo_r <= ucl_ok ? ulo14[11:0] : 12'd0; uspan_r <= ucl_ok ? usp16[10:0] : 11'd0;
                st <= E_DET3;
            end
            E_DET3: begin ny <= ad_s; st <= E_CHK; end
            E_CHK: begin
                sdet  <= det[50];
                den   <= det[50] ? -det[49:0] : det[49:0];
                beats <= 5'd0;
                st <= (bad_r || empty_r || det == 51'sd0 || culled || rec_ptr + 24'd32 > rec_end) ? E_DONE : pz_r ? P_SH : E_H0;
                pk <= 3'd0;
            end
            // perspective: the scales, then u and v times the depth for the three corners, one product a clock
            P_SH: begin
                if (pk != 3'd0) begin lu <= lu_n; lv <= lv_n; end
                pk <= pk + 3'd1;
                if (pk == 3'd3) begin
                    shu_r <= lu_n > 6'd24 ? lu_n - 6'd24 : 6'd0;
                    shv_r <= lv_n > 6'd24 ? lv_n - 6'd24 : 6'd0;
                    pk <= 3'd0; st <= P_M;
                end
            end
            P_M: begin
                ma <= (pk < 3'd3) ? {vu[pv][25], vu[pv]} : {vv[pv][25], vv[pv]};
                mb <= {1'b0, zf[pv]};
                if (pk >= 3'd2) begin
                    case (pk - 3'd2)
                        3'd0: pu_s[0] <= mp_s[25:0];
                        3'd1: pu_s[1] <= mp_s[25:0];
                        3'd2: pu_s[2] <= mp_s[25:0];
                        3'd3: pv_s[0] <= mp_s[25:0];
                        3'd4: pv_s[1] <= mp_s[25:0];
                        default: pv_s[2] <= mp_s[25:0];
                    endcase
                end
                pk <= pk + 3'd1;
                if (pk == 3'd7) st <= E_H0;
            end
            E_H0: if (wr_ok) begin lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= beat0; st <= E_H1; end
            E_H1: if (wr_ok) begin lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= beat1; st <= E_H2; end
            E_H2: if (wr_ok) begin lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= beat2; st <= E_H3; end
            E_H3: if (wr_ok) begin
                lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= {vlo_r, shv_r, shu_r, zexp_r, flat_r};
                beats <= 5'd4; ak <= nxt(present, 3'd0); ek <= 2'd0; dv_inf <= 1'b0; pn_v <= 1'b0;
                st <= disp(nxt(present, 3'd0), 1'b0, 1'b0, 3'd0, 2'd0, rect_r);
            end
            // an attribute's plane through the three vertices: the steps
            A_M0: begin ma <= da1; mb <= dy2; st <= A_M1; end
            A_M1: begin ma <= da2; mb <= dy1; st <= A_M2; end
            // (with far corners each product shifted down by the other delta's scale: mp_f)
            A_M2: begin acc <= mp_f; ma <= da2; mb <= dx1; st <= A_M3; end
            A_M3: begin nxr <= ad_s; ma <= da1; mb <= dx2; st <= A_M4; end
            A_M4: begin acc <= mp_f; st <= A_M5; end
            A_M5: begin
                ny <= ad_s;
                if (!dv_inf) begin dv_go <= 1'b1; dv_inf <= 1'b1; dk <= ak; end
                else begin pn_v <= 1'b1; pn_k <= ak; end
                ak <= ak_n;
                // after it: dividing (it now or the one before), with it waiting in pn_ if the dividers were busy
                st <= disp(ak_n, dv_inf, 1'b1, dv_inf ? dk : ak, ek, rect_r);
            end
            // the steps are there: the waiting attribute's division starts
            A_D0: if (dv_both) begin
                if (z_halve) begin
                    // a sliver's depth: divided again on a scale one up
                    den <= {den[48:0], 1'b0}; zf[0] <= {1'b0, zf[0][23:1]}; zexp_r <= zexp_r + 8'd1;
                    if (pz_r) begin shu_r <= shu_r - 6'd1; shv_r <= shv_r - 6'd1; end
                    zrs <= 1'b1; dv_go <= 1'b1; znk_r <= 1'b1;
                end else begin
                    ddx_r <= dvx_res; ddy_r <= dvy_res; rk <= dk; zsat_r <= dvx_sat || dvy_sat;
                    if (dk == 3'd6 && (dvx_sat || dvy_sat)) znk_r <= 1'b1;
                    if (pn_v) begin dv_go <= 1'b1; dk <= pn_k; pn_v <= 1'b0; end
                    else dv_inf <= 1'b0;
                    st <= A_D2;
                end
            end
            // and its value at the first pixel's centre; the second word (the step down) goes out meanwhile
            A_D2: if (wr_ok) begin
                ma <= {ddx_r[25], ddx_r}; mb <= ex;
                lw_valid <= 1'b1; lw_addr <= rec_a;
                lw_data <= {15'd0, rk == 3'd0 ? {ulo_r, uspan_r} : 23'd0, ddy_r};
                st <= A_R0;
            end
            A_R0: begin ma <= {ddy_r[25], ddy_r}; mb <= ey; st <= A_R1; end
            A_R1: begin acc <= mp_f; st <= A_R2; end
            A_R2: begin sum_r <= ad_s; st <= A_R3; end
            A_R3: begin
                // colours: + 0.5 to round; u and v of a bilinear primitive: half a texel back; depth as it is
                ref_r <= {{2{ar0[25]}}, ar0, 4'd0} + sum_r[39:8] +
                         ((rk >= 3'd2 && rk != 3'd6) ? 32'h8000 : !pz_r && (rk == 3'd0 ? bil : rk == 3'd1 && bilv) ? 32'hffff8000 : 32'd0);
                st <= A_W0;
            end
            A_W0: if (wr_ok) begin
                lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= {5'd0, rk == 3'd6 && zsat_r, ddx_r, ref_r};
                beats <= beats + 5'd2; st <= (rk == 3'd6 && zrs) ? Z_W3 : disp(ak, pn_v, dv_inf, dk, ek, rect_r);
            end
            // the depth went on a coarser scale: beat 3 again (zexp_r, shu_r, shv_r)
            Z_W3: if (wr_ok) begin
                lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= {vlo_r, shv_r, shu_r, zexp_r, flat_r};
                zrs <= 1'b0; st <= disp(ak, pn_v, dv_inf, dk, ek, rect_r);
            end
            // a triangle's edge: its value at the first pixel's centre has 16 fraction bits and the core keeps 8;
            // rounding down keeps the sign, and the steps are whole
            G_M0: begin ma <= {eA[25], eA}; mb <= e_x[24:0]; st <= G_M1; end
            G_M1: begin ma <= {eB[25], eB}; mb <= e_y[24:0]; st <= G_M2; end
            G_M2: begin acc <= mp_f; st <= G_M3; end
            // the value at the first pixel; the second word (the step down) goes out meanwhile
            G_M3: if (wr_ok) begin
                sum_r <= ad_s;
                lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= {38'd0, {4{eBs_r[21]}}, eBs_r};
                st <= G_W0;
            end
            G_W0: if (wr_ok) begin
                lw_valid <= 1'b1; lw_addr <= rec_a; lw_data <= {6'd0, {4{eAs_r[21]}}, eAs_r, e_ref};
                beats <= beats + 5'd2; ek <= ek + 2'd1;
                st <= ek == 2'd2 ? disp(ak, pn_v, dv_inf, dk, 2'd3, rect_r) : G_M0;
            end
            // an entry in every tile the bounding box touches
            B_INIT: begin
                tx <= x0p[9:5]; ty <= y0p[8:5];
                trow <= {1'b0, y0p[8:5], 4'd0} + {3'd0, y0p[8:5], 2'd0};
                ma <= {ddx_r[25], ddx_r}; mb <= 25'sd16 - $signed({20'd0, x0p[4:0]});
                st <= kz ? B_Z0 : B_RD;
            end
            // the depth plane at the first tile's middle (ref_r, ddx_r and ddy_r are still the depth's: it is the
            // last attribute divided)
            B_Z0: begin ma <= {ddy_r[25], ddy_r}; mb <= 25'sd16 - $signed({20'd0, y0p[4:0]}); st <= B_Z1; end
            B_Z1: begin acc <= mp_f; st <= B_Z2; end
            B_Z2: begin
                zrow <= {{8{ref_r[31]}}, ref_r} + acc[39:0] + mp[39:0];
                zt   <= {{8{ref_r[31]}}, ref_r} + acc[39:0] + mp[39:0];
                st <= B_RD;
            end
            // (a triangle within 2 x 2 pixels that covers none of them: no entries, its record's place not kept)
            B_RD: begin
                blk <= {1'b0, tile, 10'd0} + {2'd0, tile, 9'd0};
                zc_r  <= zt[39] ? 31'd0 : (|zt[38:31]) ? 31'h7fffffff : zt[30:0];
                zcp_r <= !zt[39] && zt != 40'sd0;
                uc_out <= g_uc[1] && (g_uc[0] == ({1'b0, tx} >= g_ucx0 && {1'b0, tx} <= g_ucx1 &&
                                                   {1'b0, ty} >= g_ucy0 && {1'b0, ty} <= g_ucy1));
                st <= (sub_r && cov == 4'd0) ? E_DONE : kz ? B_K0 : B_CK;
            end
            B_K0: begin zp_r <= msb31(zc_r); st <= B_K1; end
            B_K1: begin
                zkf_r <= (!zcp_r || zk_e <= 10'sd0) ? 32'd0 : (zk_e >= 10'sd255) ? 32'h7f7fffff : {1'b0, zk_e[7:0], zk_m[22:0]};
                st <= B_K2;
            end
            B_K2: begin key_r <= zkf_r > zmx_r ? zmx_r : zkf_r < zmn_r ? zmn_r : zkf_r; st <= B_CK; end
            B_CK: begin
                if (uc_out) st <= B_NEXT;
                else if (t_full) begin if (!(&dropped)) dropped <= dropped + 16'd1; st <= B_NEXT; end
                else if (wr_ok) begin
                    lw_valid <= 1'b1;
                    lw_addr  <= ent_base + {4'd0, blk} + (list_tr ? {13'd0, 11'd1535 - n_tr} : {13'd0, n_op});
                    lw_data  <= {2'd0, op_ord, beats, rec_ptr, kz ? key_r : znk_r ? 32'h7f7fffff : beat1[63:32]};
                    st       <= B_NEXT;
                end
            end
            B_NEXT: begin
                if (zb_x) begin tx <= tx + 5'd1; zt <= zb_s; st <= B_RD; end
                else if (ty != y1p[8:5]) begin
                    tx <= x0p[9:5]; ty <= ty + 4'd1; trow <= trow + 9'd20; st <= B_RD;
                    zrow <= zb_s; zt <= zb_s;
                end else begin
                    rec_ptr <= rec_a;
                    st <= E_DONE;
                end
            end
            // (far corners: first turned back, a place a clock, rot_go)
            E_DONE: if (rot_c != 2'd0) rot_c <= (rot_c == 2'd2) ? 2'd0 : rot_c + 2'd1;
            else begin
                pz_r <= 1'b0;
                rotd <= 1'b0; c1_r <= 1'b0; c2_r <= 1'b0;
                spar <= !spar;                      // the strip's next triangle
                if (again) begin
                    // the second triangle of four vertices: of a strip, or of a sprite's fan
                    again <= 1'b0; cnt <= 3'd4; fan <= sprite; after <= AF_EMIT; st <= M_SHIFT;
                end else begin
                    case (ret)
                        R_PCW:   begin cnt <= 3'd0; spar <= 1'b0; st <= M_PCW; end
                        R_FIN:   begin cnt <= 3'd0; spar <= 1'b0; st <= M_RX; end
                        default: begin if (eos) begin cnt <= 3'd0; spar <= 1'b0; end st <= M_RX; end
                    endcase
                end
            end
            // ---------------------------------------------------------------------------------------- headers
            F_RD: begin blk <= {1'b0, ci, 10'd0} + {2'd0, ci, 9'd0}; st <= F_WR; end
            F_WR: if (wr_ok) begin
                lw_valid <= 1'b1; lw_addr <= hdr_base + {15'd0, ci};
                lw_data  <= {8'd0, ent_base + {4'd0, blk}, 5'd0, n_tr, 5'd0, n_op};
                st <= F_NEXT;
            end
            // done once the last header is taken
            F_NEXT: if (ci != 9'd299 || wr_ok) begin
                ci <= ci + 9'd1;
                if (ci == 9'd299) begin fin_pend <= 1'b0; done <= 1'b1; st <= M_RX; end
                else st <= F_RD;
            end
            default: st <= M_RX;
        endcase

        // the vertices move up: a strip's shift, or a fan's (vertex 0 stays, the arriving corner's texture
        // coordinates are worked out)
        if (st == M_SHIFT) begin
            if (!fan) begin
                vx[0] <= vx[1]; vy[0] <= vy[1]; vz[0] <= vz[1]; vu[0] <= vu[1]; vv[0] <= vv[1];
                vc[0] <= vc[1]; vs[0] <= vs[1]; vbad[0] <= vbad[1];
                vfx[0] <= vfx[1]; vfy[0] <= vfy[1]; vsx[0] <= vsx[1]; vsy[0] <= vsy[1];
            end
            vx[1] <= vx[2]; vy[1] <= vy[2]; vz[1] <= vz[2]; vu[1] <= vu[2]; vv[1] <= vv[2];
            vc[1] <= vc[2]; vs[1] <= vs[2]; vbad[1] <= vbad[2];
            vfx[1] <= vfx[2]; vfy[1] <= vfy[2]; vsx[1] <= vsx[2]; vsy[1] <= vsy[2];
            vx[2] <= vx[3]; vy[2] <= vy[3]; vz[2] <= vz[3];
            vu[2] <= fan ? fan_u : vu[3]; vv[2] <= fan ? fan_v : vv[3];
            vc[2] <= vc[3]; vs[2] <= vs[3]; vbad[2] <= vbad[3];
            vfx[2] <= vfx[3]; vfy[2] <= vfy[3]; vsx[2] <= vsx[3]; vsy[2] <= vsy[3];
            vbad[3] <= 1'b0;
            vzq[1] <= vzq[2]; vcq[1] <= vcq[2];
            vzq[2] <= zq3;    vcq[2] <= cq3;
            x10 <= fan ? x20 : x21; x20 <= fan ? x30 : x31; x21 <= x32;
            y10 <= fan ? y20 : y21; y20 <= fan ? y30 : y31; y21 <= y32;
        end
        // far corners: the corners turned round one place (corner 0 takes corner 1's, ...), until corner 0 is in
        // range; turned back after the triangle
        if (rot_go) begin
            vx[0] <= vx[1]; vy[0] <= vy[1]; vz[0] <= vz[1]; vu[0] <= vu[1]; vv[0] <= vv[1];
            vc[0] <= vc[1]; vs[0] <= vs[1]; vbad[0] <= vbad[1];
            vfx[0] <= vfx[1]; vfy[0] <= vfy[1]; vsx[0] <= vsx[1]; vsy[0] <= vsy[1];
            vx[1] <= vx[2]; vy[1] <= vy[2]; vz[1] <= vz[2]; vu[1] <= vu[2]; vv[1] <= vv[2];
            vc[1] <= vc[2]; vs[1] <= vs[2]; vbad[1] <= vbad[2];
            vfx[1] <= vfx[2]; vfy[1] <= vfy[2]; vsx[1] <= vsx[2]; vsy[1] <= vsy[2];
            vx[2] <= vx[0]; vy[2] <= vy[0]; vz[2] <= vz[0]; vu[2] <= vu[0]; vv[2] <= vv[0];
            vc[2] <= vc[0]; vs[2] <= vs[0]; vbad[2] <= vbad[0];
            vfx[2] <= vfx[0]; vfy[2] <= vfy[0]; vsx[2] <= vsx[0]; vsy[2] <= vsy[0];
            x10 <= x21; x20 <= x10; x21 <= x20;
            y10 <= y21; y20 <= y10; y21 <= y20;
        end
        // a sprite's texture coordinates arrive after its corners
        if (st == M_UVROT) begin
            vu[0] <= vu[1]; vv[0] <= vv[1];
            vu[1] <= vu[2]; vv[1] <= vv[2];
            vu[2] <= vu[3]; vv[2] <= vv[3];
        end
        end
    end
    // synthesis translate_off
    always_ff @(posedge clk)
        if (!rst && (st == E_DET3 || st == E_CHK) && (pn_v || dv_go))
            $fatal(1, "aw2d_lb: a division waiting or starting while ny holds the area");
    always_ff @(posedge clk)
        if ({x10, x20, x21, y10, y20, y21} != {ceq(vx[1], vx[0], vsx[1], vsx[0], vfx[1], vfx[0]),
             ceq(vx[2], vx[0], vsx[2], vsx[0], vfx[2], vfx[0]), ceq(vx[2], vx[1], vsx[2], vsx[1], vfx[2], vfx[1]),
             ceq(vy[1], vy[0], vsy[1], vsy[0], vfy[1], vfy[0]), ceq(vy[2], vy[0], vsy[2], vsy[0], vfy[2], vfy[0]),
             ceq(vy[2], vy[1], vsy[2], vsy[1], vfy[2], vfy[1])})
            $fatal(1, "aw2d_lb: a corner equality flag differs from its comparison");
    // synthesis translate_on
endmodule

// aw2d_lb_div: n * 4096 / d rounded to nearest (d > 0, the triangle's |det|), the sign of n times that of det (neg_d),
// as a signed 26-bit number whose magnitude saturates at 2^25 - 1 (n below 2^52, d below 2^50). Long division two quotient bits a clock: of the
// remainder and the next two bits t, the largest of 0, d, 2d and 3d not above it is taken (d3 = 3d). 16 clocks from go to
// done, 3 for a zero n; the result holds until the next go.
module aw2d_lb_div (
    input                    clk,
    input                    rst,
    input                    go,
    input  signed [52:0]     n,
    input                    neg_d,
    input         [49:0]     den,
    input         [51:0]     den3,
    output reg               done,
    output signed [25:0]     res,
    output                   sat_o          // the result saturated (held with it)
);
    reg          busy, sat, neg, zero;
    reg   [1:0]  ph;
    // (2026-12-19, room: the numerator |n| * 4096 + d / 2 made at go in one adder, straight into rem and lo, where the
    // quotient's bits also gather: there were |n|, the sum and the quotient in registers of their own, and the
    // saturation's compare; the clocks are the same, the result read only when done)
    reg  [49:0]  rem;
    reg  [25:0]  lo;
    reg   [3:0]  cnt;
    wire [51:0]  t  = {rem, lo[25:24]};
    wire [52:0]  t1 = {1'b0, t} - {3'd0, den};
    wire [52:0]  t2 = {1'b0, t} - {2'd0, den, 1'b0};
    wire [52:0]  t3 = {1'b0, t} - {1'b0, den3};
    // |n| * 4096 + den[49:1]: |n| = (n ^ sign) + sign, the low 12 bits den[12:1] (no carry out of them)
    wire [51:0]  nsum = (n[51:0] ^ {52{n[52]}}) + {15'd0, den[49:13]} + {51'd0, n[52]};
    wire [24:0]  mag = sat ? 25'h1ffffff : lo[24:0];
    assign res = zero ? 26'sd0 : neg ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
    assign sat_o = sat && !zero;
    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin busy <= 1'b0; ph <= 2'd0; end
        else if (go) begin
            // the remainder starts as the sum's bits 63..26 (the quotient's bit 25 is 0 unless it saturates: below d
            // then), bits 25..0 below it in lo
            rem   <= {12'd0, nsum[51:14]};
            lo    <= {nsum[13:0], den[12:1]};
            neg   <= n[52] ^ neg_d;
            zero  <= n == 53'sd0;
            busy  <= 1'b0;
            ph    <= 2'd1;
        end else if (ph == 2'd1) begin
            ph  <= 2'd2;
        end else if (ph == 2'd2) begin
            // saturated: the sum's bits 63..25 at least d, that is t (its bits 63..24) at least 2d
            sat  <= !t2[52];
            cnt  <= 4'd13;
            ph   <= 2'd0;
            busy <= !zero;
            done <= zero;
        end else if (busy) begin
            // two quotient bits a clock into lo's bottom as its bits move up: after 13 steps lo is the quotient
            if (!t3[52])      begin rem <= t3[49:0]; lo <= {lo[23:0], 2'd3}; end
            else if (!t2[52]) begin rem <= t2[49:0]; lo <= {lo[23:0], 2'd2}; end
            else if (!t1[52]) begin rem <= t1[49:0]; lo <= {lo[23:0], 2'd1}; end
            else              begin rem <= t[49:0];  lo <= {lo[23:0], 2'd0}; end
            cnt <= cnt - 4'd1;
            if (cnt == 4'd1) begin busy <= 1'b0; done <= 1'b1; end
        end
    end
endmodule

// aw2d_core.sv: the tile core of the 2D renderer. Experiment: how small can a renderer be that draws the Atomiswave
// games whose pictures are flat (one depth per polygon), at 480i?
//
// The screen is 20 x 15 tiles of 32 x 32 pixels. With LINE_STEP = 2 only the lines of the current field are drawn, 16
// of a tile's 32. For each tile the core reads a header and a list of entries from the list memory, sorts the
// translucent entries far to near by their depth (stable: a merge sort), and draws every entry's primitive. The
// primitives' records are fetched ahead into four buffers, and the next primitive is unpacked (its attribute values
// at its first pixel in the tile worked out) while the current one is walked; the walker goes on to it at once when
// the stages after it need nothing new (see "record"). The walker walks the pixels one a clock into the texture unit
// (aw2d_tex, which queues them while their texels are fetched), then through shading, depth test and blend into the
// tile's buffer. A finished tile is sent out a pixel a clock (fb_*) from the second buffer while the next tile is drawn.
//
// Primitives are prepared by the list builder (aw2d_lb.sv): a screen-aligned rectangle or a triangle, with one depth,
// affine texture coordinates and, optionally, colour gradients, and a triangle's depth per pixel; a textured
// triangle with a depth plane has its texture coordinates perspective-correct (see "perspective" below), and a
// primitive may have fog by the table (see "fog").
//
// List memory, 64-bit words:
//   header (hdr_base + tile):  [10:0] opaque entries, [26:16] translucent entries, [55:32] address of the tile's
//                              block of 1536 entries. Opaque entries are stored upwards from the block's start,
//                              translucent ones downwards from its end, so a list builder can add to either as the
//                              polygons arrive; a tile has at most 1535 entries (read in bursts of up to 128).
//   entry:                     [31:0] depth (float bits, positive; an opaque one's: its nearest), [55:32] record address,
//                              [60:56] record beats, [61] opaque: its tile's opaque entries are drawn in the game's order
//   record:
//     beat 0  [0] triangle  [1] textured  [2] colour gradients  [3] offset colour  [4] use alpha  [5] ignore texture
//             alpha  [8:6] source factor  [11:9] destination factor  [12] no depth write  [15:13] depth test
//             [17:16] shading  [18] fog by the table  [34:32] texel format  [35] VQ  [36] twiddled  [39:37] width
//             [42:40] height
//             [43] clamp u  [44] clamp v  [45] flip u  [46] flip v  [52:47] palette select  [53] filter across u
//             [54] filter across v (bilinear filtering sets both; a 240p picture sets [54] for every texture)
//             [55] a texel with alpha 0 takes the colour of the texel above or below it (240p, translucent)
//             [56] VQ codes after the smaller mip levels'  [57] depth per pixel (a depth plane follows the edges)
//             [58] perspective: the u and v planes are of u / w and v / w (scaled down by beat 3's shifts)
//             [59] 240p: v is kept within texel rows beat 3 [63:52] (signed) to that plus beat 1 [31:21]
//             [61] 240p: u is kept within texel columns u's second word [48:37] (signed) to that plus [36:26]
//     beat 1  [20:0] texture address / 8   [31:21] ([59]) texel rows after the first   [63:32] depth (with [57]:
//             the nearest of the triangle's corners' depths, for the early depth check only)
//     beat 2  [9:0] x0  [19:10] x1  [28:20] y0  [37:29] y1 (inclusive)  [61:38] offset colour RGB
//     beat 3  [31:0] colour ARGB (when there are no gradients)  [39:32] the depth plane's exponent
//             [45:40] [51:46] perspective: the u and v planes' shifts  [63:52] ([59]) the first texel row
//     then two beats per attribute that is present, in this order: u, v (textured), a, r, g, b (gradients),
//     edge 0, 1, 2 (triangle), depth (with [57]):   first [31:0] value at pixel (x0, y0), [57:32] step per pixel in x,
//                                ([58] of the depth's: its steps saturated, no early depth check);
//                                second [25:0] step per line in y (u's: [48:37] [36:26] with [61])
//     The depth plane is 16 times a depth on a scale where 2^27 is 1.0 times 2^(exponent - 127); a pixel's value
//     becomes float bits for the test (0 where it is not above zero).
//     u and v are in texels with 16 fraction bits, colours 0..255 with 16 fraction bits; a pixel is inside a triangle
//     when no edge value is negative. A coordinate that is filtered is half a texel back: the integer part is the
//     first of the two texels, the fraction the second one's weight.
module aw2d_core #(
    parameter LINE_STEP = 2                 // 2: one field's lines; 1: every line
) (
    input             clk,
    input             rst,
    input             start,                // one clock: draw a picture
    input             field,                // LINE_STEP = 2: 0 even lines, 1 odd lines
    input      [23:0] hdr_base,
    input      [31:0] bg_argb,
    input      [31:0] bg_depth,
    input             presort,              // the game sends this picture's translucent polygons in drawing order (held)
    output reg        busy,
    output reg        lm_req,               // read lm_len words from lm_addr; held until lm_ack
    output reg [23:0] lm_addr,
    output reg  [7:0] lm_len,
    input             lm_ack,
    input             lm_valid,
    input      [63:0] lm_data,
    input       [1:0] pal_ctrl,
    input             pal_we,
    input       [9:0] pal_waddr,
    input      [31:0] pal_wdata,
    input             fog_we,               // fog, written while no picture is drawn (with the palette): FOG_TABLE at
    input       [7:0] fog_waddr,            // 0..127, FOG_COL_RAM (RGB) at 128, FOG_DENSITY at 129
    input      [23:0] fog_wdata,
    output            tx_req,               // read tx_beats words of the texture memory from word tx_addr
    output     [19:0] tx_addr,
    output      [8:0] tx_beats,
    input             tx_ack,
    input             tx_valid,
    input      [63:0] tx_data,
    output reg        fb_valid,             // a finished pixel
    input             fb_ready,             // the receiver takes more (it may still get two after it says no)
    output reg  [9:0] fb_x,
    output reg  [8:0] fb_y,
    output reg [23:0] fb_rgb,
    output reg  [7:0] fb_a                  // its alpha (a render to a texture in 4444 or 1555 writes it)
);
    localparam ROWB  = (LINE_STEP == 2) ? 4 : 5;    // bits of a row number in the tile buffer
    localparam TA    = 5 + ROWB;                    // tile buffer address bits
    localparam EZB   = 16;                          // bits of a depth's code (the early depth check, below)

    // ------------------------------------------------------------------------------------------------ control
    typedef enum logic [3:0] {
        S_IDLE, S_NEXT, S_ENT, S_SETTLE, S_WALK, S_DRAIN, S_TEND, S_LAST, S_SWAP
    } state_t;
    state_t      st;
    // 2026-12-18: the next tile's header and entries are read, and its translucent entries sorted, while this tile is
    // drawn (Dolphin Blue's and Demolish Fist's heaviest frames spent 7-10% of their clocks on them between tiles): the
    // front (fs) runs a tile ahead of the drawing (st), in its own part of the entry memories (fbase, below), and hands
    // the tile over (S_NEXT) when the drawing is done with the last one.
    typedef enum logic [3:0] {
        F_IDLE, F_HDR, F_HDRW, F_PLACE, F_LIST, F_LISTW, F_MS, F_MRD, F_MO, F_RDY, F_SEL
    } fstate_t;
    fstate_t     fs;
    reg   [4:0]  tx;                        // tile column 0..19
    reg   [3:0]  ty;                        // tile row 0..14
    reg   [4:0]  ftx;                       // the front's tile
    reg   [3:0]  fty;
    wire  [8:0]  ftile = {fty, 4'd0} + {3'd0, fty, 2'd0} + {4'd0, ftx};  // fty * 20 + ftx
    reg          fld;
    // the entry memories' places are absolute: a tile's entries are [base, base + count) of them, opaque first
    reg  [10:0]  n_op, n_all;               // the drawn tile's entries: its translucent ones' first place, its end
    reg  [10:0]  dbase;                     // its first place
    reg  [10:0]  e;                         // entry being drawn, not counting those left out (below)
    reg  [10:0]  n_end;                     // where they end: n_all less the entries left out
    // 2026-12-22: once every place of the tile has a pixel, an opaque entry whose nearest depth is behind the farthest of
    // them draws nothing: its record is not even read (Dolphin Blue's heaviest fields read about 440,000 words of
    // opaque records, half of them for such entries). tl_min is the least of the depths' codes written first at each
    // place, tl_n how many places have one: a later pixel only raises a depth (not in a tile whose opaque entries have
    // a test that needs the game's order, d_ord). With the entries near to far (d_near) all the rest go at once.
    reg [TA:0]   tl_n;
    reg [EZB-1:0] tl_min;
    reg          tl_ok, tl_hid;             // every place has a pixel; the entry just read is hidden
    reg          d_ord, d_near;
    reg  [10:0]  f_op, f_all, fbase, fe;    // the front's tile: the same; fe: the entry being loaded
    reg  [10:0]  f_opc, f_cnt;              // its opaque entries and all, from its header
    reg          f_sres;                    // the memory its translucent entries are in once sorted
    reg  [23:0]  la, tr_ptr;                // the next entry's address; the translucent entries' first
    reg   [7:0]  ck;                        // beats of the entries' burst still to come
    wire [10:0]  seg_left = (fe < f_op) ? f_op - fe : f_all - fe;   // entries to read before the next jump

    // entries of the tile: [31:0] depth, [55:32] record address, [60:56] beats
    reg  [60:0]  ent [0:2047];
    reg  [60:0]  ent_q;
    reg  [10:0]  ent_ra;
    reg  [10:0]  ent_wa;
    reg          ent_we;
    reg  [60:0]  ent_wd;
    reg  [60:0]  entp_q;                    // port B: the drawing's record fetch (pf_e)
    wire [10:0]  ent_a = ent_we ? ent_wa : ent_ra;      // port A: the front's write, or its sort's read
    always_ff @(posedge clk) begin
        if (ent_we) ent[ent_a] <= ent_wd;
        ent_q <= ent[ent_a];
    end
    always_ff @(posedge clk) entp_q <= ent[pf_e];
    // a second entry memory for the sort
    reg  [60:0]  ent2 [0:2047];
    reg  [60:0]  ent2_q;
    reg  [10:0]  ent2_ra;
    reg  [10:0]  ent2_wa;
    reg          ent2_we;
    reg  [60:0]  ent2_wd;
    reg  [60:0]  ent2p_q;
    wire [10:0]  ent2_a = ent2_we ? ent2_wa : ent2_ra;
    always_ff @(posedge clk) begin
        if (ent2_we) ent2[ent2_a] <= ent2_wd;
        ent2_q <= ent2[ent2_a];
    end
    always_ff @(posedge clk) ent2p_q <= ent2[pf_e];

    // The translucent entries [n_op, n_all) sorted far to near by their depth, stably: a merge sort, runs of 1, 2, 4
    // ... merged from one entry memory into the other (msrc: the one read) until one run holds them all (sres: the
    // memory that has them). A merge keeps the head of each run (ha, hb) and takes run 1's unless run 2's is farther;
    // two clocks an entry (S_MO writes one and asks for the next of its run, S_MRD takes it).
    reg  [10:0]  mw, mi, ma_, mae, mb_, mbe, mo;
    reg          msrc, sres;                // (sres: the drawn tile's)
    reg          tr_uns;                    // a translucent entry arrived farther than the one before it: not in order
    reg  [31:0]  lastk;                     // (they arrive last first, so in order means each no farther than the last)
    wire         k_gt  = lm_data[31:0] > lastk;         // (either list: farther or nearer than the entry before)
    wire         tr_last_uns = fe > f_op && k_gt;
    reg   [1:0]  md;                        // S_MRD: 0 run 1's head, then run 2's; 1 run 2's; 2 run 1's next; 3 run 2's next
    reg  [60:0]  ha, hb;
    wire [60:0]  mq    = msrc ? ent2_q : ent_q;
    // 2026-12-22: the opaque entries are sorted too, near to far by their nearest depth, so that the early depth check
    // passes over what lies behind (Dolphin Blue's heaviest fields draw each place's opaque surfaces 4.5 times over):
    // after the translucent ones and only while the drawing still has the tile before (when it waits, the last whole
    // pass's order is as good: each pass leaves a stable, better one). The tests are "greater" or
    // "greater or equal" with the depth written (else [61]), so the nearest pixel wins in any order; polygons with the
    // same nearest depth (the same polygon drawn again, flat pictures at one depth) keep the game's order. Only a pixel
    // where two polygons of different nearest depths have exactly the same depth could change its winner: none in the
    // 750 game fields of the bench.
    // The range being sorted: the translucent entries far to near, then the opaque ones near to far (sop)
    reg  [10:0]  s_lo, s_hi;
    reg          sop, tr_need;            // (tr_need: the translucent ones are still to be sorted)
    reg          f_osres, osres;            // the memory the opaque entries are in, as f_sres and sres
    reg          op_uns, op_bad;            // the opaque entries are not in order; one has a test that needs the game's order
    wire         hb_first = (hb[31:0] ^ {32{sop}}) < (ha[31:0] ^ {32{sop}});     // (sop: hb > ha)
    wire         takeA = (ma_ < mae) && (mb_ >= mbe || !hb_first);
    wire [10:0]  m_cnt = s_hi - s_lo;
    wire [11:0]  mi_w  = {1'b0, mi} + {1'b0, mw};
    wire [11:0]  mi_2w = {1'b0, mi} + {mw, 1'b0};
    wire [10:0]  m_e1  = (mi_w  > {1'b0, s_hi}) ? s_hi : mi_w[10:0];
    wire [10:0]  m_e2  = (mi_2w > {1'b0, s_hi}) ? s_hi : mi_2w[10:0];
    reg  [10:0]  m_ra;                      // the address the sort reads
    always_comb begin
        m_ra = mi;
        if (fs == F_MRD) m_ra = mb_;
        else if (fs == F_MO) m_ra = takeA ? ma_ + 11'd1 : mb_ + 11'd1;
    end
    wire         m_rd  = fs == F_MS || (fs == F_MRD && md == 2'd0) || fs == F_MO;

    // ------------------------------------------------------------------------------------------------ record
    // Primitives are set up ahead of the walker (2026-12-04: Dolphin Blue's small triangles spent 42% of the time on
    // their records). Records are fetched into four buffers in turn, entry pf_e's into buffer pf_b as soon as that
    // buffer is free; a request goes out as soon as the last one is taken, before its data are back (the DDR3
    // arbiter keeps up to 8 reads on their way), so the memory's delay passes once for several records, while the
    // primitives before them are drawn. The words come back in order into buffer rv_b. The next primitive is
    // unpacked from buffer ub while the current one is walked: an attribute's two beats a clock (even and odd beats in
    // memories of their own), into n_* (what the stages after the walker read) and s_* (the walker's own registers).
    // When the walker is done and the current primitive's pixels are through (S_SWAP), both take over in one clock (cp).
    typedef enum logic [2:0] { P_IDLE, P_ENT, P_REQ, P_RECV, P_CHK, P_CHK2 } pf_t;
    pf_t         pf;
    reg          pf_run;                    // this tile has records still to fetch
    reg  [10:0]  pf_e;                      // the next of them
    reg   [3:0]  pf_b;                      // the buffer it goes into
    reg   [4:0]  n_buf;                     // buffers asked for or full, not unpacked yet
    reg   [4:0]  rq_len [0:15];              // the beats of each request on its way, by buffer
    reg   [3:0]  rv_b;                      // the buffer the coming words go into
    reg   [4:0]  rv_i;                      // and the beat
    reg  [63:0]  rbe [0:255];                // {buffer, pair}: beat 2 * pair
    reg  [63:0]  rbo [0:255];                // and beat 2 * pair + 1
    reg  [63:0]  rde, rdo;                  // a pair out of the buffer
    reg  [15:0]  rb_ok;                     // the buffer holds a whole record of rb_len beats
    reg   [4:0]  rb_len [0:15];
    reg  [15:0]  h_ok, h_vq;                // the buffered record's texture is known; it is VQ
    reg  [20:0]  h_addr [0:15];
    reg   [3:0]  ub;                        // the buffer unpacked next
    reg          su;                        // unpacking
    reg          u_end;                     // the last pair's values land in s_* at this edge
    reg   [3:0]  uc, ubc, u_np;             // the pair read; the pair in rde/rdo; pairs in the record
    reg          uv;                        // rde/rdo hold pair ubc
    reg          nx_ok;                     // the next primitive is unpacked: n_* and s_* hold it
    reg          u_wait;                    // it is, but its fog value is still on its way ("fog")
    reg   [4:0]  n_rq;                      // requests asked for whose words are not all back
    wire         rv_on = n_rq != 5'd0;
    always_ff @(posedge clk) begin
        if (rv_on && lm_valid) begin
            if (rv_i[0]) rbo[{rv_b, rv_i[4:1]}] <= lm_data;
            else         rbe[{rv_b, rv_i[4:1]}] <= lm_data;
        end
        rde <= rbe[{ub, uc}];
        rdo <= rbo[{ub, uc}];
    end
    reg  [63:0]  ctl;
    reg  [63:0]  n_ctl;
    reg  [20:0]  n_tex_addr;
    reg  [31:0]  n_depth;
    reg          n_zsat;                    // the depth plane's steps saturated (its word's bit 58): no early check
    reg  [23:0]  n_ofs_rgb;
    reg   [7:0]  n_zexp;
    reg   [5:0]  n_shu, n_shv;
    reg  [11:0]  n_vlo;                     // 240p: the first texel row the primitive maps, and how many follow
    reg  [10:0]  n_vspan;
    reg signed [23:0] vlo_c, vhi_c;         // v is kept within these (texels, 8 fraction bits) when ctl[59]
    reg  [11:0]  vlo_r;                     // (the current primitive's n_vlo and n_vspan)
    reg  [10:0]  vsp_r;
    reg  [11:0]  n_ulo;                     // 240p: the first texel column and how many follow (ctl[61])
    reg  [10:0]  n_uspan;
    reg signed [23:0] ulo_c, uhi_c;
    reg  [11:0]  ulo_q;
    reg  [10:0]  usp_q;
    reg          dr_pend;                   // the last primitive's pixels are not all through yet
    reg   [3:0]  dr_cnt;
    reg  [20:0]  tex_addr;
    reg  [31:0]  depth;
    reg  [23:0]  ofs_rgb;
    reg  [31:0]  flat_argb;
    wire         c_tri      = ctl[0];
    wire         c_zg       = ctl[57];
    wire         c_persp    = ctl[58];
    reg   [5:0]  shu, shv;
    reg   [7:0]  zexp;
    wire         c_tex      = ctl[1];
    wire         c_grad     = ctl[2];
    wire         c_ofs      = ctl[3];
    wire         c_usea     = ctl[4];
    wire         c_igna     = ctl[5];
    wire  [2:0]  c_src      = ctl[8:6];
    wire  [2:0]  c_dst      = ctl[11:9];
    wire         c_nozw     = ctl[12];
    // from the translucent list: its pixels never put the depth back. Not in a picture the game sorted itself
    // (presort): there the chip draws the translucent polygons as a plain depth buffer would, in the order sent.
    wire         c_trl      = ctl[60] && !presort;
    wire  [2:0]  c_zmode    = ctl[15:13];
    wire  [1:0]  c_shade    = ctl[17:16];
    // Two banks of the settings the stages after the walker read (2026-12-15: Hokuto no Ken's fights spent 9.5% of a
    // field waiting for one primitive's pixels to get through before the next, with other settings, could start; its
    // sprites are each a texture of their own). A primitive with other settings takes the bank its predecessor does
    // not use, as soon as the stages before the texture unit's queue are empty and no pixel of that bank is still on
    // its way; every pixel carries its bank (kb, beside it) and each stage reads its pixel's bank.
    reg          kb;                        // the walker's primitive's bank
    reg  [63:0]  bk_ctl [0:1];
    reg  [31:0]  bk_depth [0:1];
    reg  [23:0]  bk_ofs [0:1];
    reg   [6:0]  bk_n [0:1];                // pixels of each bank between the buffer before the texture unit and stage 9
    wire         c_fog      = ctl[18];
    // a primitive's pixels go through the perspective stages ("perspective" below) when it is in perspective, or when
    // it has fog and a depth plane (untextured: its u and v are not used): its pixels' fog values are worked out there
    wire         c_qp       = c_persp || (c_fog && c_zg);

    // the part of the primitive in this tile's lines
    wire  [9:0]  tx0 = {tx, 5'd0};
    wire  [8:0]  ty0 = {ty, 5'd0};
    reg   [9:0]  xs, xe, wx;
    reg   [8:0]  ys, ye, wy;
    reg   [9:0]  wx_n;                      // where the walker goes at this edge (see the sequencer)
    reg   [8:0]  wy_n;
    reg          empty;
    reg   [9:0]  dxs;                       // (the primitive being unpacked: its first pixel's distance from its
    reg   [8:0]  dys;                       // values' reference corner)
    reg   [9:0]  s_xs, s_xe;                // the next primitive's, until it takes over
    reg   [8:0]  s_ys, s_ye;
    reg          s_empty;
    reg  [31:0]  s_flat;

    // attributes: 0 u, 1 v, 2 a, 3 r, 4 g, 5 b, 6..8 edges, 9 depth
    reg signed [31:0] cur [0:9];
    reg signed [31:0] row [0:9];
    reg signed [25:0] ddx [0:9];
    reg signed [25:0] ddy [0:9];
    reg signed [31:0] s_cur [0:9];          // the next primitive's first values and steps
    reg signed [25:0] s_ddx [0:9];
    reg signed [25:0] s_ddy [0:9];
    wire  [9:0]  present = {n_ctl[57], {3{n_ctl[0]}}, {4{n_ctl[2]}}, {2{n_ctl[1]}}};   // of the record being unpacked
    function automatic [3:0] nxt(input [9:0] m, input [3:0] s);     // first present attribute at or after s; 10: none
        integer i;
        begin
            nxt = 4'd10;
            for (i = 9; i >= 0; i = i - 1)
                if (m[i] && i >= s) nxt = i[3:0];
        end
    endfunction
    reg   [3:0]  aslot, ld_slot;
    reg          ld;
    reg signed [31:0] a_ref;
    reg signed [25:0] a_ddx, a_ddy;
    reg signed [36:0] mA, mB;
    wire signed [31:0] a_start = a_ref + mA[31:0] + mB[31:0];

    // ------------------------------------------------------------------------------------------------ pixels
    wire         fen;                       // the walker advances: the buffer before the texture unit has room
    wire         tx_rdy;                    // the texture unit takes a pixel
    reg          hold;                      // the pixel out of the texture unit waits to read its place in the tile
                                            // buffer (and all behind it); the stages after it always go on
    wire         tex_busy, tex_fetching, tex_fbusy;
    wire         cb_need, cb_ready;         // the primitive's VQ codebook: wanted, loaded
    wire         covered = !c_tri || !(cur[6][31] || cur[7][31] || cur[8][31]);
    // A run of pixels of a triangle's line that one edge has below zero at both its ends is outside: the walker
    // passes 8 or 4 such pixels in one step (the edges' values 3 and 7 pixels on are kept as steps of their own).
    reg signed [28:0] ddx3 [6:8];
    reg signed [28:0] ddx7 [6:8];
    // 2026-12-20: and 15 and 31 pixels on (33 bits: no wrap), for the line's early end
    reg signed [30:0] ddx15 [6:8], ddx31 [6:8];
    wire signed [32:0] e15_6 = {cur[6][31], cur[6]} + {{2{ddx15[6][30]}}, ddx15[6]}, e31_6 = {cur[6][31], cur[6]} + {{2{ddx31[6][30]}}, ddx31[6]};
    wire signed [32:0] e15_7 = {cur[7][31], cur[7]} + {{2{ddx15[7][30]}}, ddx15[7]}, e31_7 = {cur[7][31], cur[7]} + {{2{ddx31[7][30]}}, ddx31[7]};
    wire signed [32:0] e15_8 = {cur[8][31], cur[8]} + {{2{ddx15[8][30]}}, ddx15[8]}, e31_8 = {cur[8][31], cur[8]} + {{2{ddx31[8][30]}}, ddx31[8]};
    wire signed [31:0] e3_6 = cur[6] + {{3{ddx3[6][28]}}, ddx3[6]}, e7_6 = cur[6] + {{3{ddx7[6][28]}}, ddx7[6]};
    wire signed [31:0] e3_7 = cur[7] + {{3{ddx3[7][28]}}, ddx3[7]}, e7_7 = cur[7] + {{3{ddx7[7][28]}}, ddx7[7]};
    wire signed [31:0] e3_8 = cur[8] + {{3{ddx3[8][28]}}, ddx3[8]}, e7_8 = cur[8] + {{3{ddx7[8][28]}}, ddx7[8]};
    // How far the line's last pixel is, xe - wx, in a register of its own that steps with wx (2026-12-28: wx was compared
    // with xe and xe - K here, on the system clock's longest paths, wx -> cur). Both are in the tile, so it is 0 to 31,
    // wx + K >= xe is a test of its high bits, and wx + 31 >= xe is always so
    reg   [4:0]  rem, span;                 // span: a whole line's, xe - xs
    logic [4:0]  rem_n;
    wire  [4:0]  s_span = s_xe[4:0] - s_xs[4:0];
    wire         ge3  = rem[4:2] == 3'd0;
    wire         ge7  = rem[4:3] == 2'd0;
    wire         ge15 = !rem[4];
    // Early depth check (2026-12-09: Dolphin Blue's first stage walked about 600,000 hidden pixels a field in its
    // heaviest frames, a clock each). A copy of the tile's depths as 16-bit codes (a float's bits 30-15: rounded
    // down), a row of 32 in one word. A run of 8 or 4 pixels from the walker's place is passed in one step when every
    // pixel's code there is at least the primitive's nearest depth's (its record's depth: a depth plane's nearest
    // corner, from the list builder) plus two: then every pixel of the run fails the test (the one more covers a
    // plane's rounding past its corners; a plane whose steps saturated is never checked). Only for the tests
    // "greater" and "greater or equal", which can only raise a depth; the pixels still on their way have the walker's
    // test (another test takes over only when they are through), so the copy is never above the depth the test will
    // meet. The row's 32 codes are read in a clock, compared in the next, and in the third whether a run
    // of 8 (4) from where the walker goes fails is registered (ez_h8, ez_h4), if the walker is still on that row and its
    // primitive fails wherever the last one did (ez_v): neither the memory nor the comparisons are in the walker's own
    // one-clock loop (they were, in a first try: 65 MHz). A primitive's first two clocks and a line's first have no check. A run the check passes ends before the line's last pixel; ez_end (below) ends a line whose rest fails. The copy is set to the background's depth while the next tile's header and list are read (the
    // walker waits for it).
    reg          ezc_busy, ezc_d;
    reg [ROWB-1:0] ezc_i;
    reg  [EZB:0] ez_zm;                     // the primitive's nearest depth's code, plus two
    reg          ez_md;                     // its test is "greater" or "greater or equal" (and its plane is good)
    // From the walker's place 8 (4) pixels fail against ez_zm. (2026-12-28: these were kept for each place of the row and
    // the walker's picked by wx in the clock they are used, the system clock's longest path, wx -> the skip -> cur's step in
    // a third of the builds; now the place the walker goes to is picked as it goes.)
    // (Kept where they are by dont_retime: the compiler moved them back in front of the pick. Each group of attributes has
    // its own copy, and its own skip and line end, near its adders.)
    localparam int EZG = 5;                 // u v; a r g b and depth; the three edges
    (* dont_retime, dont_merge *) reg ez_h8, ez_h4;
    (* dont_retime, dont_merge *) reg [EZG-1:0] ezg_h8, ezg_h4, ezg_he;
    reg          ez_v;                      // they are the walker's row's, for the current primitive
    wire         ez8 = ez_v && ez_md && !ge7 && ez_h8;        // (wx + 8 <= xe)
    wire         ez4 = ez_v && ez_md && !ge3 && ez_h4;        // (wx + 4 <= xe)
    // an edge below zero here and K pixels on is below zero all the way between (it is linear): the walker skips the
    // K + 1 pixels (8 or 4) when they are within the line, and the line ends when they (K = 3, 7, 15 or 31) reach past
    // its end (2026-12-20: about 40% of the lines Dolphin Blue's heaviest fields walked had no pixel inside the tile;
    // skips of 16 and 32 pixels too would gain another 0.4% but their wider step into every attribute did not fit)
    wire         gq3  = c_tri && ((cur[6][31] && e3_6[31]) || (cur[7][31] && e3_7[31]) || (cur[8][31] && e3_8[31]));
    wire         gq7  = c_tri && ((cur[6][31] && e7_6[31]) || (cur[7][31] && e7_7[31]) || (cur[8][31] && e7_8[31]));
    wire         gq15 = c_tri && ((cur[6][31] && e15_6[32]) || (cur[7][31] && e15_7[32]) || (cur[8][31] && e15_8[32]));
    wire         gq31 = c_tri && ((cur[6][31] && e31_6[32]) || (cur[7][31] && e31_7[32]) || (cur[8][31] && e31_8[32]));
    wire         g_end = (gq3 && ge3) || (gq7 && ge7) || (gq15 && ge15) || gq31;
    wire         eg8   = gq7 && !ge7;
    wire         eg4   = gq3 && !ge3;
    wire         skip8 = eg8 || ez8;
    wire         skip4 = !skip8 && (eg4 || ez4);
    // A triangle's line ends at the first pixel past its right side: an edge below zero there whose step in x is below
    // zero stays below zero to the line's end (2026-12-17: Dolphin Blue's heaviest fields walked about 220,000 pixels
    // a field past their triangles' right sides, a clock each or a skip of 8 or 4). Only a value from -2^30 to 0 counts (the
    // author's, 2026-12-19): the 32 bits wrap in a big triangle, and a value just above -2^31 may come back up to a pixel
    // inside. From -2^30, a span of the tile's 32 pixels (a step below 2^25) stays above -2^31.
    wire         x_out = c_tri && ((cur[6][31:30] == 2'b11 && ddx[6][25]) || (cur[7][31:30] == 2'b11 && ddx[7][25]) || (cur[8][31:30] == 2'b11 && ddx[8][25]));
    // and at its last pixel inside, when the next pixel is past the right side (so no clock goes to that pixel)
    wire signed [31:0] e1_6 = cur[6] + {{6{ddx[6][25]}}, ddx[6]}, e1_7 = cur[7] + {{6{ddx[7][25]}}, ddx[7]};
    wire signed [31:0] e1_8 = cur[8] + {{6{ddx[8][25]}}, ddx[8]};
    wire         x_out1 = c_tri && covered && ((e1_6[31:30] == 2'b11 && ddx[6][25]) || (e1_7[31:30] == 2'b11 && ddx[7][25]) || (e1_8[31:30] == 2'b11 && ddx[8][25]));
    // The line also ends where every pixel from the walker's place to its end fails the early depth check
    // (2026-12-22: runs of 8 and 4 end before the line's last pixel, so the hidden end of a line took the walker a clock
    // a pixel; Dolphin Blue's heaviest fields -7%). ez_he: all from the walker's place to the line's end fail; ez_ev: it is the
    // walker's row's and the current primitive's, and its test has a check (not in the clock after a take-over: made
    // with the last one's end).
    (* dont_retime, dont_merge *) reg ez_he;
    reg          ez_ev;
    wire         ez_end = ez_ev && ez_he;
    // Two pixels in one step (2026-12-26: Dolphin Blue's submarine boss covers the screen seven times over with splashes
    // and explosions, 2.2 million translucent pixels a field, a clock each): for a translucent primitive whose pixels
    // differ in their texel only and lie at most one texel apart (c_pm), a pixel at an even x takes the next one with
    // it. The two texels come through the texture unit as a filter's four would, the tile buffer has a memory for the
    // even x and one for the odd, and a second, smaller blend (stages 7 to 9, lane 1) does the odd pixel.
    reg          c_pm;
    wire         w_two  = c_pm && !wx[0];
    wire         w_pair = w_two && !last_x && !x_out1;
    wire         pr_end = w_two && covered && rem == 5'd1;      // the pair holds the line's last pixel
    wire         line_end = last_x || x_out || x_out1 || g_end || ez_end || pr_end;
    wire         step2  = w_two && covered;             // (where the line does not end, and after skip8 and skip4)
    // skip8, skip4 and line_end once more for each group of attributes
    wire         line_oth = last_x || x_out || x_out1 || g_end || pr_end;
    (* keep *) wire [EZG-1:0] g_s8, g_s4, g_le;
    genvar gz;
    generate for (gz = 0; gz < EZG; gz = gz + 1) begin : g_ezg
        assign g_s8[gz] = eg8 || (ez_v && ez_md && !ge7 && ezg_h8[gz]);
        assign g_s4[gz] = eg4 || (ez_v && ez_md && !ge3 && ezg_h4[gz]);     // (after g_s8)
        assign g_le[gz] = line_oth || (ez_ev && ezg_he[gz]);
    end endgenerate
    // how many texels on the second pixel's is: the difference's low two bits
    wire  [17:0] pr_u = cur[0][17:0] + ddx[0][17:0], pr_v = cur[1][17:0] + ddx[1][17:0];
    wire   [1:0] pr_du = pr_u[17:16] - cur[0][17:16], pr_dv = pr_v[17:16] - cur[1][17:16];
    wire         w_valid = st == S_WALK && covered && !skip8 && !skip4 && !ez_end;
    function automatic [7:0] sat8(input signed [31:0] v);
        begin
            sat8 = v[31] ? 8'd0 : (|v[30:24]) ? 8'hff : v[23:16];
        end
    endfunction
    wire [31:0]  w_argb = c_grad ? {sat8(cur[2]), sat8(cur[3]), sat8(cur[4]), sat8(cur[5])} : flat_argb;

    // what travels beside the texel: the depth plane's exponent and value, place in the tile, colour (the exponent
    // differs from triangle to triangle of a model, so it goes with the pixel: the next primitive can start while the
    // last one's pixels are still on their way)
    localparam SB = TA + 74;
    wire [SB-1:0] sb0 = {kb, w_pair, zexp, cur[9], wy[ROWB + LINE_STEP - 2 : LINE_STEP - 1], wx[4:0], w_argb};

    // ------------------------------------------------------------------------------------------------ perspective
    // A primitive in perspective has planes of U = u / w and V = v / w (texels with 12 fraction bits times the depth,
    // shifted down by shu / shv bits) and Z = 1 / w (the depth plane: 16 times the depth on the scale of its largest
    // exponent). Its pixels go from the walker through eight stages to the texture unit, which all move together
    // when the texture unit takes a pixel (fen):
    //   Q1  Z (1 where it is not above zero) normalised: its highest one bit p, Z shifted up to bit 30
    //   Q2  the reciprocal of the step its next 10 bits pick (1024 entries, of each step's middle, 17 fraction bits)
    //   Q3  t = the normalised Z (18 bits) times it, close to 2^34
    //   Q4  its error (2^34 - t, within 2^23) times it
    //   Q5  r1 = the reciprocal plus that over 2^34 (a Newton step: 1 / Z to 2^-16), times U and V
    //   Q6  the products held (the multiplier's own sum takes a clock)
    //   Q7  shifted by p + 21 - shu (or shv) to texels with 8 fraction bits
    //   Q8  half a texel back where filtered, saturating at 24 bits
    // lbmodel.h's perspCoord is the same arithmetic. So do the pixels of an untextured primitive with fog and a depth
    // plane, for their fog values ("fog" below; their u and v are not used). Other primitives go to the texture unit
    // as before.
    reg  [17:0]  rtab [0:1023];
    integer      ri;
    initial for (ri = 0; ri < 1024; ri = ri + 1) rtab[ri] = ((1 << 28) + (2048 + 2 * ri + 1) / 2) / (2048 + 2 * ri + 1);
    wire [31:0]  zc   = (cur[9][31] || cur[9] == 32'sd0) ? 32'd1 : cur[9];
    wire  [4:0]  zc_p = msb31(zc[30:0]);
    reg          q1_v, q2_v, q3_v, q4_v, q5_v, q6_v, q7_v, q8_v;
    reg [SB-1:0] q1_sb, q2_sb, q3_sb, q4_sb, q5_sb, q6_sb, q7_sb, q8_sb;
    reg signed [31:0] q1_u, q2_u, q3_u, q4_u, q5_u, q1_vv, q2_vv, q3_vv, q4_vv, q5_vv;
    reg   [4:0]  q1_p, q2_p, q3_p, q4_p, q5_p;
    reg   [5:0]  q1_shu, q2_shu, q3_shu, q4_shu, q1_shv, q2_shv, q3_shv, q4_shv;   // the pixel's primitive's shifts
    reg  [30:0]  q1_zc;             // the depth, its leading one at q1_p: shifted up to bit 30 in Q2 (from the NAOMI
                                    // core, 2026-12-05 there: the search and the shift in one clock were too slow)
    reg  [17:0]  q2_zm, q2_r0, q3_r0, q4_r0;
    reg  [35:0]  q3_t;
    reg signed [44:0] q4_rd;
    reg signed [50:0] q6_uu, q6_vvv;
    reg  [16:0]  q5_r1;
    reg signed [7:0]  q5_su, q5_sv, q6_su, q6_sv;
    reg  [23:0]  q8_u, q8_vv;
    // q7 keeps the 25 bits psat needs; a value beyond them is kept as one beyond psat's clamp, which gives the same
    // result (2026-12-19, room: the 59-bit values, the shifter's upper outputs and psat's 60-bit compares went; the shift
    // p + 21 - sh lies in -42..52, never above 58)
    reg signed [24:0] q7_wu, q7_wv;
    wire signed [25:0] q3_d  = 36'sh400000000 - $signed({1'b0, q3_t});
    wire signed [18:0] q4_r1 = $signed({1'b0, q4_r0}) + $signed(q4_rd >>> 34);
    function automatic signed [7:0] pshs(input [4:0] p, input [5:0] sh);    // the shift: p + 21 - sh
        begin
            pshs = $signed({3'd0, p}) + 8'sd21 - $signed({2'd0, sh});
        end
    endfunction
    function automatic signed [24:0] pshw(input signed [50:0] x, input signed [7:0] s);
        reg signed [58:0] w;
        reg   [33:0] m;
        begin
            w = $signed({x, 8'd0}) >>> (s + 8'sd8);
            // x / 2^s fits in 25 bits when no bit of x from s + 24 up to 49 differs from its sign
            for (int i = 0; i < 34; i++) m[i] = x[16 + i] != x[50];
            if (s < -8'sd8) pshw = (x == 51'sd0) ? 25'sd0 : x[50] ? -25'sd8388608 : 25'sd8388607;
            else if ((m & (34'h3ffffffff << (s + 8'sd8))) != 34'd0) pshw = x[50] ? -25'sd16777215 : 25'sd16777215;
            else pshw = w[24:0];
        end
    endfunction
    function automatic [23:0] psat(input signed [24:0] w, input half);
        reg signed [25:0] y;
        begin
            y = $signed({w[24], w}) - (half ? 26'sd128 : 26'sd0);
            psat = (y < -26'sd8388608) ? 24'h800000 : (y > 26'sd8388607) ? 24'h7fffff : y[23:0];
        end
    endfunction
    wire [30:0]  q1_zn = q1_zc << (5'd30 - q1_p);
    always_ff @(posedge clk) begin
        if (fen) begin
            q1_v <= c_qp && w_valid; q1_sb <= sb0; q1_u <= cur[0]; q1_vv <= cur[1];
            q1_p <= zc_p; q1_zc <= zc[30:0]; q1_shu <= shu; q1_shv <= shv;
            q2_v <= q1_v; q2_sb <= q1_sb; q2_u <= q1_u; q2_vv <= q1_vv; q2_p <= q1_p;
            q2_zm <= q1_zn[30:13]; q2_r0 <= rtab[q1_zn[29:20]]; q2_shu <= q1_shu; q2_shv <= q1_shv;
            q3_v <= q2_v; q3_sb <= q2_sb; q3_u <= q2_u; q3_vv <= q2_vv; q3_p <= q2_p;
            q3_t <= q2_zm * q2_r0; q3_r0 <= q2_r0; q3_shu <= q2_shu; q3_shv <= q2_shv;
            q4_v <= q3_v; q4_sb <= q3_sb; q4_u <= q3_u; q4_vv <= q3_vv; q4_p <= q3_p;
            q4_rd <= $signed({1'b0, q3_r0}) * q3_d; q4_r0 <= q3_r0; q4_shu <= q3_shu; q4_shv <= q3_shv;
            q5_v <= q4_v; q5_sb <= q4_sb; q5_p <= q4_p;
            // r1, the reciprocal, lies in 65,536..131,071 (every normalised depth, and 131,008 for 0): 17 bits unsigned
            // (2026-12-19, room: was 19 bits signed)
            // (2026-12-28: r1 is made here and the products in the next stage, which only passed them on: the sum and the
            // multiplication in one clock were among the system clock's longest paths, q4_rd -> q5_uu)
            q5_r1 <= q4_r1[16:0]; q5_u <= q4_u; q5_vv <= q4_vv;
            q5_su <= pshs(q4_p, q4_shu); q5_sv <= pshs(q4_p, q4_shv);
            q6_v <= q5_v; q6_sb <= q5_sb; q6_su <= q5_su; q6_sv <= q5_sv;
            q6_uu <= q5_u * $signed({1'b0, q5_r1}); q6_vvv <= q5_vv * $signed({1'b0, q5_r1});
            q7_v <= q6_v; q7_sb <= q6_sb; q7_wu <= pshw(q6_uu, q6_su); q7_wv <= pshw(q6_vvv, q6_sv);
            q8_v <= q7_v; q8_sb <= q7_sb; q8_u <= psat(q7_wu, ctl[53]); q8_vv <= psat(q7_wv, ctl[54]);
        end
        if (rst) begin
            q1_v <= 1'b0; q2_v <= 1'b0; q3_v <= 1'b0; q4_v <= 1'b0; q5_v <= 1'b0; q6_v <= 1'b0; q7_v <= 1'b0; q8_v <= 1'b0;
        end
    end
    wire         q_any = q1_v || q2_v || q3_v || q4_v || q5_v || q6_v || q7_v || q8_v;

    // ------------------------------------------------------------------------------------------------ fog
    // Fog by the table (ctl[18]: the chip's TSP bits 23:22 = 0, the only fog the games use), as Flycast draws it: the
    // depth (1 / w) times FOG_DENSITY (bits 15:8 a mantissa with 7 fraction bits, 7:0 a signed exponent), clamped to
    // [1, 256): its exponent (0..7) and the first 4 bits of its mantissa pick one of FOG_TABLE's 128 entries, the next
    // 8 bits (fr) weigh the entry's two bytes, f = b1 + (b0 - b1) * fr / 256 (rounded down). The colour after the offset
    // colour goes to FOG_COL_RAM by f / 255 (stages 7 and 8); alpha stays. The depth is taken as float bits with 12 bits
    // of mantissa: the product P = 1.m * the density's mantissa has 19 fraction bits, its highest one bit L, so the
    // exponent is e - 127 + the density's + L - 19. A pixel of the perspective stages has its own f (QF2 to QF8, beside
    // the reciprocal's Q2 to Q8); a primitive with one depth has one, from its depth while its record is unpacked (FF1
    // to FF6). f goes to the texture unit beside the pixel's side band. lbmodel.h's fogValue is the same arithmetic.
    (* ramstyle = "M10K, no_rw_check" *) reg [15:0] ftab [0:127];
    reg  [23:0]  fog_col;                   // FOG_COL_RAM
    reg  [15:0]  fog_den;                   // FOG_DENSITY
    always_ff @(posedge clk) if (fog_we && fog_waddr[7]) begin
        if (fog_waddr[0]) fog_den <= fog_wdata[15:0];
        else fog_col <= fog_wdata;
    end
    function automatic [4:0] msb21(input [20:0] v);
        integer i;
        begin
            msb21 = 5'd0;
            for (i = 0; i < 21; i = i + 1) if (v[i]) msb21 = i[4:0];
        end
    endfunction
    // the table's entry and fr from the normalised product (its highest one at bit 20) and the exponent
    function automatic [14:0] fog_ix(input z, input signed [10:0] x, input [20:0] pn);   // {entry, fr}
        begin
            if (z || x < 11'sd0) fog_ix = 15'd0;
            else if (x > 11'sd7) fog_ix = {7'd127, 8'd255};
            else fog_ix = {x[2:0], pn[19:16], pn[15:8]};
        end
    endfunction
    wire  [7:0]  fd_m = fog_den[15:8];
    wire signed [10:0] fd_e = $signed({{3{fog_den[7]}}, fog_den[7:0]}) - 11'sd146;
    // the pixels': the depth plane's value as float bits (stages 7 and 8 have the same), saturated at the largest float
    reg          q1_zpos;
    reg   [7:0]  qf2_e;
    reg  [11:0]  qf2_m;
    reg          qf2_z, qf3_z, qf4_z;
    reg  [20:0]  qf3_p, qf4_p;
    reg signed [10:0] qf3_x, qf4_x;
    reg   [7:0]  qf5_fr, qf6_b1, qf7_f, qf8_f;
    reg  [15:0]  qf5_t;
    reg signed [17:0] qf6_d;
    wire signed [9:0] qz_e = $signed({5'd0, q1_p}) + $signed({2'd0, q1_sb[64 + TA +: 8]}) - 10'sd27;
    wire  [14:0] qf_ix = fog_ix(qf4_z, qf4_x, qf4_p);
    always_ff @(posedge clk) if (fen) begin
        q1_zpos <= !cur[9][31] && cur[9] != 32'sd0;
        qf2_z <= !q1_zpos || qz_e <= 10'sd0;
        qf2_e <= (qz_e >= 10'sd255) ? 8'd254 : qz_e[7:0];
        qf2_m <= (qz_e >= 10'sd255) ? 12'hfff : q1_zn[29:18];
        qf3_p <= {1'b1, qf2_m} * fd_m;
        qf3_x <= $signed({3'd0, qf2_e}) + fd_e;
        qf3_z <= qf2_z || fd_m == 8'd0;
        qf4_p <= qf3_p << (5'd20 - msb21(qf3_p));
        qf4_x <= qf3_x + $signed({6'd0, msb21(qf3_p)});
        qf4_z <= qf3_z;
        qf5_t <= ftab[qf_ix[14:8]];             // the table's first port
        qf5_fr <= qf_ix[7:0];
        qf6_d <= $signed({1'b0, qf5_t[7:0]} - {1'b0, qf5_t[15:8]}) * $signed({1'b0, qf5_fr});
        qf6_b1 <= qf5_t[15:8];
        qf7_f <= qf6_b1 + qf6_d[15:8];          // within 0..255: the low 8 bits of b1 + (d >> 8)
        qf8_f <= qf7_f;
    end
    // a primitive's with one depth (no depth plane): from its record's depth as its first beats are unpacked; it is
    // not taken over (nx_ok) before f is there. Its pixels go to the texture unit with it (fogf).
    reg   [7:0]  fogf, n_fogf;
    reg   [4:0]  fl_v;                      // FF1 .. FF5 hold a value on its way
    reg          ff1_z, ff2_z, ff3_z;
    reg   [7:0]  ff1_e, ff4_fr, ff5_b1;
    reg  [11:0]  ff1_m;
    reg  [20:0]  ff2_p, ff3_p;
    reg signed [10:0] ff2_x, ff3_x;
    reg signed [17:0] ff5_d;
    reg  [15:0]  ff4_t;
    wire  [14:0] ff_ix = fog_ix(ff3_z, ff3_x, ff3_p);
    wire  [6:0]  ftb_a = fog_we ? fog_waddr[6:0] : ff_ix[14:8];
    always_ff @(posedge clk) begin                  // the table's second port: written between pictures
        if (fog_we && !fog_waddr[7]) ftab[ftb_a] <= fog_wdata[15:0];
        ff4_t <= ftab[ftb_a];
    end
    wire         fl_go = su && uv && ubc == 4'd0 && rde[18] && !rde[57];    // the record's first beats (unpacker)
    wire  [31:0] fl_z  = rdo[63:32];
    always_ff @(posedge clk) begin
        fl_v <= {fl_v[3:0], fl_go};
        ff1_z <= fl_z[31] || fl_z[30:23] == 8'd0; ff1_e <= fl_z[30:23]; ff1_m <= fl_z[22:11];
        ff2_p <= {1'b1, ff1_m} * fd_m; ff2_x <= $signed({3'd0, ff1_e}) + fd_e; ff2_z <= ff1_z || fd_m == 8'd0;
        ff3_p <= ff2_p << (5'd20 - msb21(ff2_p)); ff3_x <= ff2_x + $signed({6'd0, msb21(ff2_p)}); ff3_z <= ff2_z;
        ff4_fr <= ff_ix[7:0];
        ff5_d <= $signed({1'b0, ff4_t[7:0]} - {1'b0, ff4_t[15:8]}) * $signed({1'b0, ff4_fr});
        ff5_b1 <= ff4_t[15:8];
        if (fl_v[4]) n_fogf <= ff5_b1 + ff5_d[15:8];
        if (rst) fl_v <= 5'd0;
    end

    // Two pixels' room before the texture unit: the walker (and the stages above) advance on a registered "not full"
    // rather than on the texture unit taking the pixel in the same clock, whose answer comes late (its cache test).
    localparam SBT = SB + 8;                // the side band with the pixel's fog value, below its two top bits (bank, pair)
    localparam FBW = 52 + SBT;
    // u and v in registers, the side band in a memory (from the NAOMI core, 2026-12-05 there: in one memory, an MLAB,
    // its read came ~2.6 ns after the clock and headed the texture unit's F0 paths)
    reg  [SBT-1:0] fbf [0:1];
    reg    [51:0] fbuv0, fbuv1;
    reg   [1:0]  fb_n;
    reg          fb_rp, fb_wp;
    wire         fb_in_v = c_qp ? q8_v : w_valid;
    // 240p (ctl[59]): v within the texel rows the primitive maps, so that the vertical filter never takes a row from
    // outside its picture (its first line is sampled at its top edge: half the row above, another picture's, came out
    // as a line across it). A pixel that would reach outside takes the edge row alone.
    wire signed [23:0] v_raw = c_persp ? q8_vv : cur[1][31:8];
    wire signed [23:0] v_lim = !ctl[59] ? v_raw : (v_raw < vlo_c) ? vlo_c : (v_raw > vhi_c) ? vhi_c : v_raw;
    // and u within the columns (ctl[61]), for a sprite turned on its side
    wire signed [23:0] u_raw = c_persp ? q8_u : cur[0][31:8];
    wire signed [23:0] u_lim = !ctl[61] ? u_raw : (u_raw < ulo_c) ? ulo_c : (u_raw > uhi_c) ? uhi_c : u_raw;
    wire [SB-1:0]  fb_sb = c_qp ? q8_sb : sb0;
    wire [FBW-1:0] fb_in = {pr_du, pr_dv, u_lim, v_lim, fb_sb[SB-1:SB-2], c_qp ? qf8_f : fogf, fb_sb[SB-3:0]};
    wire         fb_push = fen && fb_in_v;
    wire         fb_pop  = fb_n != 2'd0 && tx_rdy;
    wire [FBW-1:0] fb_q  = {fb_rp ? fbuv1 : fbuv0, fbf[fb_rp]};
    assign       fen     = fb_n != 2'd2;
    always_ff @(posedge clk) begin
        if (fb_push) fbf[fb_wp] <= fb_in[SBT-1:0];
        if (fb_push && !fb_wp) fbuv0 <= fb_in[FBW-1:SBT];
        if (fb_push && fb_wp) fbuv1 <= fb_in[FBW-1:SBT];
        fb_wp <= fb_wp ^ fb_push;
        fb_rp <= fb_rp ^ fb_pop;
        fb_n  <= fb_n + {1'b0, fb_push} - {1'b0, fb_pop};
        if (rst) begin fb_n <= 2'd0; fb_rp <= 1'b0; fb_wp <= 1'b0; end
    end
    wire [SBT-1:0] sb6;
    wire [31:0]   t_argb, t_argb1;
    wire          p6_v, p5_v;               // (p5: the pixel that comes out of the texture unit next)
    wire [SBT-1:0] sb5;
    // the next primitive's codebook, loaded meanwhile: from n_* once it is unpacked, before that from its buffer
    // (registered: h_addr is a small memory, and the hint heads the codebook tag compare)
    reg           cb_hint;
    reg   [20:0]  cb_hint_addr;
    wire          cb_look, cb_nrdy;
    always_ff @(posedge clk) begin
        cb_hint      <= nx_ok ? n_ctl[1] && n_ctl[35] : h_ok[ub] && h_vq[ub];
        cb_hint_addr <= nx_ok ? n_tex_addr : h_addr[ub];
    end
    aw2d_tex #(.SBW(SBT)) u_tex (
        .clk(clk), .rst(rst), .flush(start),
        .i_ready(tx_rdy), .i_valid(fb_n != 2'd0), .i_tex(c_tex), .i_u(fb_q[SBT+24 +: 24]),
        .i_v(fb_q[SBT +: 24]), .i_sb(fb_q[SBT-1:0]), .i_pair(fb_q[SBT-2]), .i_du(fb_q[SBT+50 +: 2]), .i_dv(fb_q[SBT+48 +: 2]),
        .c_addr(tex_addr), .c_fmt(ctl[34:32]), .c_vq(ctl[35]), .c_vqmip(ctl[56]), .c_twid(ctl[36]), .c_su(ctl[39:37]), .c_sv(ctl[42:40]),
        .c_clampu(ctl[43]), .c_clampv(ctl[44]), .c_flipu(ctl[45]), .c_flipv(ctl[46]), .c_palsel(ctl[52:47]),
        .c_bilu(ctl[53]), .c_bilv(ctl[54]), .c_fill(ctl[55]),
        .k_cfg0({bk_ctl[0][55], bk_ctl[0][35], bk_ctl[0][52:47], bk_ctl[0][34:32]}),
        .k_cfg1({bk_ctl[1][55], bk_ctl[1][35], bk_ctl[1][52:47], bk_ctl[1][34:32]}),
        .cb_need(cb_need), .cb_ready(cb_ready), .cb_hint(cb_hint), .cb_hint_addr(cb_hint_addr), .cb_look(cb_look),
        .kb(kb), .cb_nrdy(cb_nrdy), .cb_naddr(n_tex_addr), .cb_ntake(ovsw && n_ctl[1] && n_ctl[35]),
        .hold(hold), .o_nvalid(p5_v), .o_nsb(sb5), .o_valid(p6_v), .o_argb(t_argb), .o_argb1(t_argb1), .o_sb(sb6), .busy(tex_busy), .fetching(tex_fetching), .f_busy(tex_fbusy),
        .pal_ctrl(pal_ctrl), .pal_we(pal_we), .pal_waddr(pal_waddr), .pal_wdata(pal_wdata),
        .tx_req(tx_req), .tx_addr(tx_addr), .tx_beats(tx_beats), .tx_ack(tx_ack), .tx_valid(tx_valid), .tx_data(tx_data)
    );
    wire [TA-1:0] p6_a = sb6[32 +: TA];
    wire [31:0]   p6_c = sb6[31:0];
    wire [31:0]   p6_z = sb6[32 + TA +: 32];
    wire  [7:0]   p6_ze = sb6[64 + TA +: 8];       // its primitive's depth exponent
    wire          k6    = sb6[SBT-1];                //  its bank
    reg           k7, k8, k9;
    wire          pr6   = sb6[SBT-2];                //  it is a pair
    reg           pr7, pr8;
    // each stage's settings: its pixel's bank
    wire [63:0]   s7c   = bk_ctl[k6];
    wire [63:0]   s8c   = bk_ctl[k7];
    wire [23:0]   s8o   = bk_ofs[k7];
    wire [63:0]   s9c   = bk_ctl[k8];
    wire [31:0]   s9d   = bk_depth[k8];
    wire  [7:0]   p6_f  = sb6[SB-2 +: 8];          // its fog value

    function automatic [7:0] mul8(input [7:0] x, input [7:0] f);    // x * f / 255, f = 255 gives x
        reg [16:0] p;
        begin
            p = x * ({1'b0, f} + {8'd0, f[7]});
            mul8 = p[15:8];
        end
    endfunction
    function automatic [7:0] add8(input [7:0] x, input [7:0] y);
        reg [8:0] s;
        begin
            s = x + y;
            add8 = s[8] ? 8'hff : s[7:0];
        end
    endfunction

    // stages 7 and 8: the depth plane's value as float bits (its highest one, then the shift)
    function automatic [4:0] msb31(input [30:0] v);
        integer i;
        begin
            msb31 = 5'd0;
            for (i = 0; i < 31; i = i + 1) if (v[i]) msb31 = i[4:0];
        end
    endfunction
    reg  [30:0]   p7_zv;
    reg   [7:0]   p7_ze;
    reg   [4:0]   p7_zp;
    reg           p7_zpos;
    reg  [31:0]   p8_zf;
    wire signed [9:0] z_e = $signed({5'd0, p7_zp}) + $signed({2'd0, p7_ze}) - 10'sd27;
    wire [53:0]   z_m = {p7_zv, 23'd0} >> p7_zp;
    always_ff @(posedge clk) begin
        p7_zv   <= p6_z[30:0];
        p7_ze   <= p6_ze;
        p7_zp   <= msb31(p6_z[30:0]);
        p7_zpos <= !p6_z[31] && p6_z[30:0] != 31'd0;
    end
    always_ff @(posedge clk)
        p8_zf   <= (!p7_zpos || z_e <= 10'sd0) ? 32'd0 : (z_e >= 10'sd255) ? 32'h7f7fffff : {1'b0, z_e[7:0], z_m[22:0]};

    // stage 7: texture times colour
    reg           p7_v;
    reg [TA-1:0]  p7_a;
    reg [31:0]    p7_c;
    wire [7:0]    tex_a = s7c[5] ? 8'hff : t_argb[31:24];
    wire [7:0]    col_a = s7c[4] ? p6_c[31:24] : 8'hff;
    wire          mod   = s7c[17:16] != 2'd0;           // 0 decal; 1, 2, 3 multiply by the colour
    wire          moda  = s7c[17:16] == 2'd3;
    always_ff @(posedge clk) begin
        p7_v <= p6_v && !hold;              // held: a bubble
        p7_a <= p6_a;
        k7   <= k6;
        pr7  <= pr6;
        if (!s7c[1]) p7_c <= {col_a, p6_c[23:0]};
        else begin
            p7_c[31:24] <= moda ? mul8(tex_a, col_a) : tex_a;
            p7_c[23:16] <= mod ? mul8(t_argb[23:16], p6_c[23:16]) : t_argb[23:16];
            p7_c[15:8]  <= mod ? mul8(t_argb[15:8],  p6_c[15:8])  : t_argb[15:8];
            p7_c[7:0]   <= mod ? mul8(t_argb[7:0],   p6_c[7:0])   : t_argb[7:0];
        end
    end
    // lane 1: a pair's second pixel (without offset colour)
    reg [31:0]    p7_c1, p8_c1;
    wire [7:0]    tex_a1 = s7c[5] ? 8'hff : t_argb1[31:24];
    always_ff @(posedge clk) begin
        if (!s7c[1]) p7_c1 <= {col_a, p6_c[23:0]};
        else begin
        p7_c1[31:24] <= moda ? mul8(tex_a1, col_a) : tex_a1;
        p7_c1[23:16] <= mod ? mul8(t_argb1[23:16], p6_c[23:16]) : t_argb1[23:16];
        p7_c1[15:8]  <= mod ? mul8(t_argb1[15:8],  p6_c[15:8])  : t_argb1[15:8];
        p7_c1[7:0]   <= mod ? mul8(t_argb1[7:0],   p6_c[7:0])   : t_argb1[7:0];
        end
    end
    // and the fog colour's part (FOG_COL_RAM times f / 255); the colour's factor 255 - f as mul8 takes it (k), and
    // what it makes of a colour of 255
    reg  [23:0]   p7_fc;
    reg   [8:0]   p7_k;
    reg   [7:0]   p7_fs;
    wire  [7:0]   nf6 = ~p6_f;
    always_ff @(posedge clk) begin
        p7_fc <= {mul8(fog_col[23:16], p6_f), mul8(fog_col[15:8], p6_f), mul8(fog_col[7:0], p6_f)};
        p7_k  <= {1'b0, nf6} + {8'd0, nf6[7]};
        p7_fs <= mul8(8'hff, nf6);
    end
    // Lane 1's (it has no offset colour): colour * k + fog * 256, one sum in the multipliers, so that only its saturation is
    // left behind them (2026-12-28: the fog's adder and the choice without fog were there, on the 81 MHz clock's longest
    // paths). Without fog k is 256 and the fog's factor 0: the colour as it is.
    reg   [8:0]   p7_k1;
    reg           p7_fg1;
    always_ff @(posedge clk) begin
        p7_k1  <= s7c[18] ? {1'b0, nf6} + {8'd0, nf6[7]} : 9'd256;
        p7_fg1 <= s7c[18];
    end
    function automatic [7:0] fog1(input [7:0] c, input [8:0] k, input [7:0] fc, input g);
        reg [16:0] p;
        begin
            p = c * k + fc * {g, 8'd0};
            fog1 = p[16] ? 8'hff : p[15:8];
        end
    endfunction
    // the offset colour, or zeros, of the pixel's bank
    reg  [23:0]   ofs_g;
    always_ff @(posedge clk) ofs_g <= s7c[3] ? bk_ofs[k6] : 24'd0;
    // stage 8: offset colour, then fog; the tile buffer's entry (read as the pixel enters stage 7, chosen and kept as it leaves). The fog's
    // product of colour and offset, (c + o) * k, is taken as c * k + o * k: the multipliers have their inputs straight
    // from registers, as the bilinear filter's; where c + o saturates the colour is 255, its product p7_fs.
    function automatic [7:0] fogc(input [7:0] c, input [7:0] o, input [8:0] k, input [7:0] fs, input [7:0] fc);
        reg [8:0]  s;
        reg [16:0] p;
        begin
            s = {1'b0, c} + {1'b0, o};
            p = c * k + o * k;
            fogc = add8(s[8] ? fs : p[15:8], fc);
        end
    endfunction
    reg           p8_v;
    reg [TA-1:0]  p8_a;
    reg [31:0]    p8_c;
    wire [23:0]   p8_o = {add8(p7_c[23:16], ofs_g[23:16]), add8(p7_c[15:8], ofs_g[15:8]), add8(p7_c[7:0], ofs_g[7:0])};
    always_ff @(posedge clk) begin
        p8_v <= p7_v;
        p8_a <= p7_a;
        k8   <= k7;
        pr8  <= pr7;
        // (a pair has one depth, so one fog value; most translucent sprites ask for fog and get f = 0)
        p8_c1 <= {p7_c1[31:24], fog1(p7_c1[23:16], p7_k1, p7_fc[23:16], p7_fg1), fog1(p7_c1[15:8], p7_k1, p7_fc[15:8], p7_fg1),
                  fog1(p7_c1[7:0], p7_k1, p7_fc[7:0], p7_fg1)};
        // synthesis translate_off
        if (p7_v && pr7 && p7_fg1 != s8c[18]) $fatal(1, "aw2d_core: lane 1's fog is not its pixel's");
        // synthesis translate_on
        p8_c <= {p7_c[31:24], !s8c[18] ? p8_o : {fogc(p7_c[23:16], ofs_g[23:16], p7_k, p7_fs, p7_fc[23:16]),
                 fogc(p7_c[15:8], ofs_g[15:8], p7_k, p7_fs, p7_fc[15:8]), fogc(p7_c[7:0], ofs_g[7:0], p7_k, p7_fs, p7_fc[7:0])}};
    end

    // The pixel out of the texture unit (stage 6) reads its place in the tile buffer as it moves on; a pixel ahead of it
    // in stage 7, 8 or 9 writes its place one to three clocks later. Within a primitive no place comes twice; one
    // primitive taking over from the last without waiting for it (fastsw) can have a pixel at a place the last one's
    // pixels still write. Then stage 6 (and the texture unit behind it) holds while stages 7 to 9 go on, until those
    // writes are done. hold is worked out a clock ahead, from where the pixels will be.
    // (a pair has both places of its two)
    function automatic same(input [TA-1:0] x, input px, input [TA-1:0] y, input py);
        same = x[TA-1:1] == y[TA-1:1] && (x[0] == y[0] || px || py);
    endfunction
    wire [TA-1:0] p5_a = sb5[32 +: TA];
    wire          pr5  = sb5[SBT-2];
    always_ff @(posedge clk) begin
        if (!hold) hold <= p5_v && ((p6_v && same(p6_a, pr6, p5_a, pr5)) || (p7_v && same(p7_a, pr7, p5_a, pr5)) ||
                                    (p8_v && same(p8_a, pr8, p5_a, pr5)));
        else       hold <= (p7_v && same(p7_a, pr7, p6_a, pr6)) || (p8_v && same(p8_a, pr8, p6_a, pr6));
        if (rst || start) hold <= 1'b0;
    end

    // tile buffers: {valid, depth, ARGB}; one is drawn into, the other is sent out and cleared
    // (each in two memories, for the even x and the odd: a pair's two pixels at once)
    reg  [64:0]   tb0e [0:(1 << (TA - 1)) - 1], tb0o [0:(1 << (TA - 1)) - 1];
    reg  [64:0]   tb1e [0:(1 << (TA - 1)) - 1], tb1o [0:(1 << (TA - 1)) - 1];
    reg  [64:0]   tq0e, tq0o, tq1e, tq1o;
    reg           rbuf;                     // the buffer being drawn into
    reg           fl_busy, fl_buf, fl_q;
    reg [TA-1:0]  fl_i, fl_a;
    reg   [4:0]   fl_tx;
    reg   [3:0]   fl_ty;
    reg           fl_fld;
    reg           p9_v;
    reg [TA-1:0]  p9_a;
    reg  [31:0]   p9_z, p9_dz;              // the pixel's depth, the depth it may leave as it was
    reg           p9_dk;                    // the destination's factor whole (255) in every channel
    reg  [31:0]   bs, bd;                   // the blend's two products, per channel
    wire          p9_we = p9_v;
    // a pixel that adds nothing (the source's term zero, the destination kept whole) leaves the depth as it was
    reg           p9_ft;                    // a translucent pixel that keeps more than half of the destination
    wire          p9_unseen = (p9_dk && bs == 32'd0) || p9_ft;
    wire [64:0]   p9_d  = {1'b1, p9_unseen ? p9_dz : p9_z, add8(bs[31:24], bd[31:24]), add8(bs[23:16], bd[23:16]),
                           add8(bs[15:8], bd[15:8]), add8(bs[7:0], bd[7:0])};
    // the second pixel's
    reg           p9_pr, p9_v1, p9_dk1, p9_ft1;
    reg  [31:0]   p9_z1, p9_dz1, bs1, bd1;
    wire          p9_we1 = p9_v1;
    wire          p9_unseen1 = (p9_dk1 && bs1 == 32'd0) || p9_ft1;
    wire [64:0]   p9_d1 = {1'b1, p9_unseen1 ? p9_dz1 : p9_z1, add8(bs1[31:24], bd1[31:24]), add8(bs1[23:16], bd1[23:16]),
                           add8(bs1[15:8], bd1[15:8]), add8(bs1[7:0], bd1[7:0])};
    wire          p9_we_e = p9_we && !p9_a[0], p9_we_o = p9_pr ? p9_we1 : (p9_we && p9_a[0]);
    wire [64:0]   p9_d_o = p9_pr ? p9_d1 : p9_d;
    wire          fl_e = fl_q && !fl_a[0], fl_o = fl_q && fl_a[0];
    wire [TA-2:0] wa0 = rbuf ? fl_a[TA-1:1] : p9_a[TA-1:1];
    wire [TA-2:0] wa1 = rbuf ? p9_a[TA-1:1] : fl_a[TA-1:1];
    wire [TA-2:0] ra0 = rbuf ? fl_i[TA-1:1] : p6_a[TA-1:1];
    wire [TA-2:0] ra1 = rbuf ? p6_a[TA-1:1] : fl_i[TA-1:1];
    always_ff @(posedge clk) begin
        if (rbuf ? fl_e : p9_we_e) tb0e[wa0] <= rbuf ? 65'd0 : p9_d;
        tq0e <= tb0e[ra0];
    end
    always_ff @(posedge clk) begin
        if (rbuf ? fl_o : p9_we_o) tb0o[wa0] <= rbuf ? 65'd0 : p9_d_o;
        tq0o <= tb0o[ra0];
    end
    always_ff @(posedge clk) begin
        if (rbuf ? p9_we_e : fl_e) tb1e[wa1] <= rbuf ? p9_d : 65'd0;
        tq1e <= tb1e[ra1];
    end
    always_ff @(posedge clk) begin
        if (rbuf ? p9_we_o : fl_o) tb1o[wa1] <= rbuf ? p9_d_o : 65'd0;
        tq1o <= tb1o[ra1];
    end
    // stage 7's pixel's entry is out of the memories; what stage 9 takes of it is chosen in this clock and kept
    // (2026-12-26: the memories' output headed the depth test and the blend)
    wire [64:0]   dq1   = rbuf ? tq1o : tq0o;
    wire [64:0]   dq    = p7_a[0] ? dq1 : rbuf ? tq1e : tq0e;
    reg  [31:0]   dst, dst_z, dst1, dst_z1;
    reg           dst_v;                    // its place had a pixel
    always_ff @(posedge clk) begin
        dst    <= dq[64] ? dq[31:0] : bg_argb;
        dst_z  <= dq[64] ? dq[63:32] : bg_depth;
        dst_v  <= dq[64];
        dst1   <= dq1[64] ? dq1[31:0] : bg_argb;
        dst_z1 <= dq1[64] ? dq1[63:32] : bg_depth;
    end

    // the early depth check's copy of the tile's depths (see "pixels"): a row a word, a 16-bit code a pixel (each
    // pixel's lane is a block memory of its own: 32 of them)
    function automatic [EZB-1:0] zcode(input [31:0] z);
        zcode = z[31] ? '0 : z[30:31-EZB];
    endfunction
    // the copy's row read for the next clock: the walker's next line, but in S_ENT and S_SETTLE the line it would start
    // on whether or not it starts (where it stays, nothing reads the row), so the settle's and switch's conditions
    // (cb_need_q, the next record's) stay off the memory's address (build 20261209a seed 6 missed the system clock there)
    // While it walks, the row is the one the walker goes to if it steps, and the word is kept when it does not (fen
    // low: the texture unit holds it): the hold was in the address before (wy_n), the texture cache's hit through
    // four more levels of logic to 32 block memories, build 20261209f3's miss of the system clock in every seed
    // (seed 7: -0.32 ns). A kept word misses the codes written meanwhile: codes only rise, so it fails no pixel that
    // would pass.
    // While it walks a line the next line's row is read and compared, so that its answers are there as it starts
    // (2026-12-28; ez_qn: ezq is the row after the walker's); the first line of a primitive has them two clocks later.
    reg           ez_qn;
    reg           ez_old;                   // ezq may be older than a write that lowers a code (the fill's last row, or the
                                            // depth of the last pixel before a primitive with other settings, put back)
    wire [8:0]    ez_y1 = wy + LINE_STEP[8:0], ez_y2 = wy + {LINE_STEP[7:0], 1'b0};
    wire          ez_stp = st == S_WALK && fen && line_end && !last_y;     // to the primitive's next line
    wire [8:0]    ez_ra = (st == S_ENT || st == S_SWAP) ? s_ys : st == S_SETTLE ? ys :
                          (st != S_WALK || (ez_old && !line_end)) ? wy : !line_end ? ez_y1 :
                          last_y ? s_ys : ez_qn ?   // (last_y: should the next primitive not take over, S_ENT reads again)
                          ez_y2 : ez_y1;
    wire          ez_re = !(st == S_WALK && !fen);
    reg  [31:0][EZB-1:0] ezm [0:(1 << ROWB) - 1];
    reg  [31:0][EZB-1:0] ezq;
    // (a pair's second pixel's depth is not kept: a code too low only fails to leave a hidden pixel out; so no pairs
    // where a pixel may lower a depth: a picture the game sorted, with a test that lets a farther one through)
    wire          ez_we = ezc_busy || p9_we;
    wire [ROWB-1:0] ez_wa = ezc_busy ? ezc_i : p9_a[TA-1:5];
    wire [EZB-1:0] ez_wd = ezc_busy ? zcode(bg_depth) : zcode(p9_d[63:32]);
    integer       el;
    // (2026-12-28: written from registers, a clock later: the blend's products were on the way to 32 block memories. The
    // walker may find a code a clock older for it: codes only rise while a primitive that is
    // checked is on its way, ez_old below, so again it fails no pixel that would pass. A read at the edge of a write to its
    // place must give the old code, as the simulation's does: no no_rw_check here.)
    reg           ezw_v;
    reg [ROWB-1:0] ezw_a;
    reg  [31:0]   ezw_m;                    // the places of the row written
    reg [EZB-1:0] ezw_d;
    wire [ROWB-1:0] ez_rr = ez_ra[ROWB + LINE_STEP - 2 : LINE_STEP - 1];
    always_ff @(posedge clk) begin
        ezw_v <= ez_we; ezw_a <= ez_wa; ezw_d <= ez_wd;
        for (el = 0; el < 32; el = el + 1) begin
            ezw_m[el] <= ezc_busy || p9_a[4:0] == el;
            if (ezw_v && ezw_m[el]) ezm[ezw_a][el] <= ezw_d;
        end
        if (ez_re) ezq <= ezm[ez_rr];
    end
    reg  [31:0]   ez_f;
    always_comb for (el = 0; el < 32; el = el + 1) ez_f[el] = ez_zm <= {1'b0, ezq[el]};
    // For each place of the row, in registers: from it on 8 (4) pixels fail; all to the line's end do. (2026-12-28: the
    // walker's place's are picked from these a clock ahead, below. So the check starts at a primitive's third clock,
    // no longer at its second (at its later lines' second, their rows are read ahead): the memory, the comparisons, the pick, the skip and cur's step do not fit in two.)
    reg  [31:0]   ez_xm;                    // the places past the line's end
    always_ff @(posedge clk) if (cp) ez_xm <= ~(32'hFFFFFFFF >> (5'd31 - s_xe[4:0]));
    (* dont_retime *) reg [31:0] ezr_8, ezr_4, ezr_e;
    always_ff @(posedge clk) if (!ez_qn || ez_stp) for (int i = 0; i < 32; i = i + 1) begin
        ezr_8[i] <= i <= 24 && &ez_f[(i < 25 ? i : 24) +: 8];
        ezr_4[i] <= i <= 28 && &ez_f[(i < 29 ? i : 28) +: 4];
        ezr_e[i] <= &((ez_f | ez_xm) | ~(32'hFFFFFFFF << i));
    end
    // the three answers 0 to 8 places on from the walker's (past the row's end nothing reads them)
    wire [31:0]   ez_k8 = ezr_8 >> wx[4:0], ez_k4 = ezr_4 >> wx[4:0], ez_ke = ezr_e >> wx[4:0];
    reg           ez_rv, ez_rev;            // ezr_8 and ezr_4 (ezr_e) are the walker's row's, for the current primitive
    // the next clock's, where the walker goes (as wx_n; where a line ends only the take-over on the same row counts, ez_v)
    wire          ez_ne = !fen ? ez_ke[0] : skip8 ? ez_ke[8] : skip4 ? ez_ke[4] : step2 ? ez_ke[2] : ez_ke[1];
    wire          ez_n8 = !fen ? ez_k8[0] : line_end ? ezr_8[s_xs[4:0]] : skip8 ? ez_k8[8] : skip4 ? ez_k8[4] : step2 ? ez_k8[2] : ez_k8[1];
    wire          ez_n4 = !fen ? ez_k4[0] : line_end ? ezr_4[s_xs[4:0]] : skip8 ? ez_k4[8] : skip4 ? ez_k4[4] : step2 ? ez_k4[2] : ez_k4[1];
    always_ff @(posedge clk) begin
        ez_he <= ez_ne; ezg_he <= {EZG{ez_ne}};
        ez_rev <= ez_stp ? ez_qn && ez_md : st == S_WALK && (!fen || !line_end) && (ez_rev || (!ez_qn && ez_md && !ez_old));
        if (ez_re) ez_qn <= st == S_WALK && (line_end ? ez_stp && ez_qn : !ez_old);
        ez_ev  <= st == S_WALK && (!fen || !line_end) && ez_rev;
    end
    // synthesis translate_off
    // what was picked ahead against the copy as it is now, its last write with it: what is left out must still fail
    logic [31:0]  ezs_f;
    always_comb for (int i = 0; i < 32; i = i + 1)
        ezs_f[i] = ez_zm <= {1'b0, ezw_v && ezw_m[i] && ezw_a == wy[ROWB + LINE_STEP - 2 : LINE_STEP - 1] ? ezw_d :
                                   ezm[wy[ROWB + LINE_STEP - 2 : LINE_STEP - 1]][i]};
    always_ff @(posedge clk) if (!rst && st == S_WALK && ez_md)
        for (int i = 0; i < 32; i = i + 1)
            if (!ezs_f[i] && i >= wx[4:0] && i <= xe[4:0] &&
                ((ez_v && ez_h8 && i < wx[4:0] + 8) || (ez_v && ez_h4 && i < wx[4:0] + 4) || (ez_ev && ez_he)))
                $fatal(1, "aw2d_core: the early depth check picked ahead leaves out a pixel that passes");
    // synthesis translate_on
    wire [EZB:0]  ez_zn = {1'b0, zcode(n_depth)} + 2'd2;      // the next primitive's
    wire          ez_stay = st == S_WALK && (!fen || !line_end || (last_y && fastsw && ez_zn <= ez_zm &&
                s_ys[ROWB + LINE_STEP - 2 : LINE_STEP - 1] == wy[ROWB + LINE_STEP - 2 : LINE_STEP - 1]));
    always_ff @(posedge clk) begin
        ez_h8 <= ez_n8; ezg_h8 <= {EZG{ez_n8}};
        ez_h4 <= ez_n4; ezg_h4 <= {EZG{ez_n4}};
        // still the walker's row in the next clock, and still failing for the primitive then: the same one, or the
        // next one taken over at once on the same row whose nearest depth is not nearer (it fails wherever this one
        // does)
        ez_rv <= ez_stp ? ez_qn : ez_stay && (ez_rv || (!ez_qn && !ez_old));
        ez_v  <= ez_stay && ez_rv;
        ez_old <= ezc_busy || ezc_d || kflip || (ez_old && !ez_re);
        ezc_d <= ezc_busy;
        if (take) begin ezc_busy <= 1'b1; ezc_i <= '0; end
        else if (ezc_busy) begin ezc_i <= ezc_i + 1'b1; if (&ezc_i) ezc_busy <= 1'b0; end
        if (rst) ezc_busy <= 1'b0;
    end

    // the least of the tile's depths (tl_*, see the control): from the first pixel written at each place
    reg           p9_1st;                   // its place had none
    reg  [EZB-1:0] tl_e;                    // the fetched entry's depth
    wire [EZB-1:0] tl_c = zcode(p9_d[63:32]);
    always_ff @(posedge clk) begin
        if (p9_we && p9_1st) begin
            tl_n <= tl_n + 1'b1;
            if (tl_c < tl_min) tl_min <= tl_c;
        end
        tl_ok  <= tl_n[TA] && !d_ord;
        tl_e   <= zcode(pf_sel ? ent2p_q[31:0] : entp_q[31:0]);      // (pf_e stands since P_IDLE: there in P_ENT)
        tl_hid <= ({1'b0, tl_e} + 2'd2) <= {1'b0, tl_min};
        if (take || rst) begin tl_n <= '0; tl_min <= '1; tl_ok <= 1'b0; end
    end

    // stage 9: depth test and blend
    reg           zpass;
    wire [31:0]   pz = s9c[57] ? p8_zf : s9d;
    wire          s9_trl = s9c[60] && !presort;
    always_comb begin
        case (s9c[15:13])
            3'd0:    zpass = 1'b0;
            3'd1:    zpass = pz <  dst_z;
            3'd2:    zpass = pz == dst_z;
            3'd3:    zpass = pz <= dst_z;
            3'd4:    zpass = pz >  dst_z;
            3'd5:    zpass = pz != dst_z;
            3'd6:    zpass = pz >= dst_z;
            default: zpass = 1'b1;
        endcase
    end
    function automatic [7:0] factor(input [2:0] f, input [7:0] other, input [7:0] sa, input [7:0] da);
        begin
            case (f)
                3'd0:    factor = 8'd0;
                3'd1:    factor = 8'hff;
                3'd2:    factor = other;
                3'd3:    factor = ~other;
                3'd4:    factor = sa;
                3'd5:    factor = ~sa;
                3'd6:    factor = da;
                default: factor = ~da;
            endcase
        end
    endfunction
    // Lane 1 has the blends of c_pm only: source factor one or the source's alpha, destination factor one or the
    // inverse of the source's alpha.
    reg           zpass1;
    wire          z1_lt = s9d < dst_z1, z1_eq = s9d == dst_z1;
    always_comb begin
        case (s9c[15:13])
            3'd0:    zpass1 = 1'b0;
            3'd1:    zpass1 = z1_lt;
            3'd2:    zpass1 = z1_eq;
            3'd3:    zpass1 = z1_lt || z1_eq;
            3'd4:    zpass1 = !z1_lt && !z1_eq;
            3'd5:    zpass1 = !z1_eq;
            3'd6:    zpass1 = !z1_lt;
            default: zpass1 = 1'b1;
        endcase
    end
    wire [7:0]    f1_s = s9c[8] ? p8_c1[31:24] : 8'hff;         // (4: the source's alpha; 1: one)
    wire [7:0]    f1_d = s9c[11] ? ~p8_c1[31:24] : 8'hff;       // (5: its inverse; 1: one)
    integer c1;
    always_ff @(posedge clk) begin
        p9_pr  <= pr8;
        p9_v1  <= p8_v && pr8 && zpass1;
        p9_z1  <= (s9c[12] || (s9_trl && z1_lt)) ? dst_z1 : s9d;
        p9_dz1 <= dst_z1;
        p9_dk1 <= f1_d == 8'hff;
        p9_ft1 <= s9_trl && f1_d[7];
        for (c1 = 0; c1 < 4; c1 = c1 + 1) begin
            bs1[8 * c1 +: 8] <= mul8(p8_c1[8 * c1 +: 8], f1_s);
            bd1[8 * c1 +: 8] <= mul8(dst1[8 * c1 +: 8], f1_d);
        end
    end
    integer ch;
    always_ff @(posedge clk) begin
        p9_v <= p8_v && zpass;
        p9_a <= p8_a;
        p9_1st <= !dst_v;
        k9   <= k8;
        // A pixel that adds nothing leaves the colour as it was, so it leaves the depth too (p9_unseen: the source's
        // term zero and the destination's factor whole in every channel: source alpha / inverse source alpha with
        // alpha 0, an added black, ...): on the chip, which sorts translucent polygons per pixel, such a texel hides
        // nothing; here, sorted per primitive, its depth kept what came after it out (NeoGeo Battle Coliseum's
        // stages: black blocks around the sprites, black wedges across the backgrounds, 2026-12-01; Knights of
        // Valour's summon: an added black wedge over its white glow, 2026-12-04). Opaque and punch-through pixels
        // (one / zero) never are such.
        // (nor does a translucent pixel behind what is there, drawn with the test "always": the chip tests a translucent
        // layer against the opaque depth only; Victory Furlong's flash at 0.02 on the horse at 0.043 let the red veil at
        // 0.025 through the horse, 2026-12-11)
        p9_z  <= (s9c[12] || (s9_trl && pz < dst_z)) ? dst_z : pz;
        p9_dz <= dst_z;
        p9_dk <= 1'b1;
        p9_ft <= s9_trl;
        for (ch = 0; ch < 4; ch = ch + 1) begin
            bs[8 * ch +: 8] <= mul8(p8_c[8 * ch +: 8], factor(s9c[8:6], dst[8 * ch +: 8],  p8_c[31:24], dst[31:24]));
            bd[8 * ch +: 8] <= mul8(dst[8 * ch +: 8],  factor(s9c[11:9], p8_c[8 * ch +: 8], p8_c[31:24], dst[31:24]));
            if (factor(s9c[11:9], p8_c[8 * ch +: 8], p8_c[31:24], dst[31:24]) != 8'hff) p9_dk <= 1'b0;
            if (factor(s9c[11:9], p8_c[8 * ch +: 8], p8_c[31:24], dst[31:24]) < 8'h80) p9_ft <= 1'b0;
        end
    end

    // sending a finished tile out and clearing its buffer
    wire          hand = st == S_TEND && !fl_busy && !fl_q;     // the sender takes the tile just drawn
    wire [64:0]   fq   = fl_buf ? (fl_a[0] ? tq1o : tq1e) : (fl_a[0] ? tq0o : tq0e);
    always_ff @(posedge clk) begin
        fb_valid <= 1'b0;
        fl_q     <= 1'b0;
        if (rst) fl_busy <= 1'b0;
        else if (fl_busy) begin
            if (fb_ready) begin
                fl_q <= 1'b1;               // entry fl_i is read at this edge
                fl_a <= fl_i;
                fl_i <= fl_i + 1'b1;
                if (&fl_i) fl_busy <= 1'b0;
            end
        end else if (hand) begin
            fl_busy <= 1'b1; fl_buf <= rbuf; fl_i <= '0; fl_tx <= tx; fl_ty <= ty; fl_fld <= fld;
        end
        if (fl_q) begin
            fb_valid <= 1'b1;
            fb_x     <= {fl_tx, fl_a[4:0]};
            fb_y     <= (LINE_STEP == 2) ? {fl_ty, fl_a[TA-1:5], fl_fld} : {fl_ty, fl_a[TA-1:5]};
            fb_rgb   <= fq[64] ? fq[23:0] : bg_argb[23:0];
            fb_a     <= fq[64] ? fq[31:24] : bg_argb[31:24];
        end
    end

    // ------------------------------------------------------------------------------------------------ the sequencer
    reg   [3:0]  dcnt;
    wire  [9:0]  c_x0   = rde[9:0];         // (beat 2, in pair 1)
    wire  [9:0]  c_x1   = rde[19:10];
    wire  [8:0]  c_y0   = rde[28:20];
    wire  [8:0]  c_y1   = rde[37:29];
    wire  [9:0]  c_xs   = (c_x0 > tx0) ? c_x0 : tx0;
    wire  [9:0]  c_xe   = (c_x1 < (tx0 | 10'd31)) ? c_x1 : (tx0 | 10'd31);
    wire  [8:0]  c_ym   = (c_y0 > ty0) ? c_y0 : ty0;
    wire  [8:0]  c_ys   = (LINE_STEP == 2) ? c_ym + {8'd0, c_ym[0] ^ fld} : c_ym;
    wire  [8:0]  c_ye   = (c_y1 < (ty0 | 9'd31)) ? c_y1 : (ty0 | 9'd31);
    wire         last_x = rem == 5'd0;          // (line_end: the line's last step, a skip included)
    // the primitive's last line: which one it is is found as the primitive takes over (2026-12-28: it was wy + LINE_STEP > ye,
    // on the way to the early depth check's memory). Only where there is a line, and all of them are in the tile's 32.
    reg  [ROWB-1:0] yl;
    wire [4:0]   s_yn = s_ye[4:0] - (LINE_STEP == 2 ? {4'd0, s_ys[0]} : 5'd0);
    always_ff @(posedge clk) if (cp) yl <= s_yn[ROWB + LINE_STEP - 2 : LINE_STEP - 1];
    wire         last_y = wy[ROWB + LINE_STEP - 2 : LINE_STEP - 1] == yl;
    // synthesis translate_off
    always_ff @(posedge clk) if (!rst && st == S_WALK && last_y != ({1'b0, wy} + LINE_STEP[9:0] > {1'b0, ye}))
        $fatal(1, "aw2d_core: the primitive's last line is not the one found as it took over");
    // synthesis translate_on
    wire [11:0]  n_sum  = {1'b0, lm_data[10:0]} + {1'b0, lm_data[26:16]};

    // Registered (it heads the codebook tag compare and the texture cache's grants): up from S_SETTLE's second
    // clock, which the settle count covers, and down with the state.
    reg          cb_need_q;
    assign       cb_need = cb_need_q;
    // the texture unit looks the codebook up from the settle's first clock (cb_need rises in its second, cb_ready is
    // asked for in its third)
    assign       cb_look = st == S_SETTLE && c_tex && ctl[35] && !empty;
    always_comb begin
        ent_ra  = m_ra;
        ent2_ra = m_ra;
    end
    wire [10:0]  pf_nx  = d_near ? n_op : pf_e + 11'd1;      // past the hidden entries
    wire         pf_sel = (pf_e >= n_op) ? sres : osres;      // the entry being fetched is in the second memory
    // the front's tile taken over by the drawing
    wire         take   = st == S_NEXT && fs == F_RDY;
    // The list memory's port: the record fetch (pf) and the front take turns, whole requests each (their words come
    // back in order, to whoever asked: rv_on, the front's F_HDRW and F_LISTW). The records first: the front asks only
    // when no record request is on its way or about to be made; the record fetch waits while the front's is.
    wire         pf_want = pf_run && n_buf != 5'd16;
    wire         f_lmbusy = fs == F_HDRW || fs == F_LISTW;
    wire         f_lmok  = pf == P_IDLE && n_rq == 5'd0 && !pf_want && !lm_req;
    wire         d_has   = st != S_IDLE && st != S_NEXT;    // the drawing has a tile
    // the front tile's place (11'h7FF: none yet): after the drawn tile's entries, or before them, or from 0 when the
    // drawing reads no more entries (pf_run low: all its records asked for)
    wire [10:0]  fb_new  = (!d_has || !pf_run) ? 11'd0 :
                           ({1'b0, n_all} + {1'b0, f_cnt} <= 12'd2047) ? n_all :
                           (f_cnt <= dbase) ? 11'd0 : 11'h7FF;
    // its bursts: 32 beats while the drawing fetches records (they wait for a burst), else 128
    wire [10:0]  f_burst = (d_has && pf_run) ? 11'd32 : 11'd128;
    // the next primitive takes over: the walker is done with the last one and its pixels are through
    // The next primitive whose settings for the stages after the walker are the current one's (most triangles of a
    // model: same texture, blend and depth modes) needs no wait for them to empty. Its depth exponent and perspective
    // shifts go with each pixel; the flat depth matters only without a depth plane, the offset colour only with ctl[3],
    // the 240p rows only with ctl[59]. Registered: n_* and ctl stay as they are while nx_ok.
    localparam [63:0] M_AFTER = 64'h3FFFFFFF0007FFFA;  // ctl bits read after the walker: 1, 3-18, 32-61
    // Not across a picture's start (ctl_ok): the texture unit forgets its codebooks then, and only S_SETTLE has one
    // loaded (Samurai Shodown VI's second field came out black where its first primitive was the last field's).
    reg          nsame, ctl_ok;
    // A primitive with other settings may start while the last one's pixels are on their way (in the other bank) when
    // its codebook, if it is VQ, is loaded (cb_nrdy; 2026-12-22: each bank has its codebook's slot in the texture unit;
    // it had one, and VQ textures waited: 10-13% of Dolphin Blue's and Demolish Fist's heaviest fields) and the early
    // depth check stays safe: the pixels
    // on their way can only raise the depth (translucent, no depth write, tests "never", "greater", "greater or
    // equal"), or the new primitive's test has no check (whatever its plane: a primitive after it with the same settings
    // takes over in the same bank, and its plane may allow the check).
    reg          n_ov;
    always_ff @(posedge clk)
        n_ov  <= ((ctl[60] && !presort) || ctl[12] || ctl[15:13] == 3'd0 || ctl[15:13] == 3'd4 || ctl[15:13] == 3'd6 ||
                  !(n_ctl[15:13] == 3'd4 || n_ctl[15:13] == 3'd6));
    always_ff @(posedge clk)
        nsame <= ctl_ok && ((ctl ^ n_ctl) & M_AFTER) == 64'd0 && tex_addr == n_tex_addr && (ctl[57] || depth == n_depth) &&
                 (!ctl[3] || ofs_rgb == n_ofs_rgb) && (!ctl[59] || (vlo_r == n_vlo && vsp_r == n_vspan)) &&
                 (!ctl[61] || (ulo_q == n_ulo && usp_q == n_uspan));
    // such a primitive takes over in the clock the walker leaves the last one (or as soon as it is unpacked, if the
    // walker had to wait for it), and is walked from the next
    wire         fastsw = st == S_WALK && fen && line_end && last_y && nx_ok && nsame && !s_empty;
    wire         entsw  = st == S_ENT && nx_ok && nsame && !s_empty && !ezc_busy;
    // the stages before the texture unit's queue are empty, and no pixel of the other bank is on its way
    // (nor one of it in stage 9, its depth not written yet, 2026-12-22: the new primitive's first row was read from the early
    // check's copy before a write that puts the depth back, and a pixel that passes was left out)
    wire         ov_rdy = !q_any && fb_n == 2'd0 && !tex_fbusy && bk_n[!kb] == 7'd0 && !(p9_v && k9 != kb);
    wire         ovsw   = (st == S_ENT || st == S_SWAP) && nx_ok && !s_empty && ctl_ok && !nsame && n_ov && ov_rdy &&
                          (!(n_ctl[1] && n_ctl[35]) || cb_nrdy) &&
                          !ezc_busy;
    wire         cp     = (st == S_SWAP && nx_ok && !dr_pend) || fastsw || entsw || ovsw;
    wire         kflip  = cp && !fastsw && !entsw;       // the new primitive takes the other bank

    // where the walker goes at this edge (the early depth check's memories are read there)
    always_comb begin
        wx_n = wx; wy_n = wy; rem_n = rem;
        case (st)
            S_ENT:    if (entsw || ovsw) begin wx_n = s_xs; wy_n = s_ys; rem_n = s_span; end
            S_SWAP:   if (ovsw) begin wx_n = s_xs; wy_n = s_ys; rem_n = s_span; end
            S_SETTLE: if (dcnt == 4'd2 && (!cb_need || cb_ready) && !ezc_busy) begin wx_n = xs; wy_n = ys; rem_n = span; end
            S_WALK:   if (fen) begin
                if (!line_end) begin
                    wx_n  = wx + (skip8 ? 10'd8 : skip4 ? 10'd4 : step2 ? 10'd2 : 10'd1);
                    rem_n = rem - (skip8 ? 5'd8 : skip4 ? 5'd4 : step2 ? 5'd2 : 5'd1);
                end
                else if (last_y && fastsw) begin wx_n = s_xs; wy_n = s_ys; rem_n = s_span; end
                else begin wx_n = xs; wy_n = wy + LINE_STEP[8:0]; rem_n = span; end
            end
            default: ;
        endcase
    end
    always_ff @(posedge clk) begin wx <= wx_n; wy <= wy_n; rem <= rem_n; end
    // synthesis translate_off
    always_ff @(posedge clk)
        if (!rst && st == S_WALK && {5'd0, rem} != xe - wx) $fatal(1, "aw2d_core: rem is not xe - wx");
    // synthesis translate_on

    always_ff @(posedge clk) begin
        ent_we <= 1'b0;
        ent2_we <= 1'b0;
        ld     <= 1'b0;
        cb_need_q <= st == S_SETTLE && c_tex && ctl[35] && !empty;
        if (rst) begin
            cb_need_q <= 1'b0;
            st <= S_IDLE; busy <= 1'b0; lm_req <= 1'b0; rbuf <= 1'b0; kb <= 1'b0;
            fs <= F_IDLE;       // (2026-12-26: left out until now, a reset while the front waited for its words stopped it for good)
            pf <= P_IDLE; pf_run <= 1'b0; pf_b <= 4'd0; rv_b <= 4'd0; rv_i <= 5'd0; n_buf <= 5'd0; n_rq <= 5'd0;
            rb_ok <= 16'd0; h_ok <= 16'd0;
            ub <= 4'd0; su <= 1'b0; u_end <= 1'b0; uv <= 1'b0; nx_ok <= 1'b0; u_wait <= 1'b0;
        end else begin
        // the fetch of the records, in order, into the 16 buffers in turn (2026-12-20: more buffers, measured: Dolphin heavy fields -4..-7%): a request as soon as a buffer is free and
        // the last request was taken (P_RECV: its words may still be on their way)
        case (pf)
            P_IDLE: if (pf_want && !f_lmbusy) pf <= P_ENT;
            P_ENT:  pf <= (tl_ok && pf_e < n_op) ? P_CHK : P_REQ;       // the entry is read at this edge (port B)
            P_CHK:  pf <= P_CHK2;                               // its depth against the tile's least (tl_hid)
            P_CHK2: if (!tl_hid) pf <= P_REQ;
                else begin
                    pf <= P_IDLE;
                    pf_e  <= pf_nx;
                    // (n_end - (pf_nx - pf_e))
                    n_end <= n_end + (d_near ? ~n_op : 11'h7FF) + (d_near ? pf_e : 11'd0) + {10'd0, d_near};
                    if (d_near ? n_op == n_all : pf_e + 11'd1 == n_all) pf_run <= 1'b0;
                end
            P_REQ: begin
                lm_req <= 1'b1; lm_addr <= pf_sel ? ent2p_q[55:32] : entp_q[55:32];
                lm_len <= {3'd0, pf_sel ? ent2p_q[60:56] : entp_q[60:56]};
                rq_len[pf_b] <= pf_sel ? ent2p_q[60:56] : entp_q[60:56];
                pf <= P_RECV;
            end
            P_RECV: if (lm_ack) begin
                lm_req <= 1'b0; pf_b <= pf_b + 4'd1; pf <= P_IDLE;
                pf_e <= pf_e + 11'd1;
                if (pf_e + 11'd1 == n_all) pf_run <= 1'b0;
            end
        endcase
        // the words coming back, in order of the requests
        if (rv_on && lm_valid) begin
            rv_i <= rv_i + 5'd1;
            if (rv_i == 5'd0) h_vq[rv_b] <= lm_data[1] && lm_data[35];
            if (rv_i == 5'd1) begin h_addr[rv_b] <= lm_data[20:0]; h_ok[rv_b] <= 1'b1; end
            if (rv_i + 5'd1 == rq_len[rv_b]) begin
                rb_ok[rv_b] <= 1'b1; rb_len[rv_b] <= rq_len[rv_b]; rv_b <= rv_b + 4'd1; rv_i <= 5'd0;
            end
        end
        n_rq  <= n_rq + {4'd0, pf == P_RECV && lm_ack} - {4'd0, rv_on && lm_valid && rv_i + 5'd1 == rq_len[rv_b]};
        n_buf <= n_buf + {4'd0, pf == P_RECV && lm_ack} - {4'd0, su && uv && ubc + 4'd1 == u_np};
        // the next primitive unpacked from buffer ub, a pair of beats a clock: beats 0 and 1, then 2 and 3, then an
        // attribute a pair (its first value and step in x, its step in y), whose first value at (xs, ys) is worked
        // out in two more clocks (mA, mB, then a_start into s_cur, ld)
        u_end <= 1'b0;
        // (a primitive with fog and one depth waits for its f: at most a few clocks, as it starts with the first beats)
        if (u_end || u_wait) begin
            if (fl_v[3:0] == 4'd0) begin nx_ok <= 1'b1; u_wait <= 1'b0; end
            else u_wait <= 1'b1;
        end
        if (!su && !u_end && !u_wait && !nx_ok && rb_ok[ub]) begin
            su <= 1'b1; uc <= 4'd0; uv <= 1'b0; u_np <= rb_len[ub][4:1];
        end
        if (su) begin
            if (uc < u_np) uc <= uc + 4'd1;         // pair uc is read at this edge
            uv  <= uc < u_np;
            ubc <= uc;
            if (uv) begin
                case (ubc)
                    4'd0: begin n_ctl <= rde; n_tex_addr <= rdo[20:0]; n_vspan <= rdo[31:21]; n_depth <= rdo[63:32]; n_zsat <= 1'b0; end
                    4'd1: begin
                        n_ofs_rgb <= rde[61:38];
                        s_xs <= c_xs; s_xe <= c_xe; s_ys <= c_ys; s_ye <= c_ye;
                        dxs <= c_xs - c_x0; dys <= c_ys - c_y0;
                        s_empty <= c_xs > c_xe || c_ys > c_ye;
                        s_flat <= rdo[31:0]; n_zexp <= rdo[39:32]; n_shu <= rdo[45:40]; n_shv <= rdo[51:46];
                        n_vlo <= rdo[63:52];
                        aslot <= nxt(present, 4'd0);
                    end
                    default: begin
                        a_ref   <= rde[31:0];
                        a_ddx   <= rde[57:32];
                        a_ddy   <= rdo[25:0];
                        mA      <= $signed(rde[57:32]) * $signed({1'b0, dxs});
                        mB      <= $signed(rdo[25:0]) * $signed({1'b0, dys});
                        ld      <= 1'b1;
                        ld_slot <= aslot;
                        if (aslot == 4'd9) n_zsat <= rde[58];
                        if (aslot == 4'd0) begin n_ulo <= rdo[48:37]; n_uspan <= rdo[36:26]; end
                        aslot   <= nxt(present, aslot + 4'd1);
                    end
                endcase
                if (ubc + 4'd1 == u_np) begin
                    su <= 1'b0; uv <= 1'b0; u_end <= 1'b1;
                    rb_ok[ub] <= 1'b0; h_ok[ub] <= 1'b0; ub <= ub + 4'd1;    // the buffer is free: a record after it
                end
            end
        end
        case (st)
            S_IDLE: if (start) begin
                busy <= 1'b1; fld <= field; st <= S_NEXT; ctl_ok <= 1'b0;
            end
            // the front's tile taken over (take): its entries [f's base, f_all), drawn from the first
            S_NEXT: if (fs == F_RDY) begin
                tx <= ftx; ty <= fty; n_op <= f_op; n_all <= f_all; n_end <= f_all; d_ord <= op_bad; d_near <= !op_uns; dbase <= fbase; sres <= f_sres; osres <= f_osres;
                e <= fbase; pf_e <= fbase;
                if (f_all == fbase) st <= S_TEND;
                else begin st <= S_ENT; pf_run <= 1'b1; end
            end
            // draw entry e: wait until it is unpacked (S_REC is no longer used). One with no pixels in this tile's
            // lines is passed over at once.
            S_ENT: if (nx_ok) begin
                if (entsw || ovsw) st <= S_WALK;                             // (wx, wy: wx_n, wy_n)
                else if (!s_empty) st <= S_SWAP;
                else begin
                    nx_ok <= 1'b0;
                    if (e + 11'd1 == n_end) st <= S_DRAIN;
                    else e <= e + 11'd1;
                end
            end else if (e == n_end) st <= S_DRAIN;                         // (the last entries were left out)
            // the last primitive's pixels through: the new one's settings take over (cp), the walker's in the same clock
            S_SWAP: if (ovsw) st <= S_WALK;
                    else if (cp) begin dcnt <= 4'd0; st <= S_SETTLE; ctl_ok <= 1'b1; end
            // a VQ texture's codebook must be there (cb_need rises in the second clock); then walk
            S_SETTLE: begin
                if (dcnt != 4'd2) dcnt <= dcnt + 4'd1;
                else if ((!cb_need || cb_ready) && !ezc_busy) begin
                    dcnt <= 4'd0;
                    cb_need_q <= 1'b0;
                    if (!empty) st <= S_WALK;
                    else if (e + 11'd1 == n_end) st <= S_DRAIN;
                    else begin e <= e + 11'd1; st <= S_ENT; end
                end
            end
            S_WALK: if (fen) begin
                if (line_end) begin
                    if (last_y) begin
                        dcnt <= 4'd0;
                        if (fastsw) e <= e + 11'd1;                             // the next one at once
                        else if (e + 11'd1 == n_end) st <= S_DRAIN;
                        else begin e <= e + 11'd1; st <= S_ENT; end
                    end
                end
            end
            // wait until the primitive's last pixel has left the texture unit and the three stages after it
            S_DRAIN: if (!dr_pend) st <= S_TEND;
            // the tile is done: its buffer goes to the sender once the sender is free
            S_TEND: if (hand) begin
                rbuf <= !rbuf;
                st <= (tx == 5'd19 && ty == 4'd14) ? S_LAST : S_NEXT;
            end
            S_LAST: if (!fl_busy && !fl_q && !tex_fetching) begin
                busy <= 1'b0; st <= S_IDLE;
            end
            default: st <= S_IDLE;
        endcase
        // ---- the front: the next tile's header, its entries into the entry memories at fbase, its sort
        case (fs)
            F_IDLE: if (st == S_IDLE && start) begin ftx <= 5'd0; fty <= 4'd0; fs <= F_HDR; end
            F_HDR: if (f_lmok) begin
                lm_req <= 1'b1; lm_addr <= hdr_base + {15'd0, ftile}; lm_len <= 8'd1; fs <= F_HDRW;
            end
            F_HDRW: begin
                if (lm_ack) lm_req <= 1'b0;
                if (lm_valid) begin
                    f_opc    <= lm_data[10:0];
                    f_cnt    <= (n_sum > 12'd1535) ? 11'd1535 : n_sum[10:0];
                    tr_uns   <= 1'b0;
                    f_sres   <= 1'b0; f_osres <= 1'b0; op_uns <= 1'b0; op_bad <= 1'b0; lastk <= 32'hFFFFFFFF;
                    tr_ptr   <= lm_data[55:32] + 24'd1536 - {13'd0, lm_data[26:16]};
                    la       <= (lm_data[10:0] == 11'd0) ? lm_data[55:32] + 24'd1536 - {13'd0, lm_data[26:16]} : lm_data[55:32];
                    if (n_sum == 12'd0) begin f_op <= fbase; f_all <= fbase; fs <= F_RDY; end
                    else fs <= F_PLACE;
                end
            end
            // its place (fb_new)
            F_PLACE: if (fb_new != 11'h7FF) begin
                fbase <= fb_new; fe <= fb_new; f_op <= fb_new + f_opc; f_all <= fb_new + f_cnt; fs <= F_LIST;
            end
            F_LIST: if (f_lmok) begin
                lm_req <= 1'b1; lm_addr <= la;
                lm_len <= (seg_left > f_burst) ? f_burst[7:0] : seg_left[7:0];
                ck     <= (seg_left > f_burst) ? f_burst[7:0] : seg_left[7:0];
                fs <= F_LISTW;
            end
            F_LISTW: begin
                if (lm_ack) lm_req <= 1'b0;
                if (lm_valid) begin
                    ent_we <= 1'b1; ent_wd <= lm_data[60:0];
                    lastk <= lm_data[31:0];
                    if (tr_last_uns) tr_uns <= 1'b1;
                    if (fe < f_op) begin if (k_gt) op_uns <= 1'b1; if (lm_data[61]) op_bad <= 1'b1; end
                    ent_wa <= (fe < f_op) ? fe : f_all + f_op - 11'd1 - fe;
                    fe <= fe + 11'd1;
                    la <= (fe + 11'd1 == f_op) ? tr_ptr : la + 24'd1;
                    ck <= ck - 8'd1;
                    if (ck == 8'd1) fs <= F_LIST;
                    if (fe + 11'd1 == f_all) begin
                        fs <= F_SEL;
                        tr_need <= f_op + 11'd1 < f_all && (tr_uns || tr_last_uns) && !presort;
                    end
                end
            end
            // sort: a pair of runs from mi (run 1 up to mae, run 2 up to mbe), their heads asked for
            F_SEL: begin
                mw <= 11'd1; msrc <= 1'b0; tr_need <= 1'b0; sop <= !tr_need;
                s_lo <= tr_need ? f_op : fbase; s_hi <= tr_need ? f_all : f_op; mi <= tr_need ? f_op : fbase;
                if (!tr_need && !op_bad && st != S_NEXT) op_uns <= 1'b0;     // (in order once sorted, or already)
                fs <= (tr_need || (op_uns && !op_bad && st != S_NEXT)) ? F_MS : F_RDY;
            end
            F_MS: if (!ent_we && !ent2_we) begin     // (a write still on its way may be to the first read)
                ma_ <= mi; mae <= m_e1; mb_ <= m_e1; mbe <= m_e2; mo <= mi; md <= 2'd0; fs <= F_MRD;
            end
            F_MRD: begin
                case (md)
                    2'd0: begin ha <= mq; md <= 2'd1; end
                    2'd1: begin hb <= mq; fs <= F_MO; end
                    2'd2: begin ha <= mq; fs <= F_MO; end
                    default: begin hb <= mq; fs <= F_MO; end
                endcase
            end
            // the next entry of the merged run; then the next pair, the next pass, or done
            F_MO: begin
                if (msrc) begin ent_we <= 1'b1; ent_wa <= mo; ent_wd <= takeA ? ha : hb; end
                else begin ent2_we <= 1'b1; ent2_wa <= mo; ent2_wd <= takeA ? ha : hb; end
                mo <= mo + 11'd1;
                if (takeA) begin ma_ <= ma_ + 11'd1; md <= 2'd2; end
                else begin mb_ <= mb_ + 11'd1; md <= 2'd3; end
                fs <= F_MRD;
                if (mo + 11'd1 == mbe) begin
                    if (mi_2w < {1'b0, s_hi}) begin mi <= mi_2w[10:0]; fs <= F_MS; end
                    else begin
                        msrc <= !msrc; mw <= {mw[9:0], 1'b0}; mi <= s_lo;
                        if ({mw, 1'b0} >= {1'b0, m_cnt}) begin
                            if (sop) f_osres <= !msrc; else f_sres <= !msrc;
                            fs <= sop ? F_RDY : F_SEL;
                        end
                        else fs <= F_MS;
                    end
                end
            end
            // ready: the drawing takes it (take, in S_NEXT); then the next tile
            F_RDY: if (st == S_NEXT) begin
                if (ftx == 5'd19) begin
                    ftx <= 5'd0; fty <= fty + 4'd1;
                    fs <= (fty == 4'd14) ? F_IDLE : F_HDR;
                end else begin
                    ftx <= ftx + 5'd1; fs <= F_HDR;
                end
            end
            default: fs <= F_IDLE;
        endcase
        // the opaque order only saves the drawing time: when it waits for the tile, as far as the last whole pass came
        if (sop && st == S_NEXT && (fs == F_MS || fs == F_MRD || fs == F_MO)) begin
            f_osres <= msrc; op_uns <= 1'b1; fs <= F_RDY; ent_we <= 1'b0; ent2_we <= 1'b0;
        end
        // the next primitive's settings take over (the walker's in the attribute registers below)
        if (cp) begin
            ctl <= n_ctl; tex_addr <= n_tex_addr; depth <= n_depth; ofs_rgb <= n_ofs_rgb; fogf <= n_fogf;
            ez_zm <= ez_zn;
            ez_md <= (n_ctl[15:13] == 3'd4 || n_ctl[15:13] == 3'd6) && !n_zsat;
            zexp <= n_zexp; shu <= n_shu; shv <= n_shv; vlo_r <= n_vlo; vsp_r <= n_vspan;
            vlo_c <= {{4{n_vlo[11]}}, n_vlo, 8'd0};
            vhi_c <= {16'($signed({{4{n_vlo[11]}}, n_vlo}) + $signed({5'd0, n_vspan})), 8'd0};
            ulo_q <= n_ulo; usp_q <= n_uspan;
            ulo_c <= {{4{n_ulo[11]}}, n_ulo, 8'd0};
            uhi_c <= {16'($signed({{4{n_ulo[11]}}, n_ulo}) + $signed({5'd0, n_uspan})), 8'd0};
            xs <= s_xs; xe <= s_xe; ys <= s_ys; ye <= s_ye; empty <= s_empty; flat_argb <= s_flat;
            span <= s_span;
            // two pixels a step: textured from a translucent list, no gradients, offset colour, depth plane, perspective,
            // filter or 240p rules, one of lane 1's blends, u and v at most a texel a pixel
            c_pm <= n_pm;
            nx_ok <= 1'b0;
        end
        if (kflip) begin
            kb <= !kb; bk_ctl[!kb] <= n_ctl; bk_depth[!kb] <= n_depth; bk_ofs[!kb] <= n_ofs_rgb;
        end
        end
    end

    reg           n_du1, n_dv1;             // the next primitive's u and v step at most a texel a pixel
    wire          a_dx1 = a_ddx >= -26'sd65536 && a_ddx <= 26'sd65536;
    always_ff @(posedge clk) begin
        if (ld && ld_slot == 4'd0) n_du1 <= a_dx1;
        if (ld && ld_slot == 4'd1) n_dv1 <= a_dx1;
    end
    // (2026-12-29: or untextured, of one colour: Demolish Fist's heaviest pictures lie under two layers of the whole screen)
    wire          n_pm = n_ctl[60] && n_ctl[3:2] == 2'd0 && n_ctl[8:6] != 3'd0 && n_ctl[7:6] == {1'b0, !n_ctl[8]} &&
                         n_ctl[10:9] == 2'b01 && n_ctl[55:53] == 3'd0 && n_ctl[59:57] == 3'd0 && !n_ctl[61] && (!n_ctl[1] || (n_du1 && n_dv1)) &&
                         !(presort && (n_ctl[13] || !n_ctl[1]));  // (an untextured pair leaves out no hidden pixel behind it)

    // pixels of each bank on their way: in at the buffer before the texture unit, out as they leave stage 8
    wire          bi = fb_sb[SB-1];
    wire          bo = p8_v;
    always_ff @(posedge clk) begin
        bk_n[0] <= bk_n[0] + {6'd0, fb_push && !bi} - {6'd0, bo && !k8};
        bk_n[1] <= bk_n[1] + {6'd0, fb_push && bi} - {6'd0, bo && k8};
        if (rst) begin bk_n[0] <= 7'd0; bk_n[1] <= 7'd0; end
    end

    // The stages after the walker are empty when the texture unit, the perspective stages and the buffer before it
    // hold nothing and three more clocks (stages 7 to 9) have passed with them moving.
    always_ff @(posedge clk) begin
        if (st == S_WALK && fen && line_end && last_y) begin dr_pend <= 1'b1; dr_cnt <= 4'd0; end
        else if (dr_pend && !tex_busy && !q_any && fb_n == 2'd0) begin
            dr_cnt <= dr_cnt + 4'd1;
            if (dr_cnt == 4'd3) dr_pend <= 1'b0;
        end
        if (rst) dr_pend <= 1'b0;
    end

    // the attribute registers: first value, then a step per pixel and per line
    // (the next primitive's in s_*, unpacked while the last one is walked; they take over at cp)
    localparam logic [29:0] EZA = {3'd1, 3'd4, 3'd3, 3'd2, 3'd1, 3'd1, 3'd1, 3'd1, 3'd0, 3'd0};     // attribute 9..0's group
    (* keep *) wire [2*EZG-1:0] g_sel;      // 3 the line's end, 2 eight pixels, 1 four, 0 one or two
    wire signed [31:0] row_n [0:9], cur_1 [0:9], cur_4 [0:9], cur_8 [0:9];
    genvar gs;
    generate
        for (gs = 0; gs < EZG; gs = gs + 1) begin : g_gsel
            assign g_sel[2 * gs + 1] = g_le[gs] || g_s8[gs];
            assign g_sel[2 * gs]     = g_le[gs] || (!g_s8[gs] && g_s4[gs]);
        end
        for (gs = 0; gs < 10; gs = gs + 1) begin : g_sum
            assign row_n[gs] = row[gs] + ((LINE_STEP == 2) ? $signed({ddy[gs], 1'b0}) : $signed({ddy[gs][25], ddy[gs]}));
            assign cur_8[gs] = cur[gs] + $signed({ddx[gs], 3'd0});
            assign cur_4[gs] = cur[gs] + $signed({ddx[gs][25], ddx[gs], 2'd0});
            assign cur_1[gs] = cur[gs] + ((step2 && (gs <= 1 || (gs >= 6 && gs <= 8))) ? $signed({{2{ddx[gs][25]}}, ddx[gs], 1'b0})
                                                                                      : $signed({{3{ddx[gs][25]}}, ddx[gs]}));
        end
    endgenerate
    integer a;
    always_ff @(posedge clk) begin
        // synthesis translate_off
        if (!rst && st == S_WALK && (g_s8 != {EZG{skip8}} || (!skip8 && g_s4 != {EZG{skip4}}) || g_le != {EZG{line_end}}))
            $fatal(1, "aw2d_core: a group's skip or line end is not the walker's");
        // synthesis translate_on
        for (a = 0; a < 10; a = a + 1) begin
            if (ld && ld_slot == a) begin s_cur[a] <= a_start; s_ddx[a] <= a_ddx; s_ddy[a] <= a_ddy; end
            if (cp) begin
                cur[a] <= s_cur[a]; row[a] <= s_cur[a]; ddx[a] <= s_ddx[a]; ddy[a] <= s_ddy[a];
                if (a >= 6 && a <= 8) begin
                    ddx3[a] <= $signed({{3{s_ddx[a][25]}}, s_ddx[a]}) + $signed({{2{s_ddx[a][25]}}, s_ddx[a], 1'b0});
                    ddx7[a] <= $signed({s_ddx[a], 3'd0}) - $signed({{3{s_ddx[a][25]}}, s_ddx[a]});
                    ddx15[a] <= $signed({s_ddx[a][25], s_ddx[a], 4'd0}) - $signed({{5{s_ddx[a][25]}}, s_ddx[a]});
                    ddx31[a] <= $signed({s_ddx[a], 5'd0}) - $signed({{5{s_ddx[a][25]}}, s_ddx[a]});
                end
            end else if (st == S_WALK && fen) begin
                // Every sum made, and the skip and the line's end pick one (2026-12-28: they picked what was added, two levels
                // of logic in front of 32 bits of carry, cur's longest path).
                // (a primitive that takes two pixels a step has u, v and edges only)
                cur[a] <= g_sel[2 * EZA[3 * a +: 3] + 1] ? (g_sel[2 * EZA[3 * a +: 3]] ? row_n[a] : cur_8[a])
                                                         : (g_sel[2 * EZA[3 * a +: 3]] ? cur_4[a] : cur_1[a]);
                if (g_le[EZA[3 * a +: 3]]) row[a] <= row_n[a];
            end
        end
    end
endmodule

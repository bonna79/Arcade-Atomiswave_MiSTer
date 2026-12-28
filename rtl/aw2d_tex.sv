// aw2d_tex.sv: texture unit of the 2D tile renderer. One pixel a clock, point sampled or bilinear filtered, with
// the texture memory's delay hidden behind a queue of pixels.
//
// Texels come out of an 8 MB texture memory through a direct-mapped cache of 1024 lines of 32 bytes. The unit has
// two halves with a queue between them:
//   front  takes a pixel from the walker and wraps its coordinates (F0), works out the addresses of its four
//          texels, puts the pixel in the queue, and asks for each cache line the cache neither holds nor is waiting
//          for, one a clock (the walker waits when a pixel needs more than one);
//   back   takes pixels out of the queue in order, reads the cache, and hands the colour on. It keeps each of the
//          pixel's texels as soon as its line is there and waits for the others, asking for a line itself if nobody
//          has (a line that was pushed out again). Two texels whose lines share a cache place push each other out:
//          each is kept while its line is there, so the pixel does not wait for both at once.
// So the walker keeps going while lines are on their way, several at a time: the memory answers requests in the
// order they were made.
//
// Bilinear filtering takes the four texels around the sample point, (u0, v0), (u1, v0), (u0, v1), (u1, v1), and
// weighs them by the fractions of u and v (8 bits each). The walker's coordinates are already half a texel back
// (the list builder does that), so u0 is the integer part and the fraction is the weight of u1. A pixel that is
// point sampled, or whose fraction is zero, uses texel 0 alone (u1 = u0), so the other three cost nothing.
// The cache is four lanes, each holding 16 bits of every 64-bit word. In a twiddled texture the four texels of a
// footprint always lie in different lanes, or share a lane's word, so they are read in one clock. In a texture in
// scan order, texels one line apart need one lane at two words: such a pixel takes a clock more.
//
// A VQ texture's codebook (256 entries of four texels, 2 KB) is not cached by lines: the last sixteen codebooks used
// are kept whole in their own memory, again in four lanes, one for each texel of an entry. The core says which
// codebook the primitive about to be drawn needs (cb_need) and waits for cb_ready; it can also name the next
// primitive's (cb_hint), which is then loaded meanwhile.
//
// Formats: ARGB1555, RGB565, ARGB4444, 4- and 8-bit palette indices, each plain or VQ compressed; twiddled or in
// scan order. Not here: mip levels (the base level only), stride textures, YUV and bump maps.
//
// The primitive's texture settings (c_*) must not change while one of its pixels is inside (busy).
//
// Back stages (a register at the end of each):
//   B1 the pixel out of the queue      B2 cache read, hit test; the texels, or for VQ the codes
//   B3 codebook read                   B4 the texels; palette addresses
//   B5 palette read                    B6 expand to ARGB8888
//   B7 filter across u                 B8 filter across v
module aw2d_tex #(
    parameter SBW = 42,             // bits carried beside every pixel
    parameter QB  = 6               // the queue holds 2 ** QB pixels
) (
    input             clk,
    input             rst,
    input             flush,        // one clock, while idle: forget every cached line and codebook
    // front
    output            i_ready,      // the walker advances
    input             i_valid,      // a pixel enters (taken when i_ready)
    input             i_tex,        // it is textured
    input      [23:0] i_u,          // texel coordinates, signed, 8 fraction bits
    input      [23:0] i_v,
    input   [SBW-1:0] i_sb,
    input             i_pair,       // two pixels: the second one's texel is i_du, i_dv (-1, 0, 1) texels on. Only for a
    input       [1:0] i_du,         // primitive without filtering and without c_fill
    input       [1:0] i_dv,
    // the primitive's texture
    input      [20:0] c_addr,       // texture address in units of 8 bytes
    input       [2:0] c_fmt,        // 0 ARGB1555, 1 RGB565, 2 ARGB4444, 5 palette 4 bits, 6 palette 8 bits
    input             c_vq,
    input             c_vqmip,      // VQ and mipmapped: the largest level's codes follow the smaller levels'
    input             c_twid,
    input       [2:0] c_su,         // width  = 8 << c_su
    input       [2:0] c_sv,         // height = 8 << c_sv
    input             c_clampu,
    input             c_clampv,
    input             c_flipu,
    input             c_flipv,
    input       [5:0] c_palsel,
    input             c_bilu,       // filtering across u
    input             c_bilv,       // filtering across v
    input             c_fill,       // a texel with alpha 0 takes the colour of its partner across v
    // What the back reads, in two banks: {fill, VQ, palette select, format}. A pixel's bank is the side band's top
    // bit; the settings above are the front's (the pixel being taken in).
    input      [10:0] k_cfg0,
    input      [10:0] k_cfg1,
    // codebooks
    input             cb_need,      // the primitive at c_addr is VQ and about to be drawn (held until cb_ready)
    output            cb_ready,     // its codebook is loaded
    input             cb_hint,      // the next primitive is VQ: load its codebook meanwhile
    input      [20:0] cb_hint_addr,
    input             kb,           // the bank of the primitive being drawn (its codebook's slot is kept by bank)
    output            cb_nrdy,      // the codebook at cb_naddr is loaded (its lookup, the hint's, is there)
    input      [20:0] cb_naddr,
    input             cb_ntake,     // the next primitive takes the other bank over now, with that codebook
    input             cb_look,      // look c_addr up (the settle's clocks), else cb_hint_addr with cb_hint
    // back
    input             hold,         // the back holds its pixel (the core's tile buffer: a write to its place is owed)
                                    // (the last pixel out of the unit moves on in every clock without hold)
    output            o_valid,
    output reg [31:0] o_argb,       // white for a pixel without texture
    output reg [31:0] o_argb1,      // a pair's second pixel's
    output  [SBW-1:0] o_sb,
    output            o_nvalid,     // the pixel that comes out next (B7's), and its side band
    output  [SBW-1:0] o_nsb,
    output            busy,         // a pixel is inside
    output            f_busy,       // a pixel is in the front (F0), before the queue
    output            fetching,     // a line or a codebook is on its way
    input       [1:0] pal_ctrl,     // palette entry format: 0 ARGB1555, 1 RGB565, 2 ARGB4444, 3 ARGB8888
    input             pal_we,
    input       [9:0] pal_waddr,
    input      [31:0] pal_wdata,
    output            tx_req,       // read tx_beats words of 64 bits from word tx_addr: held until tx_ack. Requests
    output     [19:0] tx_addr,      // may overlap.
    output      [8:0] tx_beats,     // 4 (a cache line) or 256 (a codebook)
    input             tx_ack,
    input             tx_valid,     // the words, in the order of the requests
    input      [63:0] tx_data
);
    genvar gj;


    // ---------------------------------------------------------------- address
    function automatic [9:0] wrap(input [15:0] c, input [2:0] s, input clamp, input flip);
        reg [10:0] size;
        reg [9:0]  mask, t;
        begin
            size = 11'd8 << s;
            mask = size[9:0] - 10'd1;
            if (clamp) begin
                if (c[15])                        t = 10'd0;
                else if (c[14:0] >= {4'd0, size}) t = mask;
                else                              t = c[9:0];
            end else begin
                t = c[9:0] & mask;
                if (flip && c[s + 3]) t = ~c[9:0] & mask;
            end
            wrap = t;
        end
    endfunction

    // Twiddled index: the bits of u and v interleaved (v in the even places) up to the smaller size; the larger
    // coordinate's remaining bits follow above. A VQ code's index is the twiddled index of its texels / 4.
    function automatic [19:0] twiddle(input [9:0] u, input [9:0] v, input [3:0] nu, input [3:0] nv);
        reg [19:0] r;
        reg [3:0]  m;
        integer k;
        begin
            r = 20'd0;
            m = (nu < nv) ? nu : nv;
            for (k = 0; k < 10; k = k + 1) begin
                if (k < m) begin
                    r[2 * k]     = v[k];
                    r[2 * k + 1] = u[k];
                end else if (k < nu) r[m + k] = u[k];
                else if (k < nv)     r[m + k] = v[k];
            end
            twiddle = r;
        end
    endfunction

    // F0: the walker's pixel, its four texels' coordinates wrapped
    wire  [7:0] fu_w = c_bilu ? i_u[7:0] : 8'd0;
    wire  [7:0] fv_w = c_bilv ? i_v[7:0] : 8'd0;
    wire [15:0] iu0  = i_u[23:8];
    wire [15:0] iv0  = i_v[23:8];
    // (a pair: texel 1's place is the second pixel's; not further than the filter's, so never two entries of the
    // codebook in one lane)
    wire [15:0] iu1  = iu0 + (i_pair ? {{14{i_du[1]}}, i_du} : {15'd0, fu_w != 8'd0});
    wire [15:0] iv1  = iv0 + (i_pair ? {{14{i_dv[1]}}, i_dv} : {15'd0, fv_w != 8'd0});
    wire  [9:0] tu0_w = wrap(iu0, c_su, c_clampu, c_flipu);
    wire  [9:0] tu1_w = wrap(iu1, c_su, c_clampu, c_flipu);
    wire  [9:0] tv0_w = wrap(iv0, c_sv, c_clampv, c_flipv);
    wire  [9:0] tv1_w = wrap(iv1, c_sv, c_clampv, c_flipv);
    reg         f0_v, f0_tex;
    reg   [7:0] fu, fv;
    reg   [9:0] tu0, tu1, tv0, tv1;
    reg   [9:0] tu01, tu10;         // texel 1's and texel 2's u: u1 and u0, but in a pair u0 and u1: texels 0 and 1 are
                                    // the first pixel's, 2 and 3 (the filter's row 1) the second's
    reg [SBW-1:0] f0_sb;
    always_ff @(posedge clk) begin
        if (i_ready) begin
            f0_tex <= i_tex; f0_sb <= i_sb; fu <= fu_w; fv <= fv_w;
            tu0 <= tu0_w;
            tu1 <= tu1_w;
            tu01 <= i_pair ? tu0_w : tu1_w;
            tu10 <= i_pair ? tu1_w : tu0_w;
            tv0 <= tv0_w;
            tv1 <= tv1_w;
        end
        if (rst) f0_v <= 1'b0;
        else if (i_ready) f0_v <= i_valid;
    end
    // F1: the addresses
    wire  [3:0] nu   = {1'b0, c_su} + 4'd3;
    wire  [3:0] nv   = {1'b0, c_sv} + 4'd3;
    wire        pal4 = c_fmt == 3'd5;
    wire        pal8 = c_fmt == 3'd6;
    wire [22:0] base = {c_addr[19:0], 3'd0};
    // a VQ texture's codes: after its codebook (2 KB), and in a mipmapped one after the smaller levels' (1x1, 2x2, 4x4
    // ... texels; MAME's offsets in bytes); a constant for the primitive
    reg  [16:0] vq_lv;
    always @(*) begin
        case (c_su)
            3'd0: vq_lv = 17'h00006; 3'd1: vq_lv = 17'h00016; 3'd2: vq_lv = 17'h00056; 3'd3: vq_lv = 17'h00156;
            3'd4: vq_lv = 17'h00556; 3'd5: vq_lv = 17'h01556; 3'd6: vq_lv = 17'h05556; default: vq_lv = 17'h15556;
        endcase
        if (!c_vqmip) vq_lv = 17'd0;
    end
    wire [22:0] vq_ofs = 23'd2048 + {6'd0, vq_lv};
    // texel j = (u0 or u1 by bit 0, v0 or v1 by bit 1): byte address of the texel or of its VQ code, nibble, place
    // in the VQ entry
    wire [22:0] a0   [0:3];
    wire  [3:0] nib0;
    wire  [7:0] quad0;
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_addr
        wire  [9:0] u   = gj == 0 ? tu0 : gj == 1 ? tu01 : gj == 2 ? tu10 : tu1;
        wire  [9:0] v   = (gj & 2) ? tv1 : tv0;
        wire [19:0] itw = twiddle(u, v, nu, nv);
        wire [19:0] ilin = ({10'd0, v} << nu) | {10'd0, u};
        wire [19:0] ix  = c_twid ? itw : ilin;
        wire [22:0] off = c_vq ? vq_ofs + {5'd0, itw[19:2]} :
                          pal4 ? {4'd0, ix[19:1]} :
                          pal8 ? {3'd0, ix} : {2'd0, ix, 1'b0};
        assign a0[gj] = base + off;
        assign nib0[gj] = ix[0];
        assign quad0[2 * gj +: 2] = {u[0], v[0]};
    end endgenerate

    // ---------------------------------------------------------------- the cache's tags and the fetches
    // A tag entry is {valid, pending, tag[7:0]}: pending from the moment the line is asked for until its last beat.
    // Eight copies, four for the front and four for the back (one per texel), written together.
    reg         clr;                // sweeping the tags
    reg   [9:0] clr_i;

    // what was asked for, oldest first, {codebook, word address}: [rq_rp, rq_tp) is requested from the memory,
    // [rq_tp, rq_wp) not yet
    reg  [20:0] rq [0:7];
    reg   [3:0] rq_wp, rq_tp, rq_rp;
    reg   [7:0] beat;
    wire        rq_full    = rq_wp - rq_rp == 4'd8;
    wire [20:0] fl         = rq[rq_rp[2:0]];    // what is arriving now
    wire        fl_cb      = fl[20];
    wire [17:0] fl_line    = fl[19:2];
    wire        fill_first = tx_valid && !fl_cb && beat[1:0] == 2'd0;
    wire        fill_done  = tx_valid && !fl_cb && beat[1:0] == 2'd3;
    wire        cb_last    = tx_valid && fl_cb && beat == 8'd255;
    wire        can_alloc  = !rq_full && !fill_first && !fill_done && !clr;
    // The request to the memory is a register, made from the queue's next state (2026-12-20: rq_wp and rq_tp headed
    // the system clock's longest paths, through the DDR3 arbiter's grant to the bus): the same value in the same
    // clock as rq_tp != rq_wp. The address stays the queue's head (a mux from rq_tp into the arbiter's address mux
    // only); a registered copy chosen after the acknowledge did not fit the device (1dfb5ec) or put the arbiter's
    // late acknowledge in front of its mux (925bb54).
    reg         tx_req_q;
    reg   [3:0] rq_tp1;             // rq_tp + 1, kept
    assign      tx_req     = tx_req_q;
    assign      tx_addr    = rq[rq_tp[2:0]][19:0];
    assign      tx_beats   = rq[rq_tp[2:0]][20] ? 9'd256 : 9'd4;
    assign      fetching   = rq_wp != rq_rp;

    wire        d_req;              // the back asks for a line
    wire [17:0] d_line;
    wire        f_miss;             // the front asks for a line
    wire  [3:0] f_m;                // which of its four
    wire [17:0] f_line;
    wire        cb_start;           // a codebook is to be loaded
    wire [20:0] w_addr;
    wire        d_grant  = d_req && can_alloc;
    // One request a clock: the back's line first, then the front's, then a codebook (from the NAOMI core). The codebook
    // comes last so that its lookup (sixteen tag compares) is not on the path of the line requests or of the walker's
    // i_ready.
    wire        f_grant  = f_miss && can_alloc && !d_req;
    wire        alloc    = d_grant || f_grant;
    wire        cb_grant = cb_start && !rq_full && !alloc;
    wire [17:0] al       = d_req ? d_line : f_line;
    wire        rq_push  = alloc || cb_grant;
    // (alloc once more, from the front's four lines straight: one level of logic, where f_miss and alloc are three)
    (* keep *) wire rq_line = can_alloc && (d_req || f_m[0] || f_m[1] || f_m[2] || f_m[3]);
    wire [20:0] rq_new   = rq_line ? {1'b0, al, 2'b00} : {1'b1, w_addr[19:0]};
    wire  [3:0] rq_wp_n  = rq_push ? rq_wp + 4'd1 : rq_wp;
    wire        rq_pop   = tx_req_q && tx_ack;
    wire  [3:0] rq_tp_n  = rq_pop ? rq_tp1 : rq_tp;
    // whether the queue has an entry to ask for next, made both ways and chosen by tx_ack last (the acknowledge comes
    // late, out of the DDR3 arbiter's grant)
    wire        rq_ne0   = rq_tp != rq_wp_n;
    wire        rq_ne1   = rq_tp1 != rq_wp_n;

    // A line's first beat marks its place in the cache as pending for it again, and its last beat as valid. A line
    // asked for and then pushed out by a later request for the same place still arrives: between its last beat and
    // the later line's first beat the place holds it whole, and whoever waits for it reads it in that time.
    wire        tw      = clr || fill_first || fill_done || alloc;
    wire  [9:0] tw_addr = clr ? clr_i : (fill_first || fill_done) ? fl_line[9:0] : al[9:0];
    wire  [9:0] tw_data = clr ? 10'd0 : fill_done ? {2'b10, fl_line[17:10]} : fill_first ? {2'b01, fl_line[17:10]}
                                                                             : {2'b01, al[17:10]};

    always_ff @(posedge clk) begin
        if (rst) begin
            clr <= 1'b1; clr_i <= 10'd0; rq_wp <= 4'd0; rq_tp <= 4'd0; rq_rp <= 4'd0; beat <= 8'd0;
            tx_req_q <= 1'b0; rq_tp1 <= 4'd1;
        end else begin
            tx_req_q  <= rq_pop ? rq_ne1 : rq_ne0;
            rq_tp1    <= rq_tp_n + 4'd1;
            if (flush) begin clr <= 1'b1; clr_i <= 10'd0; end
            else if (clr) begin
                clr_i <= clr_i + 10'd1;
                if (clr_i == 10'd1023) clr <= 1'b0;
            end
            // the next free place takes the word whether it is asked for or not (rq_wp then says so): the asking, the
            // front's tag and line compares, is not on every bit's enable (2026-12-28)
            if (!rq_full) rq[rq_wp[2:0]] <= rq_new;
            rq_wp <= rq_wp_n;
            rq_tp <= rq_tp_n;
            if (tx_valid) begin
                beat <= beat + 8'd1;
                if (fill_done || cb_last) begin beat <= 8'd0; rq_rp <= rq_rp + 4'd1; end
            end
        end
    end

    // ---------------------------------------------------------------- codebooks
    // Sixteen whole codebooks, the one loaded longest ago replaced first (never one that a bank's primitive uses).
    reg  [20:0] cb_tag [0:15];
    reg  [15:0] cb_ok;
    reg         cb_loading;
    reg   [3:0] cb_next, cb_ld;
    reg   [3:0] cb_cur [0:1];       // by bank: the slot of its primitive's codebook
    // The lookup in two registered steps (2026-12-20: the sixteen compares were on the system clock's longest paths,
    // from cb_need_q to the request queue and to the walker's start): the address asked for (c_addr while cb_look,
    // else the hint's) is kept in ck_a, compared with the tags in the next clock, and the answer (w_hit_q, for ck_q)
    // used in the one after. The answer is for the tags as they are then: a codebook whose last beat is arriving
    // counts as there, and the slot a load about to be granted takes does not. The core asks from the settle's first
    // clock, so cb_ready comes in the same clock as before; a load's grant comes a clock or two later than it did.
    reg  [20:0] ck_a, ck_q;
    reg         ck_v, ck_v_q, ck_c, ck_c_q;     // ck_a holds an address; from c_addr
    reg         w_hit_q;
    reg   [3:0] w_slot_q;
    reg         w_hit;
    reg   [3:0] w_slot;
    assign      w_addr   = ck_q;
    assign      cb_ready = cb_need && ck_c_q && w_hit_q;
    assign      cb_start = ck_v_q && !w_hit_q && !cb_loading && !clr && !cur_nw;
    // (cb_naddr is steady from the clock before the core uses cb_nrdy, so it is compared a step ahead)
    reg         nm_q;               // ck_q came from the hint and is cb_naddr
    assign      cb_nrdy  = nm_q && w_hit_q;
    // the slot replaced: neither bank's (their pixels may still be on their way)
    wire  [3:0] cb_nx1   = cb_next + 4'd1, cb_nx2 = cb_next + 4'd2;
    // (registered: a shorter way to the grant. It is a clock late, so no load starts in the clock after a bank took a slot, cur_nw; after a grant cb_loading
    // holds the next one off far longer)
    reg   [3:0] victim;
    reg         cur_nw;
    // each tag its own write enable, spelt out: from cb_tag[victim] <= w_addr Quartus made one enable for all 16 and a
    // hold mux in front of every bit (500 LUTs)
    (* keep, direct_enable *) wire [15:0] cb_we;
    genvar gt;
    generate for (gt = 0; gt < 16; gt = gt + 1) begin : g_cbt
        assign cb_we[gt] = cb_grant && !rst && !flush && victim == gt[3:0];
        always_ff @(posedge clk) if (cb_we[gt]) cb_tag[gt] <= w_addr;
    end endgenerate
    always_comb begin
        w_hit  = 1'b0;
        w_slot = cb_ld;
        for (int i = 0; i < 16; i = i + 1)
            if (((cb_ok[i] && !(cb_start && i[3:0] == victim)) || (cb_last && i[3:0] == cb_ld)) && cb_tag[i] == ck_a) begin w_hit = 1'b1; w_slot = i[3:0]; end
    end
    always_ff @(posedge clk) begin
        ck_a      <= cb_look ? c_addr : cb_hint_addr;
        ck_v    <= cb_look || cb_hint;
        ck_c    <= cb_look;
        ck_q    <= ck_a;
        nm_q    <= ck_v && !ck_c && ck_a == cb_naddr;
        cur_nw  <= cb_ready || cb_ntake;
        victim  <= (cb_next != cb_cur[0] && cb_next != cb_cur[1]) ? cb_next :
                   (cb_nx1  != cb_cur[0] && cb_nx1  != cb_cur[1]) ? cb_nx1 : cb_nx2;
        ck_v_q  <= ck_v;
        ck_c_q  <= ck_c;
        w_hit_q <= w_hit;
        w_slot_q <= w_slot;
        if (rst || flush) begin
            cb_ok <= 16'd0; cb_loading <= 1'b0; cb_next <= 4'd0; cb_cur[0] <= 4'd0; cb_cur[1] <= 4'd0;
            victim <= 4'd1; cur_nw <= 1'b0;
            ck_v <= 1'b0; ck_v_q <= 1'b0; ck_c <= 1'b0; ck_c_q <= 1'b0; w_hit_q <= 1'b0;
        end else begin
            if (cb_grant) begin
                cb_ok[victim] <= 1'b0; cb_ld <= victim; cb_loading <= 1'b1;
                cb_next <= victim + 4'd1;
            end
            if (cb_last) begin cb_ok[cb_ld] <= 1'b1; cb_loading <= 1'b0; end
            if (cb_ready) cb_cur[kb] <= w_slot_q;
            if (cb_ntake) cb_cur[!kb] <= w_slot_q;
        end
    end

    // ---------------------------------------------------------------- front and the queue
    // a queue entry: {textured, fu, fv, quad[3:0], nib[3:0], address[3:0], side band}
    localparam QW = SBW + 121;
    reg  [QW-1:0] q [0:(1 << QB) - 1];
    reg    [QB:0] q_wp, q_rp;
    wire   [QB:0] q_n     = q_wp - q_rp;
    wire          q_full  = q_n >= (1 << QB) - 2;
    wire          q_empty = q_n == 0;
    reg           f_v;              // f_a holds a textured pixel's addresses
    reg    [22:0] f_a [0:3];
    reg     [3:0] f_done;           // its lines asked for already
    reg           last_v;           // the line the front asked for last: its tag may not be written yet
    reg    [17:0] last_line;
    wire    [9:0] ftq [0:3];
    wire    [3:0] f_have, f_dup;
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_ftag
        reg [9:0] mem [0:1023];
        reg [9:0] q;
        always_ff @(posedge clk) begin
            if (tw) mem[tw_addr] <= tw_data;
            if (i_ready) q <= mem[a0[gj][14:5]];
        end
        assign ftq[gj] = q;
        assign f_have[gj] = (ftq[gj][7:0] == f_a[gj][22:15] && (ftq[gj][9] || ftq[gj][8])) ||
                            (last_v && last_line == f_a[gj][22:5]);
    end endgenerate
    assign f_dup[0] = 1'b0;
    assign f_dup[1] = f_a[1][22:5] == f_a[0][22:5];
    assign f_dup[2] = f_a[2][22:5] == f_a[0][22:5] || f_a[2][22:5] == f_a[1][22:5];
    assign f_dup[3] = f_a[3][22:5] == f_a[0][22:5] || f_a[3][22:5] == f_a[1][22:5] || f_a[3][22:5] == f_a[2][22:5];
    assign        f_m     = {4{f_v}} & ~f_have & ~f_dup & ~f_done;      // lines still to ask for
    wire    [3:0] f_first = f_m & (~f_m + 4'd1);
    // (the first of them as a number: a level of logic for it and one for the choice)
    (* keep *) wire [1:0] f_fs = {!f_m[0] && !f_m[1], !f_m[0] && (f_m[1] || !f_m[2])};
    assign        f_line  = f_a[f_fs][22:5];
    assign        f_miss  = f_m != 4'd0;
    assign        i_ready = !q_full && !clr && (!f_miss || (f_grant && (f_m & ~f_first) == 4'd0));

    always_ff @(posedge clk) begin
        if (i_ready) begin
            f_v <= f0_v && f0_tex;
            for (int i = 0; i < 4; i = i + 1) f_a[i] <= a0[i];
            if (f0_v) q[q_wp[QB-1:0]] <= {f0_tex, fu, fv, quad0, nib0, a0[3], a0[2], a0[1], a0[0], f0_sb};
        end
        if (rst) begin q_wp <= '0; f_v <= 1'b0; last_v <= 1'b0; f_done <= 4'd0; end
        else begin
            if (i_ready && f0_v) q_wp <= q_wp + 1'b1;
            if (i_ready) f_done <= 4'd0;
            else if (f_grant) f_done <= f_done | f_first;
            if (f_grant) begin last_v <= 1'b1; last_line <= f_line; end
            if (d_grant || flush) last_v <= 1'b0;
        end
    end

    // ---------------------------------------------------------------- back
    reg  [QW-1:0] q1;
    reg         v1, v2, v3, v4, v5, v6, v7, v8;
    reg         t2, t3, t4, t5;                     // textured
    reg   [3:0] got;                                // B2: texels kept
    reg  [15:0] gv [0:3];                           // and their lane words
    reg  [11:0] laq [0:3];                          // the lane addresses read at the last edge
    reg  [22:0] a2 [0:3];
    reg   [3:0] nib2, nib3, nib4;
    reg   [7:0] quad2, quad3, quad4;
    reg   [7:0] fu2, fu3, fu4, fu5, fu6, fv2, fv3, fv4, fv5, fv6, fv7;
    reg   [8:0] fvc7;                               // 256 - fv7
    reg  [15:0] d3 [0:3], d4 [0:3], d5 [0:3];      // texels or palette indices
    reg  [11:0] cba [0:3];                          // the codebook lanes' addresses
    reg  [31:0] c6 [0:3];
    reg  [15:0] h0 [0:3], h1 [0:3];                 // per channel, filtered across u: row 0, row 1
    // 2026-12-26: a pixel that waits for a line holds B2 and the stages before it only; those after go on and empty
    // (before, the hit test's answer was the enable of every register from B2 to the tile buffer, 2,500 of them, and
    // the system clock's longest path). They stop for hold alone, a register.
    // The side band from B2 to B7 in block RAM, not in registers (2026-12-17, room: about 490 registers): a ring of
    // eight, a pixel written as it enters B2 and read as it enters B7
    (* ramstyle = "M10K, no_rw_check" *) reg [SBW-1:0] sbm [0:7];
    reg  [SBW-1:0] sbq, sb8;
    reg      [2:0] sb_wp = 3'd0, sb_rp = 3'd0;
    // the back's settings for the pixel in B2, B4 and B5, chosen by the side band's bank bit (sb[SBW-1]) as it enters
    // B2 and carried in registers (2026-12-20: chosen in each stage by a kept bank bit before, the core's bk_ctl was
    // on the system clock's longest paths into c6; a bank's settings do not change while a pixel of it is between the
    // buffer before the texture unit and stage 9)
    reg     [10:0] kc2, kc3, kc4, kc5;
    reg            kbk2;                            // B2's pixel's bank
    always_ff @(posedge clk) begin
        if (ben) sbm[sb_wp] <= q1[SBW-1:0];
        if (!hold) sbq <= sbm[sb_rp];
        if (ben && v1) sb_wp <= sb_wp + 3'd1;
        if (!hold && v6) sb_rp <= sb_rp + 3'd1;
        if (rst) begin sb_wp <= 3'd0; sb_rp <= 3'd0; end
    end
    wire [22:0] a1 [0:3];
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_a1
        assign a1[gj] = q1[SBW + 23 * gj +: 23];
    end endgenerate

    // the back's settings, by the bank of the pixel in B2, B4 and B5
    wire        ispal2 = kc2[2:0] == 3'd5 || kc2[2:0] == 3'd6;
    wire        pal4_4 = kc4[2:0] == 3'd5;
    wire        ispal5 = kc5[2:0] == 3'd5 || kc5[2:0] == 3'd6;

    // the tags of the four texels' lines, and the hit test: a texel is there when its line is and its lane was read
    // at its word
    wire  [9:0] ta [0:3];
    wire  [3:0] a_hit, a_pnd, avail;
    wire  [3:0] have   = got | avail;
    wire        a_miss = v2 && t2 && have != 4'hf;
    wire        ben    = !a_miss && !clr && !hold;     // B1 and B2 take the next pixel
    reg   [1:0] d_hold;             // a request just granted: its tag is not readable yet
    wire  [3:0] dm     = {4{v2 && t2}} & ~got & ~a_hit & ~a_pnd;
    assign      d_req  = d_hold == 2'd0 && !clr && dm != 4'd0;
    assign      d_line = dm[0] ? a2[0][22:5] : dm[1] ? a2[1][22:5] : dm[2] ? a2[2][22:5] : a2[3][22:5];
    assign      o_nvalid = v7;
    assign      o_nsb  = sbq;
    assign      o_valid = v8;
    assign      o_sb   = sb8;
    assign      f_busy = f0_v;
    assign      busy   = f0_v || !q_empty || v1 || v2 || v3 || v4 || v5 || v6 || v7 || v8;

    // What is read: the pixel coming into B2, or while B2 waits, the one in B2. A lane is read at the word of the
    // first texel that still needs it.
    // Both pixels' lane addresses are made side by side (the one coming in, every texel; the one in B2, the texels it
    // still needs) and the stall (src2) picks between them at the lanes' address: it no longer comes before the
    // texel-to-lane choice (the system clock's tightest path ran ben -> src2 -> that choice -> the lanes' address)
    wire        src2 = !ben;
    reg  [11:0] la [0:3];           // lane addresses
    reg  [11:0] la1 [0:3], la2 [0:3];
    reg  [22:0] as_ [0:3];
    always_comb begin
        for (int i = 0; i < 4; i = i + 1) as_[i] = src2 ? a2[i] : a1[i];
        for (int i = 0; i < 4; i = i + 1) begin
            la1[i] = a1[0][14:3];
            la2[i] = a2[0][14:3];
            for (int j = 3; j >= 0; j = j - 1) begin
                if (a1[j][2:1] == i[1:0]) la1[i] = a1[j][14:3];
                if (!have[j] && a2[j][2:1] == i[1:0]) la2[i] = a2[j][14:3];
            end
            la[i] = src2 ? la2[i] : la1[i];
        end
    end

    wire [63:0] lq;                 // the four lanes, read
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_lane
        reg [15:0] mem [0:4095];
        reg [15:0] q;
        always_ff @(posedge clk) begin
            if (tx_valid && !fl_cb) mem[{fl_line[9:0], beat[1:0]}] <= tx_data[16 * gj +: 16];
            q <= mem[la[gj]];
            laq[gj] <= la[gj];
        end
        assign lq[16 * gj +: 16] = q;
    end endgenerate
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_btag
        reg [9:0] mem [0:1023];
        reg [9:0] q;
        always_ff @(posedge clk) begin
            if (tw) mem[tw_addr] <= tw_data;
            q <= mem[as_[gj][14:5]];
        end
        assign ta[gj]    = q;
        assign a_hit[gj] = q[9] && q[7:0] == a2[gj][22:15];
        assign a_pnd[gj] = q[8] && q[7:0] == a2[gj][22:15];
        assign avail[gj] = a_hit[gj] && laq[a2[gj][2:1]] == a2[gj][14:3];
    end endgenerate

    // the texels (or VQ codes): kept, or out of their lanes now
    wire [15:0] wl [0:3];
    wire [15:0] wa [0:3];
    wire  [7:0] ba [0:3];
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_tx
        assign wl[gj] = lq[{a2[gj][2:1], 4'd0} +: 16];
        assign wa[gj] = got[gj] ? gv[gj] : wl[gj];
        assign ba[gj] = a2[gj][0] ? wa[gj][15:8] : wa[gj][7:0];
    end endgenerate
    // for the bench: pixels that took more than a clock in B2 with all their lines there (lanes shared at two words)
    wire        clash = v2 && t2 && a_hit == 4'hf && avail != 4'hf && got == 4'd0;

    // codebooks in four lanes: lane m holds texel m of every entry; it is read for the first texel in that place
    reg   [7:0] cbc [0:3];
    always_comb begin
        for (int i = 0; i < 4; i = i + 1) begin
            cbc[i] = ba[0];
            for (int j = 3; j >= 0; j = j - 1)
                if (quad2[2 * j +: 2] == i[1:0]) cbc[i] = ba[j];
        end
    end
    wire [63:0] cq;
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_cb
        reg [15:0] mem [0:4095];
        reg [15:0] q;
        always_ff @(posedge clk) begin
            if (tx_valid && fl_cb) mem[{cb_ld, beat}] <= tx_data[16 * gj +: 16];
            if (!hold) q <= mem[cba[gj]];
        end
        assign cq[16 * gj +: 16] = q;
    end endgenerate

    function automatic [31:0] expand(input [15:0] t, input [1:0] f);
        begin
            case (f)
                2'd0:    expand = {{8{t[15]}}, t[14:10], t[14:12], t[9:5], t[9:7], t[4:0], t[4:2]};
                2'd1:    expand = {8'hff, t[15:11], t[15:13], t[10:5], t[10:9], t[4:0], t[4:2]};
                default: expand = {t[15:12], t[15:12], t[11:8], t[11:8], t[7:4], t[7:4], t[3:0], t[3:0]};
            endcase
        end
    endfunction

    // the palette, four copies; the address is made in B4 so that the entry is there in B6
    wire [15:0] t4d [0:3];
    wire [31:0] pq_x [0:3];
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_pal
        assign t4d[gj] = kc4[9] ? cq[{quad4[2 * gj +: 2], 4'd0} +: 16] : d4[gj];
        wire  [3:0] t4n = nib4[gj] ? t4d[gj][7:4] : t4d[gj][3:0];
        wire  [9:0] ra  = pal4_4 ? {kc4[8:3], t4n} : {kc4[8:7], t4d[gj][7:0]};
        reg  [31:0] mem [0:1023];
        reg  [31:0] q;
        always_ff @(posedge clk) begin
            if (pal_we) mem[pal_waddr] <= pal_wdata;
            if (!hold) q <= mem[ra];
        end
        assign pq_x[gj] = pal_ctrl == 2'd3 ? q : expand(q[15:0], pal_ctrl);
    end endgenerate

    // the texels expanded (B5); with c_fill a texel with alpha 0 takes the colour of its partner across v (0 and 2,
    // 1 and 3) unless that one is transparent too
    wire [31:0] c5e [0:3];
    wire [31:0] c5f [0:3];
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_exp
        assign c5e[gj] = !t5 ? 32'hffffffff : ispal5 ? pq_x[gj] : expand(d5[gj], kc5[1:0]);
    end endgenerate
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_fill
        wire [31:0] mate = c5e[gj ^ 2];
        assign c5f[gj] = (kc5[10] && c5e[gj][31:24] == 8'd0 && mate[31:24] != 8'd0) ? {8'd0, mate[23:0]} : c5e[gj];
    end endgenerate

    // the filter: per channel, row 0 and row 1 across u, then across v, rounded once
    //   h = c(u0) * (256 - fu) + c(u1) * fu,   out = (h0 * (256 - fv) + h1 * fv + 32768) >> 16
    // (across v as the two products summed, no subtraction in front of the multiplier: one DSP block's sum of two, the
    // registers h0, h1, fv7 and fvc7 straight into it; the same value as h0 * 256 + (h1 - h0) * fv to the bit)
    wire [15:0] h0n [0:3], h1n [0:3];
    wire  [7:0] outn [0:3];
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_filt
        wire  [7:0] ca = c6[0][8 * gj +: 8], cb = c6[1][8 * gj +: 8], cc = c6[2][8 * gj +: 8], cd = c6[3][8 * gj +: 8];
        wire signed [8:0]  dab = $signed({1'b0, cb}) - $signed({1'b0, ca});
        wire signed [8:0]  dcd = $signed({1'b0, cd}) - $signed({1'b0, cc});
        wire signed [18:0] p0  = $signed({3'b0, ca, 8'd0}) + dab * $signed({1'b0, fu6});
        wire signed [18:0] p1  = $signed({3'b0, cc, 8'd0}) + dcd * $signed({1'b0, fu6});
        assign h0n[gj] = p0[15:0];
        assign h1n[gj] = p1[15:0];
        wire [24:0] s = 25'(h0[gj]) * 25'(fvc7) + 25'(h1[gj]) * 25'(fv7) + 25'd32768;
        assign outn[gj] = s[23:16];
    end endgenerate

    always_ff @(posedge clk) begin
        if (rst) begin
            q_rp <= '0; v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; v5 <= 1'b0; v6 <= 1'b0; v7 <= 1'b0; v8 <= 1'b0;
            d_hold <= 2'd0; got <= 4'd0;
        end else begin
            if (d_grant) d_hold <= 2'd2;
            else if (d_hold != 2'd0) d_hold <= d_hold - 2'd1;
            // B2 keeps what it can of a pixel that waits
            if (!ben && v2 && t2)
                for (int i = 0; i < 4; i = i + 1)
                    if (avail[i] && !got[i]) begin got[i] <= 1'b1; gv[i] <= wl[i]; end
            if (ben) begin
                // the queue -> B1
                v1 <= !q_empty;
                if (!q_empty) q_rp <= q_rp + 1'b1;
                // B1 -> B2
                v2 <= v1; t2 <= v1 && q1[SBW + 120]; got <= 4'd0;
                for (int i = 0; i < 4; i = i + 1) a2[i] <= a1[i];
                kbk2 <= q1[SBW-1]; nib2 <= q1[SBW + 92 +: 4]; quad2 <= q1[SBW + 96 +: 8];
                fv2 <= q1[SBW + 104 +: 8]; fu2 <= q1[SBW + 112 +: 8]; kc2 <= q1[SBW-1] ? k_cfg1 : k_cfg0;
            end
            if (!hold) begin
                // B2 -> B3 (a bubble while B2 waits)
                v3 <= v2 && !a_miss && !clr; t3 <= t2; nib3 <= nib2; quad3 <= quad2; fu3 <= fu2; fv3 <= fv2; kc3 <= kc2;
                for (int i = 0; i < 4; i = i + 1) begin
                    d3[i]  <= ispal2 ? {8'd0, ba[i]} : wa[i];
                    cba[i] <= {cb_cur[kbk2], cbc[i]};
                end
                // B3 -> B4
                v4 <= v3; t4 <= t3; nib4 <= nib3; quad4 <= quad3; fu4 <= fu3; fv4 <= fv3; kc4 <= kc3;
                for (int i = 0; i < 4; i = i + 1) d4[i] <= d3[i];
                // B4 -> B5
                v5 <= v4; t5 <= t4; fu5 <= fu4; fv5 <= fv4; kc5 <= kc4;
                for (int i = 0; i < 4; i = i + 1) d5[i] <= t4d[i];
                // B5 -> B6
                v6 <= v5; fu6 <= fu5; fv6 <= fv5;
                for (int i = 0; i < 4; i = i + 1) c6[i] <= c5f[i];
                // B6 -> B7
                v7 <= v6; fv7 <= fv6; fvc7 <= 9'd256 - {1'b0, fv6};
                for (int i = 0; i < 4; i = i + 1) begin h0[i] <= h0n[i]; h1[i] <= h1n[i]; end
                // B7 -> B8
                v8 <= v7; sb8 <= sbq;
                o_argb <= {outn[3], outn[2], outn[1], outn[0]};
                o_argb1 <= {h1[3][15:8], h1[2][15:8], h1[1][15:8], h1[0][15:8]};      // (a pair is not filtered)
            end
        end
    end
    always_ff @(posedge clk) if (ben) q1 <= q[q_rp[QB-1:0]];
endmodule

// aica_voices.sv: the AICA's 64 voices (sim/aica/voice.h, as Flycast computes them): the voice registers with their
// side effects, each voice's state, and a sequencer that takes every voice through aica_vregs (what its registers
// mean, its LFO), aica_vdp (its arithmetic) and aica_vstep (its address step and fetch) once a sample, summing the
// direct mix and the DSP's 16 inputs.
//
// Register writes go between samples (sample high: compute one). Their side effects are kept as pending flags and
// applied when the voice next comes up, in the order they happened: KYONEX keys every voice on or off by its KYONB
// (a run of on/off events folds into one of five sequences), and a write to the LFO register reloads it. KYONB is
// cleared when a voice's envelope reaches release on its own.
//
// One voice at a time. The voices' registers live in block RAM (nine banks of two 16-bit registers, byte enables) and so
// does their state (one 293-bit word a voice); the monitor reads a small copy of each voice's envelope and position, and
// of its loop bounds. All of them are cleared by a 64-clock loop after reset. A register read (rdata) and the monitor
// outputs come a clock after their address (raddr, mslc).
`default_nettype none
module aica_voices (
    input  logic               clk,
    input  logic               rst,
    // the voice registers (byte addresses 0x0000..0x1FFF): a 16-bit register at each 4-byte step
    input  logic               we,
    input  logic [12:0]        waddr,
    input  logic [1:0]         wbe,
    input  logic [15:0]        wdata,
    input  logic [12:0]        raddr,
    output logic [15:0]        rdata,
    // one sample
    input  logic               sample,
    input  logic               dsp_on,         // Flycast's DSP setting: off, a voice with no direct output sends oD >> 4
    output logic               done,
    output logic signed [31:0] mixl, mixr,
    // the 16 DSP sends of the last pass done (20 bits, as the DSP takes them): ms_rd is send ms_ra, a clock later
    // (aica_dsp.sv: an AW_DSP build; 0 without it)
    input  logic [3:0]         ms_ra,
    output wire  [19:0]        ms_rd,
    // the monitor registers for the voice MSLC selects (0x2810: EG, SGC, LP; 0x2814: CA); lp_clr: LP read, clear it
    input  logic [5:0]         mslc,
    input  logic               lp_clr,
    output logic [12:0]        mon_eg,
    output logic [1:0]         mon_sgc,
    output logic               mon_lp,
    output logic [15:0]        mon_ca,
    // wave memory
    output logic               rd_req,
    output logic [20:0]        rd_addr,
    output logic               rd_byte,
    input  logic               rd_ack,
    input  logic [15:0]        rd_data
);
    localparam logic [1:0] ATTACK = 2'd0, DECAY1 = 2'd1, RELEASE = 2'd3;
    localparam logic [2:0] P_NONE = 3'd0, P_ON = 3'd1, P_OFF = 3'd2, P_ONOFF = 3'd3, P_OFFON = 3'd4, P_OFFONOFF = 3'd5;

    // ------------------------------------------------------------------------------------------------ registers
    // the registers: one 288-bit word a voice (register i at bits 16i + 15 .. 16i), byte enables, twice over (a copy
    // for each read port: A the register port, B the sequencer)
    logic [287:0] cqa, cqb;
    logic [63:0] kyonb;
    logic [63:0] lfore;                     // bit 15 of each voice's LFO register (LFORE), for a low-byte write
    logic [63:0] env;                       // the voices that are playing
    logic [2:0]  pend [0:63];               // key events since the voice last came up
    logic [63:0] lfo_rel, lfo_res;          // LFO reload pending, and with a reset of its state (LFORE)
    logic        init;                      // the clearing loop after reset
    logic [5:0]  ic;
    wire  [5:0]  wv = waddr[12:7];
    wire  [4:0]  wi = waddr[6:2];
    wire         wreg = we && !init && !waddr[1] && wi < 5'd18;     // the upper halves (+2, +3) hold nothing here
    logic [5:0]  v;
    logic        c_we;
    logic [5:0]  c_wa;
    logic [35:0] c_be;
    logic [287:0] c_wd;
    always_comb begin
        c_we = init || wreg;
        c_wa = init ? ic : wv;
        c_be = init ? {36{1'b1}} : (36'(wbe) << {wi, 1'b0});
        c_wd = init ? 288'd0 : {18{wdata}};
        if (!init && wi == 5'd0) c_wd[15:14] = 2'b00;  // KYONEX and KYONB are kept apart
    end
    bram_be #(.W(288), .D(64), .LANE(32)) u_cra (.clk, .we(c_we), .wa(c_wa), .be(c_be), .wd(c_wd), .ra(raddr[12:7]), .rq(cqa));
    bram_be #(.W(288), .D(64), .LANE(32)) u_crb (.clk, .we(c_we), .wa(c_wa), .be(c_be), .wd(c_wd), .ra(v), .rq(cqb));
    logic [12:0] raddr_q;
    always_ff @(posedge clk) raddr_q <= raddr;
    wire  [15:0] rword = (raddr_q[6:2] < 5'd18) ? cqa[{raddr_q[6:2], 4'd0} +: 16] : 16'd0;
    always_comb rdata = (raddr_q[6:2] == 5'd0) ? {1'b0, kyonb[raddr_q[12:7]], rword[13:0]} :
                        (raddr_q[6:2] < 5'd18 && !raddr_q[1]) ? rword : 16'd0;

    function automatic [2:0] fold(input logic [2:0] p, input logic on);
        case (p)
            P_NONE:   fold = on ? P_ON : P_OFF;
            P_ON:     fold = on ? P_ON : P_ONOFF;
            P_OFF:    fold = on ? P_OFFON : P_OFF;
            P_ONOFF:  fold = on ? P_OFFON : P_ONOFF;
            P_OFFON:  fold = on ? P_OFFON : P_OFFONOFF;
            default:  fold = on ? P_OFFON : P_OFFONOFF;
        endcase
    endfunction

    // ------------------------------------------------------------------------------------------------ voice state
    // {ca 17, frac 10, s0 16, s1 16, lsp 16, q 15, lsq 15, inl, noise 32, aegv 32, fs 32, aegs 2, fegs 2, fegv 29, p1 20,
    //  p2 20, lcnt 10, lst 8}: 293 bits; the loop flag apart (the monitor's read clears it)
    localparam logic [292:0] S_INIT = {17'd0, 10'd0, 16'd0, 16'd0, 16'd0, 15'd0, 15'd0, 1'b0, 32'd0, 32'h03ff_0000, 32'd0,
                                       2'd3, 2'd0, 29'd0, 20'd0, 20'd0, 10'd0, 8'd0};
    logic [292:0] sram [0:63];
    logic [292:0] sq;
    logic        s_we;
    logic [5:0]  sw_a;                      // the voice the store writes (the sequencer has moved on)
    logic [63:0] s_lpd;
    // the monitor's copies: {aegv[31:16], aegs, ca[15:0]} and {LEA, LSA}, read at mslc
    logic [33:0] mram [0:63];
    logic [33:0] mq;
    logic [31:0] lq;
    bram_be #(.W(32), .D(64)) u_lra (.clk, .we(init || (wreg && (wi == 5'd2 || wi == 5'd3))), .wa(init ? ic : wv),
        .be(init ? 4'hF : (wi == 5'd2) ? {2'b00, wbe} : {wbe, 2'b00}), .wd(init ? 32'd0 : {wdata, wdata}), .ra(mslc), .rq(lq));

    // the voice being worked on
    logic [4:0]  ri;
    logic [15:0] rl [0:17];
    logic        en;
    logic [16:0] ca;
    logic [9:0]  frac;
    logic [15:0] s0, s1, lsp;
    logic [14:0] q, lsq;
    logic        inl, lpd;
    // LP read and cleared as one (the register read takes mon_lp in one clock, lp_clr comes the next). A voice in flight
    // (from its Q_LOAD to its Q_STORE) when lp_clr comes for it: only a loop end of this sample's step (lpe) is written
    // back, not the flag loaded before the read (the driver would see the same loop end twice). A voice stored in the
    // read's clock (lps_*): the clear leaves the loop end it stored, which the read did not see (it would be lost)
    logic        lpx, lpe;
    wire         lpc_v = lp_clr && mslc == v;
    logic        lps_hit, lps_e;
    logic [5:0]  lps_v;
    logic [31:0] noise, aegv, fs;
    logic [1:0]  aegs, fegs;
    logic [28:0] fegv;
    logic [19:0] p1, p2;
    logic [9:0]  lcnt;
    logic [7:0]  lst;
    logic        lfo_now_rel, lfo_now_res;
    // The store writes these registers themselves, the clock after Q_STORE (Q_NEXT or Q_DONE, which change none of
    // them), and so does the clearing loop: reset sets them to S_INIT and nothing changes them until it ends (2026-12-17,
    // room: no 293-bit copy, sd, and no choice between it and S_INIT in front of the memories)
    wire  [292:0] s_st = {ca, frac, s0, s1, lsp, q, lsq, inl, noise, aegv, fs, aegs, fegs, fegv, p1, p2, lcnt, lst};
    always_ff @(posedge clk) begin
        if (init || s_we) sram[init ? ic : sw_a] <= s_st;
        sq <= sram[v];
    end
    always_ff @(posedge clk) begin
        if (init || s_we) mram[init ? ic : sw_a] <= {aegv[31:16], aegs, ca[15:0]};
        mq <= mram[mslc];
    end

    // what the registers mean, and the LFO (with this voice's pending reload)
    logic [9:0]  g_lcnt;
    logic [7:0]  g_lst, g_alfo;
    logic [10:0] g_plfo;
    logic [2:0]  g_fmt;
    logic [22:0] g_sa;
    logic [15:0] g_lsa, g_lea;
    logic        g_lpctl, g_lpslnk, g_kyonb, g_voff, g_fegon;
    logic [17:0] g_rate;
    logic [31:0] g_aegr, g_fegr1;           // the envelopes' rates for their states (aegs, fegs)
    logic [9:0]  g_decay2, g_attl, g_attr, g_attd;
    logic signed [12:0] g_q;
    logic [12:0] g_flv [0:4];
    logic [3:0]  g_isel;
    logic        lfo_step;
    logic [9:0] r_lcnt;
    logic [7:0] r_lst;
    logic [7:0] r_alfo;
    logic [10:0] r_plfo;
    logic [2:0] r_fmt;
    logic [22:0] r_sa;
    logic [15:0] r_lsa;
    logic [15:0] r_lea;
    logic r_lpctl;
    logic r_lpslnk;
    logic r_kyonb;
    logic r_voff;
    logic [17:0] r_rate;
    logic [31:0] r_aegr, r_fegr1;
    logic [9:0] r_decay2;
    logic r_fegon;
    logic signed [12:0] r_q;
    logic [12:0] r_flv [0:4];
    logic [9:0] r_attl;
    logic [9:0] r_attr;
    logic [9:0] r_attd;
    logic [3:0] r_isel;
    aica_vregs u_regs (
        .r(rl), .lfo_cnt(lcnt), .lfo_st(lst), .lfo_reload(lfo_now_rel), .lfo_step(lfo_step),
        .n_lfo_cnt(r_lcnt), .n_lfo_st(r_lst), .alfo(r_alfo), .plfo(r_plfo), .fmt(r_fmt), .sa(r_sa), .lsa(r_lsa), .lea(r_lea),
        .lpctl(r_lpctl), .lpslnk(r_lpslnk), .kyonb(r_kyonb), .voff(r_voff), .rate(r_rate), .att_rate(), .d1_rate(),
        .d2_rate(), .rr_rate(), .decay2(r_decay2), .feg_on(r_fegon), .q(r_q), .feg_rate(), .flv(r_flv),
        .att_l(r_attl), .att_r(r_attr), .att_d(r_attd), .isel(r_isel),
        .aeg_st(aegs), .feg_st(fegs), .aeg_r(r_aegr), .feg_r(r_fegr1)
    );
    // registered: from a voice's registers and LFO state to the step and arithmetic was 6 ns too long at 81 MHz;
    // the sequencer waits a clock after each change of the decoder's inputs (Q_REGS, Q_LFOW, Q_LSTEP2)
    always_ff @(posedge clk) begin
        g_lcnt <= r_lcnt;
        g_lst <= r_lst;
        g_alfo <= r_alfo;
        g_plfo <= r_plfo;
        g_fmt <= r_fmt;
        g_sa <= r_sa;
        g_lsa <= r_lsa;
        g_lea <= r_lea;
        g_lpctl <= r_lpctl;
        g_lpslnk <= r_lpslnk;
        g_kyonb <= r_kyonb;
        g_voff <= r_voff;
        g_rate <= r_rate;
        g_aegr <= r_aegr;
        g_fegr1 <= r_fegr1;
        g_decay2 <= r_decay2;
        g_fegon <= r_fegon;
        g_q <= r_q;
        g_flv <= r_flv;
        g_attl <= r_attl;
        g_attr <= r_attr;
        g_attd <= r_attd;
        g_isel <= r_isel;
    end

    // a voice's arithmetic
    logic        d_start, d_done, d_rel, d_dis;
    // (the outputs kept by name for sim/aica/tb_aicawave.cpp, which reads them: aica_vdp drives them from narrower
    // registers now, and Verilator would fold them away)
    logic signed [31:0] d_ol /*verilator public_flat_rd*/;
    logic signed [31:0] d_or /*verilator public_flat_rd*/;
    logic signed [31:0] d_od /*verilator public_flat_rd*/;
    logic signed [31:0] d_fs, d_aegv;
    logic signed [19:0] d_p1, d_p2;
    logic [1:0]  d_aegs, d_fegs;
    logic [28:0] d_fegv;
    // (a clock after aegs and fegs, like every decoded value: they settle before Q_DP, see the check below)
    wire  [31:0] aeg_rate = g_aegr;
    // The filter envelope's target: FLV1 .. FLV4 in attack, decay 1, decay 2 and release, as voice.h's fegStep has it.
    // The index was a 2-bit sum, so in release (3 + 1) it wrapped to FLV0 and FLV4 went unused (2026-12-17, the owner
    // approved the fix)
    wire  [12:0] feg_tgt = g_flv[3'(fegs) + 3'd1];
    aica_vdp u_dp (
        .clk(clk), .rst(rst), .start(d_start), .s0(s0), .s1(s1), .fp(frac), .feg_on(g_fegon), .feg_val(fegv), .q(g_q),
        .prev1(p1), .prev2(p2), .fsave(fs), .voff(g_voff), .alfo(g_alfo), .aeg_val(aegv), .att_l(g_attl), .att_r(g_attr),
        .att_d(g_attd), .aeg_state(aegs), .aeg_rate(aeg_rate), .decay2(g_decay2), .lpslnk(g_lpslnk), .feg_state(fegs),
        .feg_rate(g_fegr1), .feg_tgt(feg_tgt),
        .done(d_done), .o_l(d_ol), .o_r(d_or), .o_d(d_od), .n_prev1(d_p1), .n_prev2(d_p2), .n_fsave(d_fs),
        .n_aeg_val(d_aegv), .n_aeg_state(d_aegs), .n_release(d_rel), .n_disable(d_dis), .n_feg_val(d_fegv),
        .n_feg_state(d_fegs)
    );

    // its address step and fetch (also the key-on decode)
    logic        t_start, t_kon, t_done, t_d1, t_dis;
    logic [16:0] t_ca;
    logic [9:0]  t_frac;
    logic signed [15:0] t_s0, t_s1, t_lsp;
    logic [14:0] t_q, t_lsq;
    logic        t_inl, t_lpd;
    logic [31:0] t_noise;
    aica_vstep u_step (
        .clk(clk), .rst(rst), .start(t_start), .kon(t_kon), .fmt(g_fmt), .sa(g_sa), .lsa(g_lsa), .lea(g_lea),
        .lpctl(g_lpctl), .lpslnk(g_lpslnk), .rate(g_rate), .plfo(g_plfo), .aeg_state(aegs), .ca(ca), .frac(frac),
        .s0(s0), .s1(s1), .quant(q), .ls_quant(lsq), .ls_prev(lsp), .in_loop(inl), .looped(1'b0), .noise(noise),
        .rd_req(rd_req), .rd_addr(rd_addr), .rd_byte(rd_byte), .rd_ack(rd_ack), .rd_data(rd_data),
        .done(t_done), .n_ca(t_ca), .n_frac(t_frac), .n_s0(t_s0), .n_s1(t_s1), .n_quant(t_q), .n_ls_quant(t_lsq),
        .n_ls_prev(t_lsp), .n_in_loop(t_inl), .n_looped(t_lpd), .n_noise(t_noise), .n_decay1(t_d1), .n_disable(t_dis)
    );

    // ------------------------------------------------------------------------------------------------ monitor
    // as Flycast reads them back: EG saturates to 0x1FFF above 0x3BF; CA is held below LEA - 3
    logic [5:0] mslc_q;
    always_ff @(posedge clk) mslc_q <= mslc;
    always_comb begin
        logic signed [15:0] lvl;
        logic [15:0] c16, lsa_m, lea_m;
        lvl     = $signed(mq[33:18]);
        mon_eg  = (lvl > 16'sd959) ? 13'h1fff : 13'(lvl);
        mon_sgc = mq[17:16];
        mon_lp  = s_lpd[mslc_q];
        c16     = mq[15:0];
        lsa_m   = lq[15:0];
        lea_m   = lq[31:16];
        mon_ca  = (lea_m > lsa_m && lea_m > 16'd3 && c16 > lea_m - 16'd3) ? lea_m - 16'd3 : c16;
    end

    // ------------------------------------------------------------------------------------------------ sequencer
    // The DSP sends (MIXS): two banks of 16 in small memories (MLABs), not 16 accumulators of registers. A pass adds
    // each voice's oD into its ISEL's send of bank sb (read the clock before, as g_isel is set long before the voice's
    // result); the DSP reads bank rb, the last pass done's, while the next pass fills the other. A send not written in
    // a pass reads as 0 (ms_wr: written this pass, per bank). (From the branch dsp-experiment, 48ddeca.)
    logic        sb, rb, ms_we;
    logic [4:0]  ms_wa;
    logic [15:0] ms_wr [2];
    logic [19:0] ms_wd, ms_q;
`ifdef AW_DSP
    logic [19:0] ms_m [32];             // the voices' copy (read-modify-write)
    logic [19:0] ms_d [32];             // the DSP's copy
    logic [15:0] rb_wr;
    logic [19:0] ms_dq;
    logic        ms_dv;
    always_ff @(posedge clk) begin
        if (ms_we) begin ms_m[ms_wa] <= ms_wd; ms_d[ms_wa] <= ms_wd; end
        ms_q <= ms_m[{sb, g_isel}];
        ms_dq <= ms_d[{rb, ms_ra}];         // a plain registered read, so that ms_d is a memory (with the select in the
        ms_dv <= rb_wr[ms_ra];              // read, synthesis built it of 640 registers); the zero after the register
        rb_wr <= ms_wr[rb];
    end
    assign ms_rd = ms_dv ? ms_dq : 20'd0;
`else
    assign ms_q = 20'd0;
    assign ms_rd = 20'd0;
`endif

    typedef enum logic [4:0] { Q_IDLE, Q_NEXT, Q_RD, Q_LOAD, Q_REGS, Q_KEY, Q_KON, Q_LFO, Q_LFOW, Q_DP, Q_DPW, Q_STEP,
                               Q_STEPW, Q_LSTEP, Q_LSTEP2, Q_STORE, Q_DONE } qst_t;
    qst_t        qs;
    logic [1:0]  owed;                      // sample ticks that came while a pass ran: made up after it (three at most)
    logic [2:0]  pv;                        // this voice's pending key events, taken when it came up
    logic        off_after;
    logic        kyonb_clr;
    logic        d_got, t_got;              // the arithmetic's and the step's done, in Q_DPW
    // the direct mix in 22 bits, sign-extended out: 64 voices of -32768 .. 32767 (2026-12-17, room)
    logic signed [21:0] mxl, mxr;
    assign mixl = 32'(mxl);
    assign mixr = 32'(mxr);

    always_ff @(posedge clk) begin
        // A register write may come in any clock (the ARM's driver writes whenever it runs), the one that loads its
        // voice too: the voice then takes the write's key events and LFO reload along with those pending, or they
        // were lost (cleared with the pending ones as the voice took them). A lost key-off left a looping voice
        // playing until the next KYONEX: the held notes at a song's end (Fist of the North Star's title song, NeoGeo
        // Battle Coliseum before its rankings; the owner, 2026-12-02; sim/aica/tb_aicawave.cpp, phase 3).
        logic        kx, lw;
        logic [63:0] kb;
        kb = kyonb;
        if (wreg && wi == 5'd0 && wbe[1]) kb[wv] = wdata[14];
        kx = wreg && wi == 5'd0 && wbe[1] && wdata[15];                 // KYONEX: an event for every voice
        lw = wreg && wi == 5'd7;                                        // the LFO register of voice wv
        d_start <= 1'b0; t_start <= 1'b0; done <= 1'b0; s_we <= 1'b0; ms_we <= 1'b0;
        if (sample && qs != Q_IDLE && owed != 2'd3) owed <= owed + 2'd1;
        if (rst) owed <= 2'd0;
        if (rst) begin
            sb <= 1'b0; rb <= 1'b0; ms_wr[0] <= 16'd0; ms_wr[1] <= 16'd0;
            qs <= Q_IDLE; kyonb <= 64'd0; lfo_rel <= {64{1'b1}}; lfo_res <= 64'd0; lfore <= 64'd0;
            for (int i = 0; i < 64; i++) pend[i] <= P_NONE;
            s_lpd <= 64'd0; env <= 64'd0; init <= 1'b1; ic <= 6'd0; lps_hit <= 1'b0;
            {ca, frac, s0, s1, lsp, q, lsq, inl, noise, aegv, fs, aegs, fegs, fegv, p1, p2, lcnt, lst} <= S_INIT;
        end else if (init) begin
            ic <= ic + 6'd1;
            if (ic == 6'd63) init <= 1'b0;
        end else begin
            if (lp_clr) s_lpd[mslc] <= lps_hit && lps_v == mslc && lps_e;   // (a voice in flight: lpx, below)
            if (lpc_v) lpx <= 1'b1;
            lps_hit <= 1'b0;
            // register writes and their side effects
            if (wreg) begin
                if (wi == 5'd0 && wbe[1]) begin
                    kyonb <= kb;
                    if (kx) for (int i = 0; i < 64; i++) pend[i] <= fold(pend[i], kb[i]);     // KYONEX
                end
                if (lw) begin
                    lfo_rel[wv] <= 1'b1;
                    if (wbe[1] ? wdata[15] : lfore[wv]) lfo_res[wv] <= 1'b1;
                    if (wbe[1]) lfore[wv] <= wdata[15];
                end
            end
            case (qs)
                Q_IDLE: if (sample || owed != 2'd0) begin
                    if (!sample) owed <= owed - 2'd1;
                    mxl <= 22'sd0; mxr <= 22'sd0;
                    sb <= !sb; ms_wr[!sb] <= 16'd0;      // the other bank, none of its sends written yet
                    v <= 6'd0; qs <= Q_NEXT;
                end
                Q_NEXT: begin           // a silent voice with nothing pending has nothing to do this sample
                    if (env[v] || pend[v] != P_NONE || lfo_rel[v]) qs <= Q_RD;
                    else if (v == 6'd63) qs <= Q_DONE;
                    else v <= v + 6'd1;
                end
                Q_RD: qs <= Q_LOAD;     // the voice's registers and state come out of their memories
                Q_LOAD: begin
                    for (int i = 0; i < 18; i++) rl[i] <= cqb[16 * i +: 16];
                    rl[0] <= {1'b0, kyonb[v], cqb[13:0]};
                    en <= env[v]; lpd <= s_lpd[v] && !lpc_v; lpx <= lpc_v; lpe <= 1'b0;
                    {ca, frac, s0, s1, lsp, q, lsq, inl, noise, aegv, fs, aegs, fegs, fegv, p1, p2, lcnt, lst} <= sq;
                    pv <= kx ? fold(pend[v], kb[v]) : pend[v]; pend[v] <= P_NONE;    // (with this clock's KYONEX)
                    lfo_now_rel <= lfo_rel[v] || (lw && wv == v);
                    lfo_now_res <= lfo_res[v] || (lw && wv == v && (wbe[1] ? wdata[15] : lfore[v]));
                    lfo_rel[v] <= 1'b0; lfo_res[v] <= 1'b0;
                    kyonb_clr <= 1'b0;
                    qs <= Q_REGS;
                end
                Q_REGS: begin           // the decoder's registered outputs follow the voice's registers
                    qs <= Q_KEY;
                end
                Q_KEY: begin            // the key events: a key-on resets the voice (if it was in release, or after an off)
                    logic on;
                    on = ((pv == P_ON || pv == P_ONOFF) && aegs == RELEASE) || pv == P_OFFON || pv == P_OFFONOFF;
                    off_after = pv == P_OFF || pv == P_ONOFF || pv == P_OFFONOFF;
                    if (on) begin
                        en <= 1'b1; aegs <= ATTACK; aegv <= 32'h0280_0000; fegs <= ATTACK; fegv <= {g_flv[0], 16'd0};
                        p1 <= '0; p2 <= '0; fs <= '0; ca <= '0; frac <= '0; lpd <= 1'b0;
                        q <= 15'd127; lsq <= '0; lsp <= '0; inl <= 1'b0; s0 <= '0;
                        qs <= Q_KON;
                    end else begin
                        if (off_after && aegs != RELEASE) begin aegs <= RELEASE; fegs <= RELEASE; end
                        qs <= Q_LFO;
                    end
                end
                Q_KON: begin            // decode position 0
                    if (!t_start && !t_kon) begin t_start <= 1'b1; t_kon <= 1'b1; end
                    else if (t_done) begin
                        t_kon <= 1'b0;
                        s0 <= t_s0; s1 <= t_s1; q <= t_q; lsq <= t_lsq; lsp <= t_lsp; inl <= t_inl; noise <= t_noise;
                        if (off_after) begin aegs <= RELEASE; fegs <= RELEASE; end
                        qs <= Q_LFO;
                    end
                end
                Q_LFO: begin            // the LFO's pending reload
                    if (lfo_now_rel) begin lcnt <= g_lcnt; lst <= lfo_now_res ? 8'd0 : lst; end
                    lfo_now_rel <= 1'b0;
                    qs <= en ? Q_LFOW : Q_STORE;
                end
                Q_LFOW: begin           // and the LFO's reload
                    qs <= Q_DP;
                end
                // The arithmetic (aica_vdp: this sample's output and envelope step, from the samples s0/s1 at frac) and
                // the address step with its fetch (aica_vstep: the next position and samples) run side by side, about
                // ten clocks each; one after the other a playing voice took 31 clocks of the 28.7 a sample has for each
                // of 64, and The Rumble Fish 2's busiest passages lost samples (its demo fight's music wavered). Their
                // results are taken once both are done, the arithmetic's first, as in Flycast's order: the step reads
                // nothing the arithmetic writes but the envelope state, for LPSLNK's attack -> decay 1, and with
                // LPSLNK the arithmetic never leaves attack itself, so the step sees the same state either way. A voice
                // the arithmetic ends (d_dis) keeps none of the step's results, as when the step did not run.
                Q_DP: begin d_start <= 1'b1; t_start <= 1'b1; d_got <= 1'b0; t_got <= 1'b0; qs <= Q_DPW; end
                Q_DPW: begin
                    if (d_done) d_got <= 1'b1;
                    if (t_done) t_got <= 1'b1;
                    if ((d_got || d_done) && (t_got || t_done)) begin
                        logic signed [15:0] ol, orr;    // (2026-12-17, room: aica_vdp's 16-bit outputs; d_od >>> 4 too)
                        p1 <= d_p1; p2 <= d_p2; fs <= d_fs; aegv <= d_aegv; aegs <= d_aegs; fegv <= d_fegv; fegs <= d_fegs;
                        ms_we <= 1'b1; ms_wa <= {sb, g_isel}; ms_wd <= (ms_wr[sb][g_isel] ? ms_q : 20'd0) + 20'(d_od);
                        ms_wr[sb][g_isel] <= 1'b1;
                        ol = 16'(d_ol); orr = 16'(d_or);
                        if (17'(ol) + 17'(orr) == 17'sd0 && !dsp_on) begin ol = 16'(d_od >>> 4); orr = 16'(d_od >>> 4); end
                        mxl <= mxl + 22'(ol); mxr <= mxr + 22'(orr);
                        if (d_rel || d_dis) kyonb_clr <= 1'b1;
                        if (d_dis) begin en <= 1'b0; ca <= '0; qs <= Q_STORE; end
                        else begin
                            ca <= t_ca; frac <= t_frac; s0 <= t_s0; s1 <= t_s1; q <= t_q; lsq <= t_lsq; lsp <= t_lsp;
                            inl <= t_inl; lpd <= lpd || t_lpd; lpe <= t_lpd; noise <= t_noise;
                            if (t_dis) begin en <= 1'b0; aegs <= RELEASE; aegv <= 32'h03ff_0000; kyonb_clr <= 1'b1; end
                            else if (t_d1) aegs <= DECAY1;
                            qs <= Q_LSTEP;
                        end
                    end
                end
                Q_LSTEP: qs <= Q_LSTEP2;    // the LFO steps (lfo_step is high here), after the fetch used its pitch step
                Q_LSTEP2: begin         // its registered result
                    lcnt <= g_lcnt; lst <= g_lst;
                    qs <= Q_STORE;
                end
                Q_STORE: begin
                    s_we <= 1'b1; sw_a <= v;
                    s_lpd[v] <= (lpx || lpc_v) ? lpe : lpd;
                    lps_hit <= 1'b1; lps_v <= v; lps_e <= lpe;
                    env[v] <= en;
                    if (kyonb_clr) kyonb[v] <= 1'b0;
                    if (v == 6'd63) qs <= Q_DONE;
                    else begin v <= v + 6'd1; qs <= Q_NEXT; end
                end
                default: begin done <= 1'b1; rb <= sb; qs <= Q_IDLE; end
            endcase
        end
    end
    assign lfo_step = qs == Q_LSTEP;
    // synthesis translate_off
    // (the envelopes' rates are decoded a clock after aegs and fegs: neither may change in the clock before the voice's
    // arithmetic starts, nor while it runs)
    logic [1:0] aegs_q, fegs_q;
    logic       dp_run = 1'b0;
    always_ff @(posedge clk) begin
        aegs_q <= aegs; fegs_q <= fegs;
        if (d_start) dp_run <= 1'b1; else if (d_done) dp_run <= 1'b0;
        if (!rst && (d_start || dp_run) && (aegs != aegs_q || fegs != fegs_q))
            $fatal(1, "aica_voices: an envelope's state changed under its rate (aegs %0d/%0d fegs %0d/%0d)", aegs_q, aegs,
                   fegs_q, fegs);
    end
    // synthesis translate_on
endmodule
`default_nettype wire

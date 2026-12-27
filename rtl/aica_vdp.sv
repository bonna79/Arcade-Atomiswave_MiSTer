// aica_vdp.sv: the arithmetic of one AICA voice for one output sample, as Flycast computes it (sim/aica/voice.h,
// Voice::step without the address step and the LFO): linear interpolation, the low-pass filter, the left, right and
// DSP outputs through the attenuation table, then the amplitude envelope's step (the attack's division by a radix-4
// divider running beside the rest) and the filter envelope's step. One voice at a time: start with the voice's
// samples, state and settings; done after about 20 clocks with its outputs and new state.
//
// One shared multiplier (a 34 x 21 signed product) serves the interpolation, the filter and the outputs in turn.
`default_nettype none
module aica_vdp (
    input  logic               clk,
    input  logic               rst,
    input  logic               start,
    // the samples and where between them
    input  logic signed [15:0] s0, s1,
    input  logic [9:0]         fp,
    // the filter: on, its envelope's value (FLV << 16), resonance term, history and error term
    input  logic               feg_on,
    input  logic [28:0]        feg_val,
    input  logic signed [12:0] q,
    input  logic signed [19:0] prev1, prev2,
    input  logic signed [31:0] fsave,
    // level: VOFF, the amplitude LFO, the envelope, the attenuations of the left, right and DSP outputs
    input  logic               voff,
    input  logic [7:0]         alfo,
    input  logic signed [31:0] aeg_val,
    input  logic [9:0]         att_l, att_r, att_d,
    // the amplitude envelope's step: state, the state's rate, the decay 2 level (DL << 5), LPSLNK
    input  logic [1:0]         aeg_state,
    input  logic [31:0]        aeg_rate,
    input  logic [9:0]         decay2,
    input  logic               lpslnk,
    // the filter envelope's step: state, the state's rate, its target (FLV)
    input  logic [1:0]         feg_state,
    input  logic [31:0]        feg_rate,
    input  logic [12:0]        feg_tgt,
    output logic               done,
    output logic signed [31:0] o_l, o_r, o_d,
    output logic signed [19:0] n_prev1, n_prev2,
    output logic signed [31:0] n_fsave,
    output logic signed [31:0] n_aeg_val,
    output logic [1:0]         n_aeg_state,
    output logic               n_release,      // the envelope went to release: KYONB is cleared
    output logic               n_disable,      // the voice ends: off, level 0x3FF, address 0 (no filter step)
    output logic [28:0]        n_feg_val,
    output logic [1:0]         n_feg_state
);
`include "aica_tables.svh"
    localparam logic [1:0] ATTACK = 2'd0, DECAY1 = 2'd1, DECAY2 = 2'd2, RELEASE = 2'd3;

    typedef enum logic [4:0] { V_IDLE, V_I0, V_I1, V_F0, V_F1, V_F2, V_F2B, V_F2C, V_F3, V_F4, V_F5, V_F5B, V_F6, V_O0,
                               V_O1, V_O2, V_O3, V_ENV, V_DONE } st_t;
    st_t st;

    // the shared multiplier
    logic signed [33:0] ma;
    logic signed [20:0] mb;
    wire  signed [54:0] mp = ma * mb;

    logic signed [19:0] x;                  // the interpolated sample << 4
    logic signed [31:0] xi;
    logic [3:0]         e;
    logic [9:0]         m;
    logic [31:0]        f0, a0, fq;
    logic signed [55:0] qf;
    logic signed [33:0] b1;
    logic signed [32:0] b2;
    logic signed [55:0] acc;
    logic signed [54:0] pr;                 // a product, registered
    logic signed [19:0] y;
    logic [7:0]         il, ir, id;         // attenuation table indices
    logic [15:0]        lut;
    // (2026-12-17, room) the outputs kept at their width, sign-extended: y (20 bits) times at most 2^15, >> 19 for the
    // left and right (16 bits), >> 15 for the DSP's (20)
    logic signed [15:0] ol_q, or_q;
    logic signed [19:0] od_q;
    assign o_l = 32'(ol_q);
    assign o_r = 32'(or_q);
    assign o_d = 32'(od_q);
    // (2026-12-17, room) the filter's sum in one adder, not one in each of V_F4, V_F5, V_F5B: acc starts in V_F3 as
    // ~fsave (-fsave - 1; the 1 comes in with the first product), then + pr + 1, + pr, + ~pr + 1 (- pr), modulo 2^56
    // as before
    wire                acc_sub = st == V_F5B;
    wire  signed [55:0] acc_n = acc + (56'(pr) ^ {56{acc_sub}}) + 56'(st != V_F5);

    // the attack's divider: val << 16 / rate, radix 4, quotient below 2^26 since every attack rate is >= 2^16
    logic [33:0]        dr;                 // partial remainder
    logic [25:0]        dq, dd;             // quotient, the dividend's low 26 bits still to bring down
    logic [4:0]         dn;
    logic [31:0]        da;
    wire  [33:0]        a1 = {2'b00, da}, a2 = {1'b0, da, 1'b0}, a3 = a1 + a2;
    wire  [33:0]        r4 = {dr[31:0], dd[25:24]};
    wire                div_busy = dn != 5'd0;

    // the attenuation index: min(ofs + att, 255)
    function automatic [7:0] idx(input logic [8:0] ofs, input logic [9:0] att);
        logic [10:0] s;
        s = {2'b00, ofs} + {1'b0, att};
        idx = (s > 11'd255) ? 8'd255 : s[7:0];
    endfunction

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            st <= V_IDLE; dn <= 5'd0;
        end else begin
            // the divider, beside everything else
            if (div_busy) begin
                logic [1:0]  d;
                logic [33:0] r;
                logic [34:0] s1, s2, s3;    // (each compare from its subtract's borrow, 2026-12-19, room)
                s1 = {1'b0, r4} - {1'b0, a1}; s2 = {1'b0, r4} - {1'b0, a2}; s3 = {1'b0, r4} - {1'b0, a3};
                if (!s3[34]) begin d = 2'd3; r = s3[33:0]; end
                else if (!s2[34]) begin d = 2'd2; r = s2[33:0]; end
                else if (!s1[34]) begin d = 2'd1; r = s1[33:0]; end
                else begin d = 2'd0; r = r4; end
                dr <= r; dq <= {dq[23:0], d}; dd <= {dd[23:0], 2'b00}; dn <= dn - 5'd1;
            end
            case (st)
                V_IDLE: if (start) begin
                    // val >= 0 in attack; its top 16 bits are below any attack rate
                    dr <= {18'd0, aeg_val[25:10]}; dd <= {aeg_val[9:0], 16'd0}; dq <= 26'd0; da <= aeg_rate;
                    dn <= (aeg_state == ATTACK && aeg_rate != 32'd0) ? 5'd13 : 5'd0;
                    ma <= {{18{s0[15]}}, s0}; mb <= {10'd0, 11'd1024 - {1'b0, fp}};
                    st <= V_I0;
                end
                V_I0: begin
                    xi <= 32'(mp >>> 10);
                    ma <= {{18{s1[15]}}, s1}; mb <= {11'd0, fp};
                    st <= V_I1;
                end
                V_I1: begin
                    logic signed [31:0] t;
                    t = xi + 32'(mp >>> 10);
                    x <= 20'(t <<< 4);
                    // the filter's coefficients from its envelope's value
                    e <= feg_val[28:25];
                    m <= {1'b1, feg_val[24:16]};
                    st <= feg_on ? V_F0 : V_O0;
                    if (!feg_on) y <= 20'(t <<< 4);
                end
                V_F0: begin
                    logic [16:0] p;
                    p = m * ((m - 10'd1) >> 3);
                    a0 <= 32'((48'(p) << {e, 1'b0}) >> 17);        // (m * k) << 2e: up to 47 bits
                    f0 <= 32'(m) << ({1'b0, e} + 5'd5);           // m << (e + 5): up to 30 bits
                    ma <= {{21{q[12]}}, q}; mb <= 21'd0;
                    st <= V_F1;
                end
                V_F1: begin
                    // q * f: f is up to 2^30, so it goes in as a 21-bit factor after a split
                    ma <= {{21{q[12]}}, q}; mb <= {1'b0, f0[29:10]};
                    st <= V_F2;
                end
                V_F2: begin     // q * f, f being (f >> 10) << 10 plus its low 10 bits
                    qf <= (56'(mp) <<< 10) + 56'($signed(q) * $signed({1'b0, f0[9:0]}));
                    st <= V_F2B;
                end
                V_F2B: begin    // f + (q * f) / 4096, the division rounded toward zero as C does
                    fq <= f0 + 32'((qf + ((qf < 0) ? 56'sd4095 : 56'sd0)) >>> 12);
                    st <= V_F2C;
                end
                V_F2C: begin
                    b1 <= 34'sh0_8000_0000 - $signed({2'b00, fq}) - $signed({2'b00, a0});
                    b2 <= 33'sh0_4000_0000 - $signed({1'b0, fq});
                    ma <= -$signed({2'b00, a0}); mb <= {x[19], x};
                    st <= V_F3;
                end
                // the three products, each registered before it is added (for the clock rate)
                V_F3: begin
                    pr <= mp;                                   // -a0 * x
                    acc <= ~((e == 4'd0) ? 56'sd0 : 56'(fsave));
                    ma <= b1; mb <= {prev1[19], prev1};
                    st <= V_F4;
                end
                V_F4: begin
                    acc <= acc_n;                               // -a0 * x - fsave
                    pr <= mp;                                   // b1 * prev1
                    ma <= {b2[32], b2}; mb <= {prev2[19], prev2};
                    st <= V_F5;
                end
                V_F5: begin
                    acc <= acc_n;                               // + b1 * prev1
                    pr <= mp;                                   // b2 * prev2
                    st <= V_F5B;
                end
                V_F5B: begin
                    acc <= acc_n;                               // - b2 * prev2
                    st <= V_F6;
                end
                V_F6: begin
                    logic signed [31:0] yy;
                    yy = 32'(acc >>> 30);
                    n_fsave <= 32'((56'(yy) <<< 30) - acc);
                    n_prev2 <= prev1;
                    y <= (yy > 32'sd524287) ? 20'sd524287 : (yy < -32'sd524288) ? -20'sd524288 : 20'(yy);
                    n_prev1 <= (yy > 32'sd524287) ? 20'sd524287 : (yy < -32'sd524288) ? -20'sd524288 : 20'(yy);
                    st <= V_O0;
                end
                V_O0: begin
                    logic signed [31:0] lv;
                    logic signed [31:0] o;
                    logic [8:0]         ofs;
                    lv = (aeg_val >>> 16) >>> 2;
                    o  = voff ? 32'sd0 : $signed({24'd0, alfo}) + lv;
                    ofs = (o > 32'sd255) ? 9'd255 : 9'(o);
                    il <= idx(ofs, att_l); ir <= idx(ofs, att_r); id <= idx(ofs, att_d);
                    st <= V_O1;
                end
                // one attenuation table for the three levels: il, ir, id move up through il (one copy of the 256 x 16
                // table in logic, not three)
                V_O1: begin ma <= {{14{y[19]}}, y}; mb <= {5'd0, tl_lut(il)}; il <= ir; ir <= id; st <= V_O2; end
                V_O2: begin ol_q <= 16'(mp >>> 19); mb <= {5'd0, tl_lut(il)}; il <= ir; st <= V_O3; end
                V_O3: begin or_q <= 16'(mp >>> 19); mb <= {5'd0, tl_lut(il)}; st <= V_ENV; end
                V_ENV: if (!div_busy) begin
                    logic signed [31:0] v, av;
                    logic [1:0]         s;
                    logic               rel, dis;
                    od_q <= 20'(mp >>> 15);
                    // (2026-12-17, room) one adder for every state: the attack's val - dq - 1 is val + ~dq
                    av = aeg_val + ((aeg_state == ATTACK) ? ~{6'd0, dq} : aeg_rate);
                    v = aeg_val; s = aeg_state; rel = 1'b0; dis = 1'b0;
                    case (aeg_state)
                        ATTACK: if (aeg_rate != 32'd0) begin
                            v = av;
                            if ((v >>> 16) <= 32'sd0) begin if (!lpslnk) s = DECAY1; v = 32'sd0; end
                        end
                        DECAY1: begin
                            v = av;
                            if ((v >>> 16) >= $signed({22'd0, decay2})) s = DECAY2;
                        end
                        DECAY2: begin
                            v = av;
                            if ((v >>> 16) >= 32'sd1023) begin v = 32'sd1023 <<< 16; s = RELEASE; rel = 1'b1; end
                        end
                        default: begin
                            v = av;
                            if ((v >>> 16) >= 32'sd1023) begin v = 32'sd1023 <<< 16; dis = 1'b1; end
                        end
                    endcase
                    n_aeg_val <= v; n_aeg_state <= s; n_release <= rel; n_disable <= dis;
                    // the filter envelope, while the voice goes on
                    n_feg_val <= feg_val; n_feg_state <= feg_state;
                    if (feg_on && !dis) begin
                        // toward the target by the rate, or onto it if the rate is not below the distance (2026-12-17,
                        // room: one difference's sign gives the direction, its size is compared with the rate, one add
                        // or subtract steps; four carry chains instead of eight, the same results; at the target the
                        // distance is 0 and the value stays)
                        logic [28:0] t, dm, fst;
                        logic [29:0] dt;
                        logic        down;
                        t = {feg_tgt, 16'd0};
                        dt = {1'b0, t} - {1'b0, feg_val};      // bit 29: above the target, going down
                        down = dt[29];
                        dm = down ? feg_val - t : dt[28:0];
                        fst = feg_val + (feg_rate[28:0] ^ {29{down}}) + 29'(down);
                        n_feg_val <= (feg_rate < {3'd0, dm}) ? fst : t;
                        if (feg_val == t && feg_state < DECAY2) n_feg_state <= feg_state + 2'd1;
                    end
                    if (!feg_on) begin n_prev1 <= prev1; n_prev2 <= prev2; n_fsave <= fsave; end
                    st <= V_DONE;
                end
                default: begin done <= 1'b1; st <= V_IDLE; end
            endcase
        end
    end
endmodule
`default_nettype wire

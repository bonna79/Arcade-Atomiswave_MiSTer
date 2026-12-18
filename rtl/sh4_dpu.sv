// sh4_dpu.sv: the SH-4's double-precision arithmetic, the little of it an Atomiswave game runs (2026-12-14).
// Faster Than Speed sets FPSCR.PR for a few instructions a frame in its race (a number formatter and a floor-like
// routine): FSUB DRm,DRn, FMUL DRm,DRn, FLOAT FPUL,DRn, FTRC DRn,FPUL, FCMP/EQ and FCMP/GT DRm,DRn, 1,027 of each in a
// 6,000-frame run (../work/exp/awprof_pr.py's count); FCNVSD is done in int_pipe.sv itself. No other game sets PR.
// Speed does not matter (eight a frame), so the unit is small and slow: one bit a clock, one significand adder.
//
// Operations (op), operands as the SH-4 names them: b = DRn, a = DRm, i = FPUL.
//   0 FADD b + a    1 FSUB b - a    2 FMUL b * a    3 FLOAT int i -> double (exact)
//   4 FCMP/EQ b == a, 5 FCMP/GT b > a (into t; a NaN gives 0)
//   6 FTRC double b -> int (toward zero; out of range 0x7fffffff or 0x80000000, NaN 0x80000000; in res[31:0])
// IEEE double arithmetic as the chip does it with FPSCR.DN = 1: a denormal operand counts as zero, a result too small for
// a normal number (judged after rounding, as if the exponent had no lower limit) becomes zero of its sign. rm is
// FPSCR.RM's bit 0: 0 rounds to nearest even, 1 toward zero (an overflow then gives the largest finite number). A NaN
// result is the SH-4's quiet NaN, 0x7fffffff_ffffffff.
//
// start (with op) begins one; the operands a, b and i are taken in the clock after it (S_GO: int_pipe.sv gives the
// ports' pairs registered, as they were at start), rm while it runs. fin then rises and stays, with res and t, until
// ack, cancel or the next start; res and t stay until the clock after the next start. cancel drops an operation in
// progress. Clocks from start to fin: FMUL 59, FADD/FSUB up to 66, FLOAT up to 37, FTRC up to 56, FCMP and specials 2.
//
// The datapath (2026-12-14, second version: the first, with three adders and a 64-bit result register of eight
// sources, was 1,119 LUTs): x and y, 57 bits each, {carry, 53-bit significand, guard, round, sticky}; one adder,
// sum = x + bin (+1), whose second operand is y (FADD/FSUB, FLOAT's magnitude, FTRC's sign), the multiplicand (FMUL's
// shift-and-add: the accumulator in x[56:3], the product's low bits into y) or the rounding increment. The result is
// packed from the registers (kind, s, e, x): no result register.
`default_nettype none
module sh4_dpu (
    input  wire         clk,
    input  wire         rst,
    input  wire         start,
    input  wire         cancel,
    input  wire         ack,
    input  wire  [2:0]  op,
    input  wire         rm,
    input  wire  [63:0] a,
    input  wire  [63:0] b,
    input  wire  [31:0] i,
    output logic        busy,
    output logic        fin,
    output logic        t,
    output logic [63:0] res
);
    localparam logic [3:0] S_IDLE = 4'd0, S_GO = 4'd1, S_MUL = 4'd2, S_MULN = 4'd3, S_ALIGN = 4'd4, S_ADD = 4'd5,
                           S_NORM = 4'd6, S_RND = 4'd7, S_EXP = 4'd8, S_FIN = 4'd9;
    // the result's kind: a normal number from s, e, x; FTRC's integer from x; the constants
    localparam logic [2:0] K_NORM = 3'd0, K_INT = 3'd1, K_ZERO = 3'd2, K_INF = 3'd3, K_MAX = 3'd4, K_NAN = 3'd5,
                           K_IMIN = 3'd6, K_IMAX = 3'd7;
    logic [3:0]   st;
    logic [2:0]   rop, kind;
    logic [56:0]  x, y;
    logic [52:0]  md;
    logic         s, sub;
    logic signed [13:0] e;
    logic [5:0]   cnt;

    // the operands in S_GO: exponent, fraction, class (a denormal is zero)
    wire  [10:0]  ea = a[62:52], eb = b[62:52];
    wire          za = ea == 11'd0, zb = eb == 11'd0;
    wire          fza = a[51:0] == 52'd0, fzb = b[51:0] == 52'd0;
    wire          ia = ea == 11'h7FF && fza, ib = eb == 11'h7FF && fzb;
    wire          na = ea == 11'h7FF && !fza, nb = eb == 11'h7FF && !fzb;
    wire  [52:0]  fa = {1'b1, a[51:0]}, fb = {1'b1, b[51:0]};
    // FADD/FSUB: a's sign as added; which magnitude is the larger (b's on a tie: it goes to x); FCMP's order
    wire          sa = a[63] ^ (rop == 3'd1);
    wire          b_big = b[62:0] >= a[62:0];
    wire          m_eq  = b[62:0] == a[62:0];
    // FADD/FSUB's exponent difference (the larger's less the smaller's), FTRC's right shifts (1075 - eb: the bits
    // above b's binary point, eb in 1023..1053), from one subtractor
    wire  [10:0]  dd = (rop == 3'd6 ? 11'd1075 : b_big ? eb : ea) - (rop == 3'd6 ? eb : b_big ? ea : eb);

    // the adder: x + bin + cin
    wire          rinc = !rm && x[2] && (x[1] || x[0] || x[3]);                // round to nearest even (RM = 0)
    wire  [56:0]  ym = rop == 3'd6 ? {y[56:3], 3'b000} : y;                   // FTRC: the integer alone
    logic [56:0]  bin;
    always_comb begin
        case(st)
        S_MUL:   bin = y[0] ? {1'b0, md, 3'b000} : 57'd0;                     // the multiplier's next bit
        S_RND:   bin = {53'd0, rinc, 3'b000};
        S_ADD:   bin = sub ? ~ym : ym;
        default: bin = 57'd0;                                                 // S_NORM: x itself
        endcase
    end
    wire  [57:0]  sum = {1'b0, x} + {1'b0, bin} + {57'd0, st == S_ADD && sub};
    // a bit right, what leaves kept in the sticky bit (FMUL's step: the accumulator in x[56:3]; S_NORM's carry)
    wire  [56:0]  sr = {sum[57:2], sum[1] | sum[0]};
    // the exponent's step: one less while S_NORM shifts left, else one more
    wire signed [13:0] e_step = e + ((st == S_NORM && !x[56]) ? -14'sd1 : 14'sd1);

    always_ff @(posedge clk) begin
        if(rst || cancel) begin
            st <= S_IDLE; fin <= 1'b0;
        end
        else begin
            if(ack) fin <= 1'b0;
            case(st)
            S_IDLE: if(start) begin
                fin <= 1'b0;
                rop <= op;
                st  <= S_GO;
            end
            S_GO: begin
                st <= S_IDLE;                          // a special's result now (fin), else the state set below
                case(rop)
                3'd0, 3'd1: begin
                    // specials first: a NaN, infinities, two zeros; one zero gives the other operand (x by b_big)
                    if(na || nb || (ia && ib && sa != b[63])) begin kind <= K_NAN; fin <= 1'b1; end
                    else if(ib)                              begin s <= b[63]; kind <= K_INF; fin <= 1'b1; end
                    else if(ia)                              begin s <= sa; kind <= K_INF; fin <= 1'b1; end
                    else if(za && zb)                        begin s <= b[63] && sa; kind <= K_ZERO; fin <= 1'b1; end
                    else begin
                        s   <= b_big ? b[63] : sa;
                        sub <= b[63] != sa;
                        e   <= $signed({3'd0, b_big ? eb : ea});
                        x   <= {1'b0, b_big ? fb : fa, 3'b000};
                        y   <= {1'b0, b_big ? fa : fb, 3'b000};
                        cnt <= dd > 11'd57 ? 6'd57 : dd[5:0];
                        if(za || zb) begin kind <= K_NORM; fin <= 1'b1; end
                        else st <= S_ALIGN;
                    end
                end
                3'd2: begin
                    if(na || nb || (ia && zb) || (ib && za)) begin kind <= K_NAN; fin <= 1'b1; end
                    else if(ia || ib)                        begin s <= a[63] ^ b[63]; kind <= K_INF; fin <= 1'b1; end
                    else if(za || zb)                        begin s <= a[63] ^ b[63]; kind <= K_ZERO; fin <= 1'b1; end
                    else begin
                        s   <= a[63] ^ b[63];
                        e   <= $signed({3'd0, eb}) + $signed({3'd0, ea}) - 14'sd1023;
                        x   <= 57'd0;
                        y   <= {4'd0, fa};
                        md  <= fb;
                        cnt <= 6'd52;
                        st  <= S_MUL;
                    end
                end
                3'd3: begin
                    // the magnitude by the adder (0 - i for a negative one), i's bit 31 then at x's bit 55
                    if(i == 32'd0) begin s <= 1'b0; kind <= K_ZERO; fin <= 1'b1; end
                    else begin
                        s   <= i[31];
                        sub <= i[31];
                        e   <= 14'sd1054;              // 1023 + 31
                        x   <= 57'd0;
                        y   <= {i[31], i, 24'd0};
                        st  <= S_ADD;
                    end
                end
                3'd4, 3'd5: begin                      // FCMP: as int_pipe.sv's single fcmp_res, on doubles
                    if(na || nb)               t <= 1'b0;
                    else if(za && zb)          t <= rop == 3'd4;
                    else if(rop == 3'd4)       t <= a[63] == b[63] && m_eq;
                    else if(zb)                t <= a[63];
                    else if(za)                t <= !b[63];
                    else if(b[63] != a[63])    t <= !b[63];
                    else                       t <= b[63] ? !b_big : b_big && !m_eq;
                    fin <= 1'b1;
                end
                default: begin                         // FTRC: the significand right, then the sign by the adder
                    if(nb)                     begin kind <= K_IMIN; fin <= 1'b1; end
                    else if(eb < 11'd1023)     begin s <= 1'b0; kind <= K_ZERO; fin <= 1'b1; end
                    else if(eb >= 11'd1054)    begin kind <= b[63] ? K_IMIN : K_IMAX; fin <= 1'b1; end
                    else begin
                        sub <= b[63];
                        x   <= 57'd0;
                        y   <= {1'b0, fb, 3'b000};
                        cnt <= dd[5:0];
                        st  <= S_ALIGN;
                    end
                end
                endcase
            end
            S_MUL: begin
                // {x[55:3], y[52:0]} = {accumulator, multiplier}: add, then both right a bit
                x   <= sr;
                y   <= {4'd0, sum[3], y[52:1]};
                cnt <= cnt - 6'd1;
                if(cnt == 6'd0) st <= S_MULN;
            end
            S_MULN: begin
                // the 106-bit product {x[55:3], y[52:0]} in [2^104, 2^106): its top 53 bits, guard and sticky into x
                if(x[55]) begin
                    x[2:0] <= {y[52], 1'b0, y[51:0] != 52'd0};
                    e      <= e_step;
                end
                else x <= {x[55:3], y[52], y[51], 1'b0, y[50:0] != 51'd0};
                st <= S_RND;
            end
            S_ALIGN: begin
                // y right a bit a clock, what leaves kept in the sticky bit (FTRC: its integer stays exact in y[55:3])
                if(cnt != 6'd0) begin
                    y   <= {1'b0, y[56:2], y[1] | y[0]};
                    cnt <= cnt - 6'd1;
                end
                else st <= S_ADD;
            end
            S_ADD: begin
                x <= sum[56:0];
                if(rop == 3'd6)                begin kind <= K_INT; fin <= 1'b1; st <= S_IDLE; end
                else if(sum[56:0] == 57'd0)    begin s <= 1'b0; kind <= K_ZERO; fin <= 1'b1; st <= S_IDLE; end  // x - x
                else st <= S_NORM;
            end
            S_NORM: begin
                // a carry out: one right (keeping the sticky bit); else left until the significand's top is at 55
                if(x[56]) begin
                    x  <= sr;
                    e  <= e_step;
                    st <= S_RND;
                end
                else if(!x[55]) begin
                    x <= {x[55:0], 1'b0};
                    e <= e_step;
                end
                else st <= S_RND;
            end
            S_RND: begin
                x  <= sum[56:0];                       // rounded: a carry to bit 56 leaves the fraction 0
                st <= S_EXP;
            end
            S_EXP: begin
                if(x[56]) e <= e_step;
                st <= S_FIN;
            end
            S_FIN: begin
                // the exponent's range: too small is zero, too large infinity (or the largest number)
                if(e <= 14'sd0)         kind <= K_ZERO;
                else if(e >= 14'sd2047) kind <= rm ? K_MAX : K_INF;
                else                    kind <= K_NORM;
                fin <= 1'b1;
                st  <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
    always_comb begin
        case(kind)
        K_NORM:  res = {s, e[10:0], x[54:3]};
        K_INT:   res = {32'd0, x[34:3]};
        K_ZERO:  res = {s, 63'd0};
        K_INF:   res = {s, 11'h7FF, 52'd0};
        K_MAX:   res = {s, 11'h7FE, {52{1'b1}}};
        K_NAN:   res = 64'h7FFF_FFFF_FFFF_FFFF;
        K_IMIN:  res = 64'h0000_0000_8000_0000;
        default: res = 64'h0000_0000_7FFF_FFFF;
        endcase
    end
    assign busy = st != S_IDLE;
endmodule
`default_nettype wire

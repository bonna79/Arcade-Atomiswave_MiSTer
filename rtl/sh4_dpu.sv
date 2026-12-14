// sh4_dpu.sv: the SH-4's double-precision arithmetic, the little of it an Atomiswave game runs (2026-12-14).
// Faster Than Speed sets FPSCR.PR for a few instructions a frame in its race (a number formatter and a floor-like
// routine): FADD-group FSUB DRm,DRn and FMUL DRm,DRn, FLOAT FPUL,DRn and FTRC DRn,FPUL, 1,027 of each in a 6,000-frame run
// (../work/exp/awprof_pr.py's count); FCMP and FCNVSD are done in int_pipe.sv itself. No other game sets PR. Speed does
// not matter (eight a frame), so the unit is small and slow: one bit a clock.
//
// Operations (op), operands as the SH-4 names them: b = DRn, a = DRm, i = FPUL.
//   0 FADD b + a    1 FSUB b - a    2 FMUL b * a    3 FLOAT int i -> double (exact)
//   4 FTRC double b -> int (toward zero; out of range 0x7fffffff or 0x80000000, NaN 0x80000000; in res[31:0])
// IEEE double arithmetic as the chip does it with FPSCR.DN = 1: a denormal operand counts as zero, a result too small for
// a normal number (judged after rounding, as if the exponent had no lower limit) becomes zero of its sign. rm is
// FPSCR.RM's bit 0: 0 rounds to nearest even, 1 toward zero (an overflow then gives the largest finite number). A NaN
// result is the SH-4's quiet NaN, 0x7fffffff_ffffffff.
//
// start (with op) begins one; the operands a, b and i are taken in the clock after it (S_GO: int_pipe.sv gives the
// ports' pairs registered, as they were at start), rm while it runs. fin then rises and stays, with res, until ack,
// cancel or the next start; res stays until the next start. cancel drops an operation in progress. Clocks from start
// to fin: FMUL 57, FADD/FSUB up to 64 (the alignment a bit a clock, then at most 55 left shifts after a cancellation),
// FLOAT up to 35, FTRC up to 56, specials (zero, infinity, NaN operands) 2.
//
// One datapath: x and y, 57 bits each, {carry, 53-bit significand, guard, round, sticky} for FADD/FSUB (x the larger
// operand, y the smaller aligned to it); FMUL's shift-and-add product in {x[52:0], y[52:0]} with the multiplicand in md;
// FLOAT normalises the integer in x, FTRC shifts the significand right in y.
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
    output logic [63:0] res
);
    localparam logic [63:0] QNAN = 64'h7FFF_FFFF_FFFF_FFFF;
    localparam logic [3:0] S_IDLE = 4'd0, S_MUL = 4'd1, S_MULN = 4'd2, S_ALIGN = 4'd3, S_ADD = 4'd4, S_NORM = 4'd5,
                           S_RND = 4'd6, S_GO = 4'd7;
    logic [3:0]   st;
    logic [56:0]  x, y;
    logic [52:0]  md;
    logic         s, sub, trc;
    logic [2:0]   rop;                  // op, from start
    logic signed [13:0] e;
    logic [5:0]   cnt;

    // the operands in S_GO: exponent, fraction, class (a denormal is zero)
    wire  [10:0]  ea = a[62:52], eb = b[62:52];
    wire          za = ea == 11'd0, zb = eb == 11'd0;
    wire          ia = ea == 11'h7FF && a[51:0] == 52'd0, ib = eb == 11'h7FF && b[51:0] == 52'd0;
    wire          na = ea == 11'h7FF && a[51:0] != 52'd0, nb = eb == 11'h7FF && b[51:0] != 52'd0;
    wire  [52:0]  fa = {1'b1, a[51:0]}, fb = {1'b1, b[51:0]};
    // FADD/FSUB: a's sign as added; which magnitude is the larger (b's on a tie); the exponent difference
    wire          sa = a[63] ^ (rop == 3'd1);
    wire          b_big = eb > ea || (eb == ea && b[51:0] >= a[51:0]);
    wire  [10:0]  ediff = b_big ? eb - ea : ea - eb;
    // FTRC: the integer's bits above b's binary point: 52 - (eb - 1023) right shifts of the significand (eb in
    // 1023..1053; outside it the result is 0 or saturated)
    wire  [10:0]  tsh = 11'd1075 - eb;
    // FLOAT: the integer's magnitude
    wire  [31:0]  imag = i[31] ? 32'd0 - i : i;
    // FMUL: one step of the product, the multiplicand added where the multiplier's next bit is set
    wire  [53:0]  mstep = {1'b0, x[52:0]} + (y[0] ? {1'b0, md} : 54'd0);
    // FADD/FSUB: the sum or difference of the aligned significands (x >= y on a difference)
    wire  [56:0]  asum = sub ? x - y : x + y;
    // rounding x = {0, significand at 55:3, guard 2, round 1, sticky 0}
    wire          rinc = !rm && x[2] && (x[1] || x[0] || x[3]);
    wire  [53:0]  rsig = {1'b0, x[55:3]} + {53'd0, rinc};
    wire  signed [13:0] re = rsig[53] ? e + 14'sd1 : e;
    wire  [51:0]  rfrac = rsig[53] ? rsig[52:1] : rsig[51:0];

    always_ff @(posedge clk) begin
        if(rst || cancel) begin
            st <= S_IDLE; fin <= 1'b0;
        end
        else begin
            if(ack) fin <= 1'b0;
            case(st)
            S_IDLE: if(start) begin
                fin <= 1'b0;
                trc <= op == 3'd4;
                rop <= op;
                st  <= S_GO;
            end
            S_GO: begin
                st <= S_IDLE;                          // a special's result now (fin), else the state set below
                case(rop)
                3'd0, 3'd1: begin
                    // specials first: a NaN, infinities, zeros
                    if(na || nb || (ia && ib && sa != b[63])) begin res <= QNAN; fin <= 1'b1; end
                    else if(ib)                              begin res <= {b[63], 11'h7FF, 52'd0}; fin <= 1'b1; end
                    else if(ia)                              begin res <= {sa, 11'h7FF, 52'd0}; fin <= 1'b1; end
                    else if(za && zb)                        begin res <= {b[63] && sa, 63'd0}; fin <= 1'b1; end
                    else if(za)                              begin res <= b; fin <= 1'b1; end
                    else if(zb)                              begin res <= {sa, a[62:0]}; fin <= 1'b1; end
                    else begin
                        s   <= b_big ? b[63] : sa;
                        sub <= b[63] != sa;
                        e   <= $signed({3'd0, b_big ? eb : ea});
                        x   <= {1'b0, b_big ? fb : fa, 3'b000};
                        y   <= {1'b0, b_big ? fa : fb, 3'b000};
                        cnt <= ediff > 11'd57 ? 6'd57 : ediff[5:0];
                        st  <= S_ALIGN;
                    end
                end
                3'd2: begin
                    if(na || nb || (ia && zb) || (ib && za)) begin res <= QNAN; fin <= 1'b1; end
                    else if(ia || ib)                        begin res <= {a[63] ^ b[63], 11'h7FF, 52'd0}; fin <= 1'b1; end
                    else if(za || zb)                        begin res <= {a[63] ^ b[63], 63'd0}; fin <= 1'b1; end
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
                    if(i == 32'd0) begin res <= 64'd0; fin <= 1'b1; end
                    else begin
                        s  <= i[31];
                        e  <= 14'sd1054;              // 1023 + 31: imag's bit 31 at x's bit 55
                        x  <= {1'b0, imag, 24'd0};
                        st <= S_NORM;
                    end
                end
                default: begin                         // FTRC
                    if(nb)                     begin res <= 64'h0000_0000_8000_0000; fin <= 1'b1; end
                    else if(eb < 11'd1023)     begin res <= 64'd0; fin <= 1'b1; end
                    else if(eb >= 11'd1054)    begin res <= b[63] ? 64'h0000_0000_8000_0000 : 64'h0000_0000_7FFF_FFFF; fin <= 1'b1; end
                    else begin
                        s   <= b[63];
                        y   <= {1'b0, fb, 3'b000};
                        cnt <= tsh[5:0];
                        st  <= S_ALIGN;
                    end
                end
                endcase
            end
            S_MUL: begin
                // {x[52:0], y[52:0]} = {accumulator, multiplier}: add, then shift both right a bit
                x   <= {4'd0, mstep[53:1]};
                y   <= {4'd0, mstep[0], y[52:1]};
                cnt <= cnt - 6'd1;
                if(cnt == 6'd0) st <= S_MULN;
            end
            S_MULN: begin
                // the 106-bit product {x[52:0], y[52:0]} in [2^104, 2^106): its top 53 bits, guard and sticky into x
                if(x[52]) begin
                    x <= {1'b0, x[52:0], y[52], 1'b0, y[51:0] != 52'd0};
                    e <= e + 14'sd1;
                end
                else x <= {1'b0, x[51:0], y[52], y[51], 1'b0, y[50:0] != 51'd0};
                st <= S_RND;
            end
            S_ALIGN: begin
                // y right a bit a clock, what leaves kept in the sticky bit (FTRC: its integer stays exact in y[55:3])
                if(cnt != 6'd0) begin
                    y   <= {1'b0, y[56:2], y[1] | y[0]};
                    cnt <= cnt - 6'd1;
                end
                else if(trc) begin
                    res <= {32'd0, s ? 32'd0 - y[34:3] : y[34:3]};
                    fin <= 1'b1;
                    st  <= S_IDLE;
                end
                else st <= S_ADD;
            end
            S_ADD: begin
                if(asum == 57'd0) begin res <= 64'd0; fin <= 1'b1; st <= S_IDLE; end   // x - x: +0
                else begin x <= asum; st <= S_NORM; end
            end
            S_NORM: begin
                // a carry out: one right (keeping the sticky bit); else left until the significand's top is at 55
                if(x[56]) begin
                    x <= {1'b0, x[56:2], x[1] | x[0]};
                    e <= e + 14'sd1;
                    st <= S_RND;
                end
                else if(!x[55]) begin
                    x <= {x[55:0], 1'b0};
                    e <= e - 14'sd1;
                end
                else st <= S_RND;
            end
            S_RND: begin
                // round, then the exponent's range: too small is zero, too large infinity (or the largest number)
                if(re <= 14'sd0)         res <= {s, 63'd0};
                else if(re >= 14'sd2047) res <= rm ? {s, 63'h7FEF_FFFF_FFFF_FFFF} : {s, 11'h7FF, 52'd0};
                else                     res <= {s, re[10:0], rfrac};
                fin <= 1'b1;
                st  <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
    assign busy = st != S_IDLE;
endmodule
`default_nettype wire

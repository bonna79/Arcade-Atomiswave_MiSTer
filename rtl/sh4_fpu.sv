// sh4_fpu.sv: the SH-4's floating-point arithmetic for the 2D core, single precision, iterative (sh4.md: the ten 2D
// games keep FPSCR at 0x00040000 for every arithmetic instruction: single precision, round to nearest even, denormals
// as zero; their arithmetic is at most 0.3% of the instructions, so a slow unit costs them at most 2% at 8 clocks).
//
// Operations (op), operands as the SH-4 names them: b = FRn, a = FRm, c = FR0, i = FPUL.
//   FADD b + a    FSUB b - a    FMUL b * a    FDIV b / a    FSQRT sqrt(b)    FMAC c * a + b (rounded once)
//   FLOAT int i -> float    FTRC float a -> int (toward zero; out of range: 0x7fffffff or 0x80000000, NaN 0x80000000)
//   FCMPEQ a == b    FCMPGT b > a  (T; +0 == -0; NaN never)
// Denormal operands count as zero; a result too small for a normal number (judged after rounding, as if the exponent
// had no lower limit) becomes zero of its sign. A NaN result is the SH-4's quiet NaN, 0x7fbfffff.
//
// One result at a time: start with the operands, then done for a clock with the result. cancel drops the operation in
// progress (or one starting in the same clock): no done follows, and the unit takes a start the next clock. It is
// for a pipeline that throws the instruction away (an exception or interrupt ahead of it). The unit latches its
// operands and op in every idle clock and works from the latch: after start it begins a clock later, after go (the
// operands and op of this operation presented in the clock before as well, the unit idle in both) at once. Clocks from
// go to done: compares and FTRC 1; mul and float 2; add and sub 4; fmac 4, or 5 when the exponents leave the order open; div 17 (two bits a clock); sqrt 30; from
// start one more. go is for the scalar operations (FIPR and FTRV take start) and may come with a cancel. The steps after the
// arithmetic: the leading zeros counted and shifted out in one clock, the rounding in the next (the first two were a
// clock each, and a clock before them did nothing but for the square root, when this was to close at 90 MHz alone).
//
// Every result goes through one normaliser and rounder: a sign, an exponent e and a 51-bit magnitude m, worth
// m * 2^(e - 176) (so a 24-bit significand 1.f at bits 49..26 means 1.f * 2^(e - 127)), plus a sticky bit for anything
// smaller than m's last bit.
`default_nettype none
//
// SH-4 port (2026-11-23): FSRRA, as Flycast computes it: 1 / sqrt(b), the square root rounded, then the division rounded.
// FIPR FVm,FVn (fvn . fvm) and FTRV XMTRX,FVn (xmtrx x fvn; xmtrx the other bank, column-major, XF0-3 the first column)
// go to sh4_fvec.sv, which computes them as the chip does, bit for bit (2026-11-29; they followed Flycast's double
// precision sums before, 26 and 89 clocks): FIPR's result is res, FTRV's four res4 (FR n+0 in bits 31:0), kept until the
// next FTRV. Clocks, at most: fsrra 47, fipr 10, ftrv 13; division takes two quotient bits a clock (sim/sh4/tb_fpu.cpp
// checks them all).
// DIVU (2026-12-05): a unit for FDIV, FSQRT and FSRRA only (int_pipe.sv's divider, beside the main unit, which then
// leaves those three out): the other operations' work is not built in it.
module sh4_fpu #(parameter bit DIVU = 1'b0) (
	input  logic        clk,
	input  logic        rst,
	input  logic        start,
	input  logic        go,             // start at once, from the operands latched in the clock before
	input  logic        cancel,
	input  logic [3:0]  op,
	input  logic [31:0] a, b, c, i,
	input  logic        byp_a, byp_b, byp_c,  // take that operand from res (the last result) instead of the latch
	input  logic [127:0] fvn, fvm,      // FIPR / FTRV: FVn (FR n+0 in bits 31:0) and FVm
	input  logic [511:0] xmtrx,         // FTRV: XF0-XF15 (XF0 in bits 31:0)
	output logic        busy,
	output logic        done /*verilator public_flat_rd*/,
	output logic [31:0] res /*verilator public_flat_rw*/,   // the float result, or FTRC's integer (the trace bench
	                                    // puts the trace's value in, as it does in the registers: int_pipe forwards it)
	output logic [127:0] res4,          // FTRV's four results
	output logic        t               // FCMPEQ / FCMPGT
);
	localparam logic [3:0] FADD = 4'd0, FSUB = 4'd1, FMUL = 4'd2, FDIV = 4'd3, FSQRT = 4'd4, FMAC = 4'd5,
	                       FLOAT = 4'd6, FTRC = 4'd7, FCMPEQ = 4'd8, FCMPGT = 4'd9, FSRRA = 4'd10, FIPR = 4'd11,
	                       FTRV = 4'd12;
	localparam logic [31:0] QNAN = 32'h7fbf_ffff;

	// ---------------------------------------------------------------- operands
	typedef struct packed { logic s; logic [7:0] e; logic [23:0] m; logic zero, inf, nan; } fp_t;
	function automatic fp_t unpack(input logic [31:0] x);
		fp_t r;
		r.s = x[31]; r.e = x[30:23];
		r.zero = x[30:23] == 8'd0;                          // zero and denormals
		r.inf = x[30:23] == 8'hff && x[22:0] == 23'd0;
		r.nan = x[30:23] == 8'hff && x[22:0] != 23'd0;
		r.m = r.zero ? 24'd0 : {1'b1, x[22:0]};
		return r;
	endfunction

	// ---------------------------------------------------------------- state
	typedef enum logic [4:0] { S_IDLE, S_START, S_ALIGN, S_ADD, S_SUM, S_NORM, S_LZ, S_SHIFT, S_ROUND, S_DIV, S_SQRT, S_DONE,
	                           S_VEC } st_t;
	st_t         st;
	logic [3:0]  o;
	logic [31:0] a_l, b_l, c_l, i_l;      // the operands, latched in every clock
	// what the operation starting takes: the latch, or the last result where byp_* says (2026-12-05: an operation can
	// start in the clock the one before it is done and written, int_pipe.sv; byp_* registered there a clock ahead)
	wire  [31:0] a_x = byp_a ? res : a_l;
	wire  [31:0] b_x = byp_b ? res : b_l;
	wire  [31:0] c_x = byp_c ? res : c_l;
	logic [3:0]  op_l;
	// the operations this unit does; any other is taken as an unknown one (never started by int_pipe.sv)
	wire         op_div = op_l == FDIV || op_l == FSQRT || op_l == FSRRA;
	wire  [3:0]  op_k   = (DIVU ? op_div : !op_div) ? op_l : 4'd15;
	logic        rs;                    // result sign
	logic signed [10:0] re;            // result exponent (worth m * 2^(re - 176))
	logic [50:0] rm;                    // result magnitude
	logic        rst_k;                 // sticky
	logic [31:0] spec;                  // a special result (NaN, infinity, zero, an operand), if sp
	logic        sp;
	// add: the two terms, the larger first
	logic        xs, ys;
	logic signed [10:0] xe, ye;
	logic [50:0] xm, ym, ya;            // ya: ym aligned to xm
	// division and square root
	logic [5:0]  it;
	logic [53:0] dq;                    // remainder / radicand window
	logic [27:0] q;
	logic [24:0] dd;                    // divisor
	logic [53:0] sr;                    // square root: the radicand, two bits a step
	logic [26:0] sq;                    // the root so far
	logic [28:0] srem;                  // its remainder
	// FSRRA: 0 the root, 1 the reciprocal
	logic        ph;
	// FIPR, FTRV: the chip's own unit
	logic        vec_done;
	logic [31:0] vec_res;
	generate if (!DIVU) begin : g_vec
	sh4_fvec u_vec (
		.clk(clk), .rst(rst), .start(start && st == S_IDLE && (op == FIPR || op == FTRV)), .cancel(cancel),
		.ftrv(op == FTRV), .rz(1'b0), .fvn(fvn), .fvm(fvm), .xmtrx(xmtrx),
		.busy(), .done(vec_done), .res(vec_res), .res4(res4)
	);
	end else begin : g_novec
	assign vec_done = 1'b0; assign vec_res = 32'd0; assign res4 = 128'd0;
	end endgenerate

	assign busy = st != S_IDLE;


	// ---------------------------------------------------------------- normalise: leading one to bit 50
	logic [5:0]  lz;
	always_comb begin
		lz = 6'd51;
		for (int k = 0; k <= 50; k++)
			if (rm[k]) lz = 6'(50 - k);
	end
	logic [50:0] nm;                    // registered (S_LZ)
	logic signed [10:0] ne;
	logic        nst;
	// ---------------------------------------------------------------- round to 24 bits, nearest even
	logic [24:0] mr;
	logic signed [10:0] er;
	always_comb begin
		logic g, sticky;
		g = nm[26];
		sticky = (nm[25:0] != 26'd0) || nst;
		mr = {1'b0, nm[50:27]} + {24'd0, g && (sticky || nm[27])};
		er = ne;
		if (mr[24]) begin mr = mr >> 1; er = ne + 11'sd1; end
	end

	// ---------------------------------------------------------------- the sequence
	// The work begins from the latched operands (a_l .. op_l, S_START): the FPU registers through their bank and register
	// muxes straight into the multiplier was too long a path at 115.7 MHz once the pipeline no longer waited for the unit
	// (2026-12-03). After start that is the next clock; after go it is this one: S_START's work runs in every idle
	// clock, and go only takes its next state, so go reaches no data register (and the state machine stays one).
	// FIPR and FTRV start in sh4_fvec at once (it takes its operands itself).
	wire  go_now = st == S_IDLE && go && !(op_l == FIPR || op_l == FTRV);
	always_ff @(posedge clk) begin
		st_t nx;
		nx = S_IDLE;
		done <= 1'b0;
		// (in every clock: they are read only as an operation starts, so the next one's can be taken while one works)
		a_l <= a; b_l <= b; c_l <= c; i_l <= i; op_l <= op;
		case (st)
			// S_START's work runs in the idle clocks too, on the latched operands (its registers are free then);
			// it takes effect when the state moves on: from S_START, or from S_IDLE with go
			S_IDLE, S_START:
				begin
					fp_t A, B, C;
					A = unpack(a_x); B = unpack(b_x); C = unpack(c_x);
					o <= op_l;
					sp <= 1'b0; rst_k <= 1'b0; t <= 1'b0;
					case (op_k)
						FADD, FSUB: begin
							logic as_;
							as_ = A.s ^ (op_l == FSUB);
							if (A.nan || B.nan || (A.inf && B.inf && as_ != B.s)) begin sp <= 1'b1; spec <= QNAN; end
							else if (B.inf) begin sp <= 1'b1; spec <= {B.s, 8'hff, 23'd0}; end
							else if (A.inf) begin sp <= 1'b1; spec <= {as_, 8'hff, 23'd0}; end
							else if (A.zero && B.zero) begin sp <= 1'b1; spec <= {as_ & B.s, 31'd0}; end
							else if (A.zero) begin sp <= 1'b1; spec <= {B.s, b_x[30:0]}; end
							else if (B.zero) begin sp <= 1'b1; spec <= {as_, a_x[30:0]}; end
							// the larger magnitude first
							if ({B.e, B.m} >= {A.e, A.m}) begin
								xs <= B.s; xe <= {3'd0, B.e}; xm <= {1'b0, B.m, 26'd0};
								ys <= as_; ye <= {3'd0, A.e}; ym <= {1'b0, A.m, 26'd0};
							end else begin
								xs <= as_; xe <= {3'd0, A.e}; xm <= {1'b0, A.m, 26'd0};
								ys <= B.s; ye <= {3'd0, B.e}; ym <= {1'b0, B.m, 26'd0};
							end
							nx = S_ALIGN;
						end
						FMUL, FMAC: begin
							logic ps;
							logic [47:0] pr;
							ps = C.s ^ A.s;
							if (op_l == FMUL) begin
								ps = B.s ^ A.s;
								if (A.nan || B.nan || (A.inf && B.zero) || (B.inf && A.zero)) begin sp <= 1'b1; spec <= QNAN; end
								else if (A.inf || B.inf) begin sp <= 1'b1; spec <= {ps, 8'hff, 23'd0}; end
								else if (A.zero || B.zero) begin sp <= 1'b1; spec <= {ps, 31'd0}; end
								rs <= ps; re <= 11'(B.e) + 11'(A.e) - 11'sd127;
								rm <= {48'(B.m) * 48'(A.m), 3'd0};
								nx = S_LZ;
							end else begin
								// c * a + b: the product exact, then the sum, rounded once
								logic signed [10:0] pe;
								logic [50:0] pm;
								if (A.nan || B.nan || C.nan || (A.inf && C.zero) || (C.inf && A.zero) ||
								    ((A.inf || C.inf) && B.inf && ps != B.s)) begin sp <= 1'b1; spec <= QNAN; end
								else if (A.inf || C.inf) begin sp <= 1'b1; spec <= {ps, 8'hff, 23'd0}; end
								else if (B.inf) begin sp <= 1'b1; spec <= {B.s, 8'hff, 23'd0}; end
								else if ((A.zero || C.zero) && B.zero) begin sp <= 1'b1; spec <= {ps & B.s, 31'd0}; end
								else if (A.zero || C.zero) begin sp <= 1'b1; spec <= {B.s, b_x[30:0]}; end
								// the product with its leading one at bit 49, as b's: the two then compare by exponent
								// and magnitude, and the sum's carry fits
								pr = 48'(C.m) * 48'(A.m);
								pe = (pr[47] ? 11'(C.e) + 11'(A.e) - 11'sd126 : 11'(C.e) + 11'(A.e) - 11'sd127);
								pm = pr[47] ? {1'b0, pr, 2'd0} : {1'b0, pr[46:0], 3'd0};
								// where the exponents already say which term is larger, ordered here (no S_SUM: 2026-12-09, from
								// 12-06's speed set): the product's exponent is c's + a's - 127 or one more
								if (!B.zero && $signed(11'(B.e)) > $signed(11'(C.e) + 11'(A.e) - 11'sd126)) begin
									xs <= B.s; xe <= 11'(B.e); xm <= {1'b0, B.m, 26'd0};
									ys <= ps; ye <= pe; ym <= pm;
									nx = S_ALIGN;
								end else begin
									xs <= ps; xe <= pe; xm <= pm;
									ys <= B.s; ye <= B.zero ? -11'sd512 : 11'(B.e); ym <= {1'b0, B.m, 26'd0};
									if (B.zero || $signed(11'(C.e) + 11'(A.e) - 11'sd127) > $signed(11'(B.e))) nx = S_ALIGN;
									else nx = S_SUM;    // order the two terms first (S_SUM swaps if need be)
								end
							end
						end
						FDIV: begin
							rs <= B.s ^ A.s;
							if (A.nan || B.nan || (A.zero && B.zero) || (A.inf && B.inf)) begin sp <= 1'b1; spec <= QNAN; end
							else if (B.inf || A.zero) begin sp <= 1'b1; spec <= {B.s ^ A.s, 8'hff, 23'd0}; end
							else if (A.inf || B.zero) begin sp <= 1'b1; spec <= {B.s ^ A.s, 31'd0}; end
							re <= 11'(B.e) - 11'(A.e) + 11'sd127;
							dq <= {30'd0, B.m};                     // mb, then shifted: 28 quotient bits, 2 a clock
							dd <= {1'b0, A.m};
							q <= 28'd0;
							it <= 6'd0;
							nx = S_DIV;
						end
						FIPR, FTRV: nx = S_VEC;        // sh4_fvec started in this clock
						FSQRT, FSRRA: begin      // FSRRA: the root first (ph 0), then 1 / it
							logic signed [10:0] E;
							logic odd;
							ph <= 1'b0;
							E = 11'(B.e) - 11'sd150;
							odd = E[0];                             // E - s must be even: s = 29 or 30
							rs <= B.s;
							if (B.nan || (B.s && !B.zero)) begin sp <= 1'b1; spec <= QNAN; end
							else if (B.inf) begin sp <= 1'b1; spec <= {1'b0, 8'hff, 23'd0}; end
							else if (B.zero) begin sp <= 1'b1; spec <= {B.s, 31'd0}; end
							sr <= odd ? {B.m, 30'd0} >> 1 : {B.m, 30'd0};   // N = mb << 29 (E odd) or << 30
							re <= ((E - (odd ? 11'sd29 : 11'sd30)) >>> 1) + 11'sd153;
							sq <= 27'd0; srem <= 29'd0;
							it <= 6'd0;
							nx = S_SQRT;
						end
						FLOAT: begin
							logic [31:0] mag;
							mag = i_l[31] ? 32'(-i_l) : i_l;
							rs <= i_l[31];
							re <= 11'sd157;
							rm <= {mag, 19'd0};
							if (i_l == 32'd0) begin sp <= 1'b1; spec <= 32'd0; end
							nx = S_LZ;
						end
						FTRC: begin
							logic [31:0] v;
							v = 32'd0;
							if (A.nan) v = 32'h8000_0000;
							else if (A.zero || A.e < 8'd127) v = 32'd0;
							else if (A.e >= 8'd158) v = A.s ? 32'h8000_0000 : 32'h7fff_ffff;
							else begin
								v = (A.e >= 8'd150) ? {8'd0, A.m} << (A.e - 8'd150) : {8'd0, A.m} >> (8'd150 - A.e);
								if (A.s) v = -v;
							end
							sp <= 1'b1; spec <= v;
							nx = S_DONE;
						end
						FCMPEQ, FCMPGT: begin
							logic eq, gt;
							eq = !A.nan && !B.nan && ((A.zero && B.zero) || (a_x == b_x));
							// b > a, with zeros equal and denormals as zero
							gt = 1'b0;
							if (!A.nan && !B.nan && !(A.zero && B.zero)) begin
								if (B.zero) gt = A.s;
								else if (A.zero) gt = !B.s;
								else if (B.s != A.s) gt = !B.s;
								else gt = B.s ? (b_x[30:0] < a_x[30:0]) : (b_x[30:0] > a_x[30:0]);
							end
							t <= (op_l == FCMPEQ) ? eq : gt;
							sp <= 1'b1; spec <= 32'd0;
							nx = S_DONE;
						end
						default: begin sp <= 1'b1; spec <= QNAN; nx = S_DONE; end
					endcase
					if (st == S_START || go_now) st <= nx;
					else if (start) st <= (op == FIPR || op == FTRV) ? S_VEC : S_START;
				end
			// FMAC: put the larger term first
			S_SUM: if (!DIVU) begin
				if (ye > xe || (ye == xe && ym > xm)) begin      // exponents signed: a tiny product's is below 0
					xs <= ys; xe <= ye; xm <= ym; ys <= xs; ye <= xe; ym <= xm;
				end
				st <= S_ALIGN;
			end
			// align the smaller term (bits shifted out jam into its last bit), then add or subtract
			S_ALIGN: if (!DIVU) begin
				logic signed [10:0] d;
				logic [101:0] w;
				d = xe - ye;
				w = {ym, 51'd0} >> ((d > 11'sd51) ? 7'd51 : 7'(d));
				ya <= w[101:51] | {50'd0, w[50:0] != 51'd0};
				st <= S_ADD;
			end
			S_ADD: if (!DIVU) begin
				if (ys == xs) rm <= xm + ya;
				else rm <= xm - ya;
				rs <= xs; re <= xe;
				st <= S_LZ;
			end
			S_DIV: if (DIVU) begin
				// restoring division, two quotient bits a clock (two steps in a row): 28 bits of (mb << 27) / ma
				logic [25:0] tr1, d2, tr2;
				logic        ge1, ge2;
				ge1 = dq[25:0] >= {1'b0, dd};
				tr1 = ge1 ? dq[25:0] - {1'b0, dd} : dq[25:0];
				d2  = {tr1[24:0], 1'b0};
				ge2 = d2 >= {1'b0, dd};
				tr2 = ge2 ? d2 - {1'b0, dd} : d2;
				q <= {q[25:0], ge1, ge2};
				dq <= {28'd0, tr2[24:0], 1'b0};
				it <= it + 6'd2;
				if (it == 6'd26) begin
					rm <= {1'b0, q[25:0], ge1, ge2, 22'd0};
					rst_k <= tr2 != 26'd0;
					st <= S_LZ;
				end
			end
			S_SQRT: if (DIVU) begin
				// restoring square root, a root bit a clock: 27 bits of sqrt(N)
				logic [28:0] rr, tt;
				rr = {srem[26:0], sr[53:52]};
				tt = {sq, 2'b01};
				if (rr >= tt) begin srem <= rr - tt; sq <= {sq[25:0], 1'b1}; end
				else begin srem <= rr; sq <= {sq[25:0], 1'b0}; end
				sr <= {sr[51:0], 2'b00};
				it <= it + 6'd1;
				if (it == 6'd26) st <= S_NORM;  // the last bit lands this clock: S_NORM takes sq and srem
			end
			S_NORM: if (DIVU) begin
				if (o == FSQRT || (o == FSRRA && !ph)) begin
					rm <= {1'b0, sq, 23'd0};
					rst_k <= srem != 29'd0;
				end
				st <= S_LZ;
			end
			// FIPR / FTRV: their unit's result
			S_VEC: if (!DIVU && vec_done) begin res <= vec_res; done <= 1'b1; st <= S_IDLE; end
			// the leading one to bit 50: counted and shifted in one clock (there is room at the CPU's 73.6 MHz)
			S_LZ: begin
				nm <= rm << lz;
				ne <= re + 11'sd1 - 11'(lz);
				nst <= rst_k;
				st <= S_ROUND;
			end
			S_ROUND: begin
				logic [31:0] r32;
				if (sp) r32 = spec;
				else if (rm == 51'd0 && !rst_k) r32 = {1'b0, 31'd0};           // an exact zero sum: +0
				else if (er >= 11'sd255) r32 = {rs, 8'hff, 23'd0};
				else if (er <= 11'sd0) r32 = {rs, 31'd0};
				else r32 = {rs, er[7:0], mr[22:0]};
				if (DIVU && o == FSRRA && !ph) begin
					// the root is in r32: now 1.0 / it, as FDIV starts (b = 1.0, a = the root)
					fp_t A, B;
					A = unpack(r32); B = unpack(32'h3f80_0000);
					ph <= 1'b1; sp <= 1'b0; rst_k <= 1'b0;
					rs <= B.s ^ A.s;
					if (A.nan || B.nan || (A.zero && B.zero) || (A.inf && B.inf)) begin sp <= 1'b1; spec <= QNAN; end
					else if (B.inf || A.zero) begin sp <= 1'b1; spec <= {B.s ^ A.s, 8'hff, 23'd0}; end
					else if (A.inf || B.zero) begin sp <= 1'b1; spec <= {B.s ^ A.s, 31'd0}; end
					re <= 11'(B.e) - 11'(A.e) + 11'sd127;
					dq <= {30'd0, B.m};
					dd <= {1'b0, A.m};
					q <= 28'd0;
					it <= 6'd0;
					st <= S_DIV;
				end
				else begin
					res <= r32;
					done <= 1'b1;
					st <= S_IDLE;
				end
			end
			S_DONE: begin
				res <= spec;
				done <= 1'b1;
				st <= S_IDLE;
			end
			default: st <= S_IDLE;
		endcase

		if (rst || cancel) begin st <= S_IDLE; done <= 1'b0; end
	end

`ifdef VERILATOR
	// go's promise: what is presented now is what was latched (a pipeline's forwarding into the latch, checked in sim), for
	// the operands the operation uses (others may change: a write to a register it does not read)
	wire use_a = !(op == FSQRT || op == FSRRA || op == FLOAT);
	wire use_b = !(op == FTRC || op == FLOAT);
	always_ff @(posedge clk)
		if (!rst && !cancel && go_now && ((use_a && a_x != a) || (use_b && b_x != b) || (op == FMAC && c_x != c) ||
		                                  (op == FLOAT && i_l != i) || op_l != op))
			$fatal(1, "sh4_fpu: go with operands that changed (op %0d: a %08x/%08x b %08x/%08x c %08x/%08x i %08x/%08x)",
			       op, a_x, a, b_x, b, c_x, c, i_l, i);
`endif

endmodule
`default_nettype wire

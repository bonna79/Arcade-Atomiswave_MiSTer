// sh4_fvec.sv: the SH-4's FIPR and FTRV as the chip computes them (SH7091 / SH7750), bit for bit, pipelined.
//
// The chip has four truncated Booth radix-4 multipliers, an aligner per product, one four-input adder and one normalise
// and round stage (Hitachi US 6,038,582). Its exact behaviour was measured on a Dreamcast and published as a C model,
// sh4_fpu_approx.h, by Stefanos Kornilios Mitsis Poiitidis (skmp, MIT licence, ../ref/skmp_fpu; sim/sh4/tb_fpu.cpp checks
// this unit against it). Per product, rec = the recoded operand (FIPR: FVn; FTRV: the matrix element) and mul = the
// multiplicand (FIPR: FVm; FTRV: the vector element), their 24-bit significands:
//   - the array: partial-product rows of the low 18 bits' nine Booth digits cut below column 16 of the 48-bit product, a
//     negative row a one's complement without its hot one; rows 0-2 add a majority carry from column 15, rows 6-8 lose
//     the parity of their column-16 bits. Here that is the exact product P (a DSP block) minus E, what the cut rows
//     lose (each row's bits below column 16, and a one for each negative row), plus the two corrections; then 2^19 is
//     added and the low 20 bits dropped: a 28-bit product.
//   - a product with a zero (or denormal: FPSCR.DN = 1, as the games run) operand, or with ea + eb <= 75, adds nothing.
//   - the products are aligned to the largest exponent by truncating their magnitudes (no guard bits), added exactly,
//     and the sum rounded once: to nearest even, or towards zero (rz).
//   - a NaN operand, inf * 0, or infinities of both signs: the quiet NaN 0x7fbfffff; one infinity keeps its sign; two or
//     more of one sign take the sign of product 0 (whatever product 0 is); an exact zero sum is +0; a result below the
//     normal range is a zero of its sign; above it infinity (rz: the largest finite number).
// FPSCR's cause and flag fields are not written (as before: the games never read them).
//
// A row (one inner product) enters a clock; FIPR is one row, FTRV four (row r = XF[r + 4j] * FV[j], j = 0..3, XF in
// column-major order). The pipeline: S1 the operands taken apart, the Booth rows' lost bits added in pairs; S2 the DSP
// products, the largest exponent; S3 E summed; S4 the 28-bit products; S5 aligned; S6 added; S7 magnitude and leading
// one; S8 shifted to 24 bits with the rounding's facts; S9 rounded and the specials chosen. S5 and S6 are one stage
// since 2026-12-09 (from the 12-06 speed set: the products and their alignment in one clock). done comes with the last
// row's result: FIPR 9 clocks after start, FTRV 12.
`default_nettype none
module sh4_fvec (
	input  logic        clk,
	input  logic        rst,
	input  logic        start,          // one clock; the operands below hold until done
	input  logic        cancel,         // drops the operation (no done follows)
	input  logic        ftrv,           // 1: FTRV, 0: FIPR
	input  logic        rz,             // round towards zero (FPSCR.RM = 1)
	input  logic [127:0] fvn, fvm,      // FVn (FR n+0 in bits 31:0) and FVm
	input  logic [511:0] xmtrx,         // XF0-XF15 (XF0 in bits 31:0)
	output logic        busy,
	output logic        done,
	output logic [31:0] res,            // FIPR's result, FTRV's last row
	output logic [127:0] res4           // FTRV's four results (FR n+0 in bits 31:0), held until the next FTRV
);
	localparam int NS = 8;              // stages after the issue (S5 and S6 in one)

	// ---------------------------------------------------------------- issue: a row a clock
	logic        isu;                   // rows still to issue
	logic [1:0]  irow;
	logic        iftrv;
	logic        irz;
	wire         go_row = start || isu;
	// Whose the row is comes from isu (2026-12-23), not from start, which arrives late (a kill is in it): no operation
	// starts while another has rows to issue, and what goes in without go_row is dropped (v).
	wire  [1:0]  row_now = isu ? irow : 2'd0;
	wire         ftrv_now = isu ? iftrv : ftrv;
	always_ff @(posedge clk) begin
		if (rst || cancel) isu <= 1'b0;
		else if (start) begin isu <= ftrv; irow <= 2'd1; iftrv <= ftrv; irz <= rz; end
		else if (isu) begin irow <= irow + 2'd1; if (irow == 2'd3) isu <= 1'b0; end
	end
	wire         rz_now = isu ? irz : rz;
	// synthesis translate_off
	always_ff @(posedge clk) if (!rst && start && isu) $fatal(1, "sh4_fvec: a start with rows still to issue");
	// synthesis translate_on

	// ---------------------------------------------------------------- the stages' registers
	logic        v   [1:NS];
	logic [1:0]  row [1:NS];
	logic        rzs [1:NS];
	logic        last[1:NS];            // the operation's last row
	// S1: the operands
	logic [31:0] s1_a [0:3], s1_b [0:3];          // a: mul, b: rec
	// S2
	logic [23:0] s2_fa [0:3], s2_fb [0:3];
	logic [16:0] s2_e01 [0:3], s2_e23 [0:3], s2_e45 [0:3], s2_e67 [0:3];
	logic [16:0] s2_neg [0:3];           // a one for each negative row, at its column
	logic        s2_cp [0:3], s2_cm [0:3];        // the corrections: +2^16 (majority), -2^16 (parity)
	logic [8:0]  s2_pe [0:3];
	logic        s2_val [0:3], s2_sg [0:3];
	logic        s2_nan, s2_sign0;
	logic [2:0]  s2_pinf, s2_ninf;
	// S3
	logic [47:0] s3_P [0:3];
	logic [18:0] s3_ea [0:3];
	logic [17:0] s3_eb [0:3];
	logic        s3_cp [0:3], s3_cm [0:3];
	logic [8:0]  s3_pe [0:3], s3_emax;
	logic        s3_val [0:3], s3_sg [0:3];
	// S4
	logic [27:0] s4_hi [0:3];
	logic signed [1:0] s4_c [0:3];
	logic [8:0]  s4_d [0:3];
	// S5
	logic [27:0] s5_p [0:3];
	// S6
	logic [27:0] s6_x [0:3];
	// S7
	logic signed [30:0] s7_S;
	// S8
	logic [29:0] s8_M;
	logic [4:0]  s8_top;
	logic        s8_sign, s8_zero;
	// S9
	logic [23:0] s9_q;
	logic        s9_gt, s9_eq;
	logic signed [10:0] s9_e;
	logic        s9_sign, s9_zero;
	// carried from S2 on: the row's specials and the exponent
	logic        sp_nan  [3:NS];
	logic [1:0]  sp_inf  [3:NS];        // 0 none, 1 +inf, 2 -inf
	logic [8:0]  ex_max  [4:NS];

	// ---------------------------------------------------------------- S1: take the operands apart
	// the lane's operands: FIPR mul = FVm, rec = FVn; FTRV mul = FV, rec = XF[row + 4j]
	logic [31:0] i_a [0:3], i_b [0:3];
	always_comb
		for (int j = 0; j < 4; j++) begin
			i_a[j] = ftrv_now ? fvn[32 * j +: 32] : fvm[32 * j +: 32];
			i_b[j] = ftrv_now ? xmtrx[32 * (4 * j + int'(row_now)) +: 32] : fvn[32 * j +: 32];
		end

	// per lane, from s1_a / s1_b
	logic [23:0] l_fa [0:3], l_fb [0:3];
	logic [8:0]  l_pe [0:3];
	logic        l_val [0:3], l_nan [0:3], l_inf [0:3], l_neg [0:3];
	logic [16:0] l_e01 [0:3], l_e23 [0:3], l_e45 [0:3], l_e67 [0:3], l_ng [0:3];
	logic        l_cp [0:3], l_cm [0:3];
	always_comb
		for (int j = 0; j < 4; j++) begin
			logic [7:0]  ea, eb;
			logic        za, zb, ia, ib, na, nb;
			logic [18:0] bits;
			logic [24:0] mag;
			logic [24:0] R [0:8];
			logic [15:0] t [0:7];
			logic [1:0]  m15;
			logic        p16;
			ea = s1_a[j][30:23]; eb = s1_b[j][30:23];
			za = ea == 8'd0; zb = eb == 8'd0;                              // zeros and denormals (DN = 1)
			ia = ea == 8'hff && s1_a[j][22:0] == 23'd0; ib = eb == 8'hff && s1_b[j][22:0] == 23'd0;
			na = ea == 8'hff && s1_a[j][22:0] != 23'd0; nb = eb == 8'hff && s1_b[j][22:0] != 23'd0;
			l_neg[j] = s1_a[j][31] ^ s1_b[j][31];
			l_nan[j] = na || nb || (ia && zb) || (ib && za);
			l_inf[j] = !l_nan[j] && (ia || ib);
			l_pe[j]  = {1'b0, ea} + {1'b0, eb};
			l_val[j] = !l_nan[j] && !ia && !ib && !za && !zb && l_pe[j] > 9'd75;
			l_fa[j]  = {1'b1, s1_a[j][22:0]};
			l_fb[j]  = {1'b1, s1_b[j][22:0]};
			// the nine Booth digits of rec's low 18 bits (bit -1 = 0); row k = d * mul, a negative one as ~(|d| * mul)
			bits = {l_fb[j][17:0], 1'b0};
			l_ng[j] = 17'd0;
			for (int k = 0; k < 9; k++) begin
				logic b0, b1, b2, dn;
				b0 = bits[2 * k]; b1 = bits[2 * k + 1]; b2 = bits[2 * k + 2];
				dn = b2 && !(b0 && b1);                                  // d < 0
				mag = (b0 ^ b1) ? {1'b0, l_fa[j]} : (b0 && b1 && !b2) || (!b0 && !b1 && b2) ? {l_fa[j], 1'b0} : 25'd0;
				R[k] = dn ? ~mag : mag;
				if (dn) l_ng[j] = l_ng[j] | (17'd1 << (2 * k));
			end
			// what the cut loses: each row's bits below column 16 (row 8 has none)
			for (int k = 0; k < 8; k++) t[k] = 16'(R[k] << (2 * k));
			l_e01[j] = {1'b0, t[0]} + {1'b0, t[1]};
			l_e23[j] = {1'b0, t[2]} + {1'b0, t[3]};
			l_e45[j] = {1'b0, t[4]} + {1'b0, t[5]};
			l_e67[j] = {1'b0, t[6]} + {1'b0, t[7]};
			// rows 0-2: their column-15 bits' majority; rows 6-8: their column-16 bits' parity
			m15 = 2'(R[0][15]) + 2'(R[1][13]) + 2'(R[2][11]);
			p16 = R[6][4] ^ R[7][2] ^ R[8][0];
			l_cp[j] = m15 >= 2'd2;
			l_cm[j] = p16;
		end

	// ---------------------------------------------------------------- S2.. : the rest
	// S3: the largest exponent of the products that count (0 for the others, from S1), in a tree
	logic [8:0]  s2_pem [0:3];
	wire  [8:0]  pm01 = s2_pem[0] > s2_pem[1] ? s2_pem[0] : s2_pem[1];
	wire  [8:0]  pm23 = s2_pem[2] > s2_pem[3] ? s2_pem[2] : s2_pem[3];
	wire  [8:0]  emax2 = pm01 > pm23 ? pm01 : pm23;
	// S4: the 28-bit product: P + 2^19 + corrections - E, the low 20 bits dropped; P's low 20 bits with the adjustment
	// give a carry of -1, 0 or 1 into the high 28
	// S7: the sum's magnitude and its leading one
	logic [30:0] absS;
	logic [4:0]  topS;
	always_comb begin
		absS = s7_S[30] ? 31'(-s7_S) : 31'(s7_S);
		topS = 5'd0;
		for (int k = 0; k < 30; k++) if (absS[k]) topS = 5'(k);
	end
	// S8: to 24 bits: the sum shifted up until its top bit is bit 29, its top 24 bits; the 6 below them (all 0 where
	// top <= 23) are the bits shifted off, more than half or half (one shift, 2026-12-19, room: there were a shift down
	// by top - 23 with a mask and a compare for the bits off, and a shift up by 23 - top)
	logic [23:0] q8;
	logic        gt8, eq8;
	always_comb begin
		logic [29:0] n;
		n   = s8_M << (5'd29 - s8_top);
		q8  = n[29:6];
		gt8 = n[5] && |n[4:0];
		eq8 = n[5] && !(|n[4:0]);
	end
	// S9: rounded, the exponent, the specials
	logic [31:0] r9;
	always_comb begin
		logic [24:0] q;
		logic signed [10:0] e;
		q = {1'b0, s9_q} + {24'd0, !rzs[NS] && (s9_gt || (s9_eq && s9_q[0]))};
		e = s9_e;
		if (q[24]) begin q = q >> 1; e = e + 11'sd1; end
		if (sp_nan[NS]) r9 = 32'h7fbf_ffff;
		else if (sp_inf[NS] == 2'd1) r9 = 32'h7f80_0000;
		else if (sp_inf[NS] == 2'd2) r9 = 32'hff80_0000;
		else if (s9_zero) r9 = 32'd0;
		else if (e < 11'sd1) r9 = {s9_sign, 31'd0};
		else if (e >= 11'sd255) r9 = {s9_sign, rzs[NS] ? 31'h7f7f_ffff : 31'h7f80_0000};
		else r9 = {s9_sign, e[7:0], q[22:0]};
	end

	always_ff @(posedge clk) begin
		done <= 1'b0;
		// the valid bits and the row's place
		v[1] <= go_row; row[1] <= row_now; rzs[1] <= rz_now; last[1] <= !ftrv_now || row_now == 2'd3;
		for (int s = 2; s <= NS; s++) begin v[s] <= v[s - 1]; row[s] <= row[s - 1]; rzs[s] <= rzs[s - 1]; last[s] <= last[s - 1]; end
		// S1
		for (int j = 0; j < 4; j++) begin s1_a[j] <= i_a[j]; s1_b[j] <= i_b[j]; end
		// S2
		for (int j = 0; j < 4; j++) begin
			s2_fa[j] <= l_fa[j]; s2_fb[j] <= l_fb[j];
			s2_e01[j] <= l_e01[j]; s2_e23[j] <= l_e23[j]; s2_e45[j] <= l_e45[j]; s2_e67[j] <= l_e67[j];
			s2_neg[j] <= l_ng[j]; s2_cp[j] <= l_cp[j]; s2_cm[j] <= l_cm[j];
			s2_pe[j] <= l_pe[j]; s2_val[j] <= l_val[j]; s2_sg[j] <= l_neg[j];
			s2_pem[j] <= l_val[j] ? l_pe[j] : 9'd0;
		end
		begin
			logic [2:0] pi, ni;
			pi = 3'd0; ni = 3'd0;
			for (int j = 0; j < 4; j++) begin
				if (l_inf[j] && !l_neg[j]) pi = pi + 3'd1;
				if (l_inf[j] && l_neg[j]) ni = ni + 3'd1;
			end
			s2_nan <= l_nan[0] || l_nan[1] || l_nan[2] || l_nan[3];
			s2_pinf <= pi; s2_ninf <= ni;
			s2_sign0 <= s1_a[0][31] ^ s1_b[0][31];
		end
		// S3: the products (DSP blocks), E in two parts, the largest exponent
		for (int j = 0; j < 4; j++) begin
			s3_P[j]  <= s2_fb[j] * s2_fa[j];
			s3_ea[j] <= {2'd0, s2_e01[j]} + {2'd0, s2_e23[j]} + {2'd0, s2_e45[j]};
			s3_eb[j] <= {1'b0, s2_e67[j]} + {1'b0, s2_neg[j]};
			s3_cp[j] <= s2_cp[j]; s3_cm[j] <= s2_cm[j];
			s3_pe[j] <= s2_pe[j]; s3_val[j] <= s2_val[j]; s3_sg[j] <= s2_sg[j];
		end
		s3_emax <= emax2;
		sp_nan[3] <= s2_nan || (s2_pinf != 3'd0 && s2_ninf != 3'd0);
		sp_inf[3] <= (s2_pinf + s2_ninf >= 3'd2) ? (s2_sign0 ? 2'd2 : 2'd1) : (s2_pinf != 3'd0) ? 2'd1 : (s2_ninf != 3'd0) ? 2'd2 : 2'd0;
		// S4: P's low 20 bits plus 2^19 + corrections - E: the carry into the high 28; the alignment shifts
		for (int j = 0; j < 4; j++) begin
			logic signed [22:0] lo;
			lo = $signed({3'd0, s3_P[j][19:0]}) + 23'sd524288 + (s3_cp[j] ? 23'sd65536 : 23'sd0) - (s3_cm[j] ? 23'sd65536 : 23'sd0)
			     - $signed({4'd0, s3_ea[j]}) - $signed({5'd0, s3_eb[j]});
			s4_hi[j] <= s3_val[j] ? s3_P[j][47:20] : 28'd0;
			s4_c[j]  <= s3_val[j] ? 2'(lo >>> 20) : 2'sd0;
			s4_d[j]  <= s3_emax - s3_pe[j];
		end
		ex_max[4] <= s3_emax;
		// S5+S6, one stage: the 28-bit products, aligned by truncation (28 or more below the largest: gone)
		for (int j = 0; j < 4; j++) begin
			logic [27:0] p;
			p = s4_hi[j] + {{26{s4_c[j][1]}}, s4_c[j]};
			s6_x[j] <= (s4_d[j] >= 9'd28) ? 28'd0 : p >> s4_d[j][4:0];
		end
		// S7: the sum
		// (-x as ~x + 1: the four terms inverted where negative, and the number of them added, 2026-12-19, room: there
		// were four negations)
		s7_S <= ({3'd0, s6_x[0]} ^ {31{s6_sgq[0]}}) + ({3'd0, s6_x[1]} ^ {31{s6_sgq[1]}}) +
		        ({3'd0, s6_x[2]} ^ {31{s6_sgq[2]}}) + ({3'd0, s6_x[3]} ^ {31{s6_sgq[3]}}) +
		        31'(3'({2'd0, s6_sgq[0]} + {2'd0, s6_sgq[1]} + {2'd0, s6_sgq[2]} + {2'd0, s6_sgq[3]}));
		// S8
		s8_M <= absS[29:0]; s8_top <= topS; s8_sign <= s7_S[30]; s8_zero <= s7_S == 31'sd0;
		// S9: exponent = top + emax - 280 + 127
		s9_q <= q8; s9_gt <= gt8; s9_eq <= eq8;
		s9_e <= $signed({6'd0, s8_top}) + $signed({2'd0, ex_max[NS - 1]}) - 11'sd153;
		s9_sign <= s8_sign; s9_zero <= s8_zero;
		for (int s = 4; s <= NS; s++) begin sp_nan[s] <= sp_nan[s - 1]; sp_inf[s] <= sp_inf[s - 1]; end
		for (int s = 5; s <= NS; s++) ex_max[s] <= ex_max[s - 1];
		// out
		if (v[NS]) begin
			if (iftrv_o) res4[32 * row[NS] +: 32] <= r9;
			if (last[NS]) begin res <= r9; done <= 1'b1; end
		end
		if (rst || cancel) begin
			for (int s = 1; s <= NS; s++) v[s] <= 1'b0;
			done <= 1'b0;
		end
	end

	// the alignment's shifts and the signs, a stage on (S5 uses s4_d's copy)
	logic [8:0]  s4_dq [0:3];
	logic        s6_sgq [0:3];
	logic        sg4 [0:3], sg5 [0:3];
	always_ff @(posedge clk)
		for (int j = 0; j < 4; j++) begin
			s4_dq[j] <= s4_d[j];
			sg4[j] <= s3_sg[j]; s6_sgq[j] <= sg4[j];
		end
	// FTRV's rows land in res4; the operation's kind, held for its rows
	logic        iftrv_o;
	always_ff @(posedge clk) if (start) iftrv_o <= ftrv;

	assign busy = isu || v[1] || v[2] || v[3] || v[4] || v[5] || v[6] || v[7] || v[8];
endmodule
`default_nettype wire

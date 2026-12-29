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
// go to done: compares and FTRC 1; mul and float 2; add and sub 3; fmac 3, or 4 when the exponents leave the order open; div 8 (multipliers: below); sqrt 30; from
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
// next FTRV. Clocks, at most: fsrra 39, fipr 10, ftrv 13 (sim/sh4/tb_fpu.cpp checks them all).
// Division (2026-12-12; it took two quotient bits a clock, 17 clocks): the 28 quotient bits q = (mb << 27) / ma and
// the remainder are the same as the restoring division's, found with multipliers: a reciprocal of ma from a table
// (10 bits), two Goldschmidt steps on the quotient (n * x, then twice n += n * d, d the divisor's distance from one,
// squared for the second), which leaves q within one of the true quotient; then the remainder mb << 27 - q * ma
// (its low 27 bits) says which way to move it, and whether anything is left (the sticky bit). work/fdiv/fdivm.c is
// this arithmetic in C against integer division.
// DIVU (2026-12-05): a unit for FDIV, FSQRT and FSRRA only (int_pipe.sv's divider, beside the main unit, which then
// leaves those three out): the other operations' work is not built in it.
module sh4_fpu #(parameter bit DIVU = 1'b0) (
	input  logic        clk,
	input  logic        rst,
	input  logic        start,
	input  logic        ego,            // start at once in the clock the operation before is rounded (st S_ROUND): it is independent
	input  logic        go,             // start at once, from the operands latched in the clock before
	input  logic        cancel,
	input  logic [3:0]  op,
	input  logic        op_vec, op_tr,  // with start: op is FIPR or FTRV; FTRV. Early (2026-12-28): op itself is chosen late
	input  logic [31:0] a, b, c, i,
	input  logic        byp_a, byp_b, byp_c,  // take that operand from res (the last result) instead of the latch
	input  logic [127:0] fvn, fvm,      // FIPR / FTRV: FVn (FR n+0 in bits 31:0) and FVm
	input  logic [511:0] xmtrx,         // FTRV: XF0-XF15 (XF0 in bits 31:0)
	output logic        busy,
	output logic        soon,           // done, with its one result in res, in the next clock (unless cancelled)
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
	typedef enum logic [4:0] { S_IDLE, S_START, S_ALIGN, S_SUM, S_NORM, S_LZ, S_SHIFT, S_ROUND, S_DIV, S_DIV2, S_DIV3, S_DIV4, S_DIV5, S_DIV0, S_SQRT, S_DONE,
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
	logic [50:0] xm, ym;
	logic [5:0]  sh;                    // xe - ye, 51 at most: registered with them (2026-12-22)
	function automatic logic [5:0] sat51(input logic signed [10:0] d);
		sat51 = d > 11'sd51 ? 6'd51 : d[5:0];
	endfunction
	// division and square root
	logic [5:0]  it;
	logic [23:0] dq;                    // the dividend's significand mb
	logic [27:0] q;
	logic [24:0] dd;                    // divisor (ma)
	logic [9:0]  dx;                    // its reciprocal from the table, 2^9 / (ma / 2^24) (a memory's output)
	logic [33:0] dpn;                   // mb * x: the quotient's first value, scaled 2^33
	logic signed [25:0] ddl;            // 2^33 - ma * x: how far the divisor times x is from one
	logic [34:0] dn2;                   // the quotient after the first step
	logic [17:0] de2;                   // ddl squared, scaled 2^34
	logic signed [26:0] drr;            // mb << 27 - q * ma, before q is moved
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
		.clk(clk), .rst(rst), .start(start && st == S_IDLE && op_vec), .cancel(cancel),
		.ftrv(op_tr), .rz(1'b0), .fvn(fvn), .fvm(fvm), .xmtrx(xmtrx),
		.busy(), .done(vec_done), .res(vec_res), .res4(res4)
	);
	end else begin : g_novec
	assign vec_done = 1'b0; assign vec_res = 32'd0; assign res4 = 128'd0;
	end endgenerate

	// synthesis translate_off
	always_ff @(posedge clk) if (!DIVU && !rst && start && !cancel && (op_vec != (op == FIPR || op == FTRV) || (op_vec && op_tr != (op == FTRV))))
		$fatal(1, "sh4_fpu: op_vec or op_tr is not the operation's");
	// synthesis translate_on

	assign busy = st != S_IDLE;
	assign soon = (st == S_ROUND && !(DIVU && o == FSRRA && !ph)) || st == S_DONE;

	// division's reciprocal table: addressed in every clock by the divisor an operation starting now has (FSRRA's
	// second half: by its root, a clock after the rounding), read in the next
	// round(2^18 / (256 + i + 0.5)), i = the divisor's eight significand bits under the leading one; generated
	// (work/fdiv/ed1.py; work/fdiv/fdivm.c makes the same)
	function automatic logic [9:0] fdiv_recip(input logic [7:0] i);
		case (i)
			8'd0: return 10'd1022; 8'd1: return 10'd1018; 8'd2: return 10'd1014; 8'd3: return 10'd1010;
			8'd4: return 10'd1006; 8'd5: return 10'd1002; 8'd6: return 10'd999; 8'd7: return 10'd995;
			8'd8: return 10'd991; 8'd9: return 10'd987; 8'd10: return 10'd984; 8'd11: return 10'd980;
			8'd12: return 10'd976; 8'd13: return 10'd973; 8'd14: return 10'd969; 8'd15: return 10'd966;
			8'd16: return 10'd962; 8'd17: return 10'd958; 8'd18: return 10'd955; 8'd19: return 10'd952;
			8'd20: return 10'd948; 8'd21: return 10'd945; 8'd22: return 10'd941; 8'd23: return 10'd938;
			8'd24: return 10'd935; 8'd25: return 10'd931; 8'd26: return 10'd928; 8'd27: return 10'd925;
			8'd28: return 10'd921; 8'd29: return 10'd918; 8'd30: return 10'd915; 8'd31: return 10'd912;
			8'd32: return 10'd909; 8'd33: return 10'd906; 8'd34: return 10'd902; 8'd35: return 10'd899;
			8'd36: return 10'd896; 8'd37: return 10'd893; 8'd38: return 10'd890; 8'd39: return 10'd887;
			8'd40: return 10'd884; 8'd41: return 10'd881; 8'd42: return 10'd878; 8'd43: return 10'd875;
			8'd44: return 10'd872; 8'd45: return 10'd869; 8'd46: return 10'd867; 8'd47: return 10'd864;
			8'd48: return 10'd861; 8'd49: return 10'd858; 8'd50: return 10'd855; 8'd51: return 10'd853;
			8'd52: return 10'd850; 8'd53: return 10'd847; 8'd54: return 10'd844; 8'd55: return 10'd842;
			8'd56: return 10'd839; 8'd57: return 10'd836; 8'd58: return 10'd834; 8'd59: return 10'd831;
			8'd60: return 10'd828; 8'd61: return 10'd826; 8'd62: return 10'd823; 8'd63: return 10'd820;
			8'd64: return 10'd818; 8'd65: return 10'd815; 8'd66: return 10'd813; 8'd67: return 10'd810;
			8'd68: return 10'd808; 8'd69: return 10'd805; 8'd70: return 10'd803; 8'd71: return 10'd800;
			8'd72: return 10'd798; 8'd73: return 10'd796; 8'd74: return 10'd793; 8'd75: return 10'd791;
			8'd76: return 10'd788; 8'd77: return 10'd786; 8'd78: return 10'd784; 8'd79: return 10'd781;
			8'd80: return 10'd779; 8'd81: return 10'd777; 8'd82: return 10'd774; 8'd83: return 10'd772;
			8'd84: return 10'd770; 8'd85: return 10'd768; 8'd86: return 10'd765; 8'd87: return 10'd763;
			8'd88: return 10'd761; 8'd89: return 10'd759; 8'd90: return 10'd757; 8'd91: return 10'd754;
			8'd92: return 10'd752; 8'd93: return 10'd750; 8'd94: return 10'd748; 8'd95: return 10'd746;
			8'd96: return 10'd744; 8'd97: return 10'd742; 8'd98: return 10'd739; 8'd99: return 10'd737;
			8'd100: return 10'd735; 8'd101: return 10'd733; 8'd102: return 10'd731; 8'd103: return 10'd729;
			8'd104: return 10'd727; 8'd105: return 10'd725; 8'd106: return 10'd723; 8'd107: return 10'd721;
			8'd108: return 10'd719; 8'd109: return 10'd717; 8'd110: return 10'd715; 8'd111: return 10'd713;
			8'd112: return 10'd711; 8'd113: return 10'd709; 8'd114: return 10'd708; 8'd115: return 10'd706;
			8'd116: return 10'd704; 8'd117: return 10'd702; 8'd118: return 10'd700; 8'd119: return 10'd698;
			8'd120: return 10'd696; 8'd121: return 10'd694; 8'd122: return 10'd693; 8'd123: return 10'd691;
			8'd124: return 10'd689; 8'd125: return 10'd687; 8'd126: return 10'd685; 8'd127: return 10'd684;
			8'd128: return 10'd682; 8'd129: return 10'd680; 8'd130: return 10'd678; 8'd131: return 10'd677;
			8'd132: return 10'd675; 8'd133: return 10'd673; 8'd134: return 10'd671; 8'd135: return 10'd670;
			8'd136: return 10'd668; 8'd137: return 10'd666; 8'd138: return 10'd664; 8'd139: return 10'd663;
			8'd140: return 10'd661; 8'd141: return 10'd659; 8'd142: return 10'd658; 8'd143: return 10'd656;
			8'd144: return 10'd655; 8'd145: return 10'd653; 8'd146: return 10'd651; 8'd147: return 10'd650;
			8'd148: return 10'd648; 8'd149: return 10'd646; 8'd150: return 10'd645; 8'd151: return 10'd643;
			8'd152: return 10'd642; 8'd153: return 10'd640; 8'd154: return 10'd639; 8'd155: return 10'd637;
			8'd156: return 10'd636; 8'd157: return 10'd634; 8'd158: return 10'd632; 8'd159: return 10'd631;
			8'd160: return 10'd629; 8'd161: return 10'd628; 8'd162: return 10'd626; 8'd163: return 10'd625;
			8'd164: return 10'd623; 8'd165: return 10'd622; 8'd166: return 10'd620; 8'd167: return 10'd619;
			8'd168: return 10'd618; 8'd169: return 10'd616; 8'd170: return 10'd615; 8'd171: return 10'd613;
			8'd172: return 10'd612; 8'd173: return 10'd610; 8'd174: return 10'd609; 8'd175: return 10'd608;
			8'd176: return 10'd606; 8'd177: return 10'd605; 8'd178: return 10'd603; 8'd179: return 10'd602;
			8'd180: return 10'd601; 8'd181: return 10'd599; 8'd182: return 10'd598; 8'd183: return 10'd596;
			8'd184: return 10'd595; 8'd185: return 10'd594; 8'd186: return 10'd592; 8'd187: return 10'd591;
			8'd188: return 10'd590; 8'd189: return 10'd588; 8'd190: return 10'd587; 8'd191: return 10'd586;
			8'd192: return 10'd584; 8'd193: return 10'd583; 8'd194: return 10'd582; 8'd195: return 10'd581;
			8'd196: return 10'd579; 8'd197: return 10'd578; 8'd198: return 10'd577; 8'd199: return 10'd576;
			8'd200: return 10'd574; 8'd201: return 10'd573; 8'd202: return 10'd572; 8'd203: return 10'd570;
			8'd204: return 10'd569; 8'd205: return 10'd568; 8'd206: return 10'd567; 8'd207: return 10'd566;
			8'd208: return 10'd564; 8'd209: return 10'd563; 8'd210: return 10'd562; 8'd211: return 10'd561;
			8'd212: return 10'd560; 8'd213: return 10'd558; 8'd214: return 10'd557; 8'd215: return 10'd556;
			8'd216: return 10'd555; 8'd217: return 10'd554; 8'd218: return 10'd552; 8'd219: return 10'd551;
			8'd220: return 10'd550; 8'd221: return 10'd549; 8'd222: return 10'd548; 8'd223: return 10'd547;
			8'd224: return 10'd546; 8'd225: return 10'd544; 8'd226: return 10'd543; 8'd227: return 10'd542;
			8'd228: return 10'd541; 8'd229: return 10'd540; 8'd230: return 10'd539; 8'd231: return 10'd538;
			8'd232: return 10'd537; 8'd233: return 10'd536; 8'd234: return 10'd534; 8'd235: return 10'd533;
			8'd236: return 10'd532; 8'd237: return 10'd531; 8'd238: return 10'd530; 8'd239: return 10'd529;
			8'd240: return 10'd528; 8'd241: return 10'd527; 8'd242: return 10'd526; 8'd243: return 10'd525;
			8'd244: return 10'd524; 8'd245: return 10'd523; 8'd246: return 10'd522; 8'd247: return 10'd521;
			8'd248: return 10'd520; 8'd249: return 10'd519; 8'd250: return 10'd518; 8'd251: return 10'd517;
			8'd252: return 10'd516; 8'd253: return 10'd515; 8'd254: return 10'd514; 8'd255: return 10'd513;
		endcase
	endfunction
	generate if (DIVU) begin : g_dtab
		always_ff @(posedge clk) dx <= fdiv_recip(st == S_DIV0 ? dd[22:15] : a_x[22:15]);
	end else begin : g_nodtab
		assign dx = 10'd0;
	end endgenerate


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

	// ---------------------------------------------------------------- add and multiply-add: the two terms, the larger first
	// (2026-12-26, out of the sequence: the product's top bit comes last of all, off the multiplier. It enters the last
	// LUT of each register here, over what was made for both its values; and the multiplier takes the significands with
	// their leading one always there, a zero operand or not: with a zero factor the result is sp's.) These registers are
	// loaded in every clock and read in the one or two after an add or a multiply-add starts.
	wire  [23:0] a_m = {1'b1, a_x[22:0]};
	wire  [23:0] c_m = {1'b1, c_x[22:0]};
	wire         b_z = b_x[30:23] == 8'd0;
	wire  [47:0] pr  = 48'(c_m) * 48'(a_m);                               // c * a, exact: its leading one at bit 47 or 46
	wire  signed [10:0] pe0 = 11'(c_x[30:23]) + 11'(a_x[30:23]) - 11'sd127;  // its exponent with bit 47 clear, and set
	wire  signed [10:0] pe1 = 11'(c_x[30:23]) + 11'(a_x[30:23]) - 11'sd126;
	wire  signed [10:0] be  = 11'(b_x[30:23]);
	wire  signed [10:0] ae  = 11'(a_x[30:23]);
	wire         t_sum = st == S_SUM;                                     // FMAC's second clock: swap if need be
	wire         t_add = !t_sum && (op_l == FADD || op_l == FSUB);
	wire         t_mac = !t_sum && !(op_l == FADD || op_l == FSUB);
	wire         swp   = ye > xe || (ye == xe && ym > xm);                // exponents signed: a tiny product's is below 0
	wire         b_ge  = b_x[30:0] >= a_x[30:0];
	wire         as_x  = a_x[31] ^ (op_l == FSUB);
	wire         ps_x  = c_x[31] ^ a_x[31];
	wire         b_gt  = !b_z && be > pe1;                                // b above the product whatever its top bit
	// the product's place: with its leading one at bit 49, as b's (the two then compare by exponent and magnitude,
	// and the sum's carry fits); x_p and y_p say which term it is, x_o and y_o are the term that is something else
	wire         x_p = t_mac && !b_gt, y_p = t_mac && b_gt;
	wire  [50:0] pm  = pr[47] ? {1'b0, pr, 2'd0} : {1'b0, pr[46:0], 3'd0};
	wire  [50:0] x_o = t_sum ? (swp ? ym : xm) : {1'b0, (t_add && !b_ge) ? a_m : {1'b1, b_x[22:0]}, 26'd0};
	wire  [50:0] y_o = t_sum ? (swp ? xm : ym) :
	                           {1'b0, (t_add && b_ge) ? a_m : ({1'b1, b_x[22:0]} & {24{!b_z}}), 26'd0};
	wire  signed [10:0] xe_o = t_sum ? (swp ? ye : xe) : (t_add && !b_ge) ? ae : be;
	wire  signed [10:0] ye_o = t_sum ? (swp ? xe : ye) : (t_add && b_ge) ? ae : b_z ? -11'sd512 : be;
	wire  [5:0]  sh_o = t_sum ? {5'd0, xe[0] ^ ye[0]} :                   // (S_SUM: only with exponents equal or one apart)
	                    be >= ae ? sat51(be - ae) : sat51(ae - be);
	wire  [5:0]  sh_0 = !t_mac ? sh_o : b_z ? 6'd51 : b_gt ? sat51(be - pe0) : sat51(pe0 - be);
	wire  [5:0]  sh_1 = !t_mac ? sh_o : b_z ? 6'd51 : b_gt ? sat51(be - pe1) : sat51(pe1 - be);
	generate if (!DIVU) begin : g_terms
	always_ff @(posedge clk) begin
		xm <= x_p ? pm : x_o;
		ym <= y_p ? pm : y_o;
		xe <= x_p ? (pr[47] ? pe1 : pe0) : xe_o;
		ye <= y_p ? (pr[47] ? pe1 : pe0) : ye_o;
		sh <= pr[47] ? sh_1 : sh_0;
		xs <= t_sum ? (swp ? ys : xs) : t_add ? (b_ge ? b_x[31] : as_x) : (b_gt ? b_x[31] : ps_x);
		ys <= t_sum ? (swp ? xs : ys) : t_add ? (b_ge ? as_x : b_x[31]) : (b_gt ? ps_x : b_x[31]);
	end
	end else begin : g_noterms
	assign xm = 51'd0; assign ym = 51'd0; assign xe = 11'sd0; assign ye = 11'sd0; assign sh = 6'd0; assign xs = 1'b0; assign ys = 1'b0;
	end endgenerate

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
			// S_START's work runs in the idle clocks too, on the latched operands (its registers are free then);
			// it takes effect when the state moves on: from S_START, or from S_IDLE with go
			if (st == S_IDLE || st == S_START || (!DIVU && st == S_ROUND))
				begin
					fp_t A, B, C;
					A = unpack(a_x); B = unpack(b_x); C = unpack(c_x);
					o <= op_l;
					sp <= 1'b0; rst_k <= 1'b0; t <= 1'b0;
					case (op_k)
						// (each operation only in the unit that does it: op_k is never the others' there, but synthesis cannot
						// see that, and built both units with every operation, 2026-12-19, room)
						FADD, FSUB: if (!DIVU) begin
							logic as_;
							as_ = A.s ^ (op_l == FSUB);
							if (A.nan || B.nan || (A.inf && B.inf && as_ != B.s)) begin sp <= 1'b1; spec <= QNAN; end
							else if (B.inf) begin sp <= 1'b1; spec <= {B.s, 8'hff, 23'd0}; end
							else if (A.inf) begin sp <= 1'b1; spec <= {as_, 8'hff, 23'd0}; end
							else if (A.zero && B.zero) begin sp <= 1'b1; spec <= {as_ & B.s, 31'd0}; end
							else if (A.zero) begin sp <= 1'b1; spec <= {B.s, b_x[30:0]}; end
							else if (B.zero) begin sp <= 1'b1; spec <= {as_, a_x[30:0]}; end
							// (the two terms, the larger magnitude first: below)
							nx = S_ALIGN;
						end
						FMUL, FMAC: if (!DIVU) begin
							logic ps;
							ps = C.s ^ A.s;
							if (op_l == FMUL) begin
								ps = B.s ^ A.s;
								if (A.nan || B.nan || (A.inf && B.zero) || (B.inf && A.zero)) begin sp <= 1'b1; spec <= QNAN; end
								else if (A.inf || B.inf) begin sp <= 1'b1; spec <= {ps, 8'hff, 23'd0}; end
								else if (A.zero || B.zero) begin sp <= 1'b1; spec <= {ps, 31'd0}; end
								rs <= ps; re <= 11'(B.e) + 11'(A.e) - 11'sd127;
								rm <= {48'({1'b1, b_x[22:0]}) * 48'(a_m), 3'd0};     // (a zero operand: sp says the result)
								nx = S_LZ;
							end else begin
								// c * a + b: the product exact, then the sum, rounded once
								if (A.nan || B.nan || C.nan || (A.inf && C.zero) || (C.inf && A.zero) ||
								    ((A.inf || C.inf) && B.inf && ps != B.s)) begin sp <= 1'b1; spec <= QNAN; end
								else if (A.inf || C.inf) begin sp <= 1'b1; spec <= {ps, 8'hff, 23'd0}; end
								else if (B.inf) begin sp <= 1'b1; spec <= {B.s, 8'hff, 23'd0}; end
								else if ((A.zero || C.zero) && B.zero) begin sp <= 1'b1; spec <= {ps & B.s, 31'd0}; end
								else if (A.zero || C.zero) begin sp <= 1'b1; spec <= {B.s, b_x[30:0]}; end
								// (the two terms: below. The exponents say which is larger, or S_SUM orders them first)
								nx = (b_z || b_gt || pe0 > be) ? S_ALIGN : S_SUM;
							end
						end
						FDIV: if (DIVU) begin
							rs <= B.s ^ A.s;
							if (A.nan || B.nan || (A.zero && B.zero) || (A.inf && B.inf)) begin sp <= 1'b1; spec <= QNAN; end
							else if (B.inf || A.zero) begin sp <= 1'b1; spec <= {B.s ^ A.s, 8'hff, 23'd0}; end
							else if (A.inf || B.zero) begin sp <= 1'b1; spec <= {B.s ^ A.s, 31'd0}; end
							re <= 11'(B.e) - 11'(A.e) + 11'sd127;
							dq <= B.m;
							dd <= {1'b0, A.m};
							q <= 28'd0;
							it <= 6'd0;
							nx = S_DIV;
						end
						FIPR, FTRV: if (!DIVU) nx = S_VEC;        // sh4_fvec started in this clock
						FSQRT, FSRRA: if (DIVU) begin      // FSRRA: the root first (ph 0), then 1 / it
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
						FLOAT: if (!DIVU) begin
							logic [31:0] mag;
							mag = i_l[31] ? 32'(-i_l) : i_l;
							rs <= i_l[31];
							re <= 11'sd157;
							rm <= {mag, 19'd0};
							if (i_l == 32'd0) begin sp <= 1'b1; spec <= 32'd0; end
							nx = S_LZ;
						end
						FTRC: if (!DIVU) begin
							logic [31:0] v;
							v = 32'd0;
							if (A.nan) v = 32'h8000_0000;
							else if (A.zero || A.e < 8'd127) v = 32'd0;
							else if (A.e >= 8'd158) v = A.s ? 32'h8000_0000 : 32'h7fff_ffff;
							else begin
								// (one shifter, 2026-12-17, room: A.m at bits 30..7 moved down 157 - e, 0 to 30 places)
								v = {1'b0, A.m, 7'd0} >> 5'(8'd157 - A.e);
								if (A.s) v = -v;
							end
							sp <= 1'b1; spec <= v;
							nx = S_DONE;
						end
						FCMPEQ, FCMPGT: if (!DIVU) begin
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
					else if (start && st == S_IDLE) st <= (op == FIPR || op == FTRV) ? S_VEC : S_START;
				end
		case (st)
			S_IDLE, S_START: ;
			// FMAC: put the larger term first
			S_SUM: if (!DIVU) begin
				st <= S_ALIGN;                      // (the swap: below)
			end
			// align the smaller term (bits shifted out jam into its last bit) and add or subtract, in one clock (2026-12-22; two before)
			S_ALIGN: if (!DIVU) begin
				// xm's bit 0 is always 0 (24 or 48 bits of significand above it), so the sum's is the aligned term's,
				// and a subtraction borrows from bit 1 just when that is 1: one adder, of the bits above
				logic [50:0] hi;
				logic        lost, ya0, sub;
				hi = ym >> sh;
				lost = 1'b0;
				for (int k = 0; k < 51; k++) lost = lost | (ym[k] && 6'(k) < sh);
				ya0 = hi[0] | lost;
				sub = ys != xs;
				rm <= {xm[50:1] + (hi[50:1] ^ {50{sub}}) + 50'(sub && !ya0), ya0};
				rs <= xs; re <= xe;
				st <= S_LZ;
			end
			// division (the header): the table's word is here in S_DIV (its address went in the clock before)
			S_DIV0: if (DIVU) st <= S_DIV;      // FSRRA's second half: the table's address is its root, in dd
			S_DIV: if (DIVU) begin
				logic [33:0] pd;
				dpn <= 34'(dq) * 34'(dx);
				pd = 34'(dd[23:0]) * 34'(dx);
				ddl <= 26'(34'h2_0000_0000 - pd);
				st <= S_DIV2;
			end
			S_DIV2: if (DIVU) begin
				logic signed [50:0] pr;
				logic signed [51:0] sq2;
				pr = $signed({1'b0, dpn[33:10]}) * ddl;
				dn2 <= 35'($signed({2'b00, dpn}) + 36'(pr >>> 23));
				sq2 = ddl * ddl;
				de2 <= sq2[49:32];
				st <= S_DIV3;
			end
			S_DIV3: if (DIVU) begin
				logic [44:0] pr;
				logic [34:0] n3;
				pr = 45'(dn2[34:8]) * 45'(de2);
				n3 = dn2 + 35'(pr[44:26]);
				q <= n3[33:6];
				st <= S_DIV4;
			end
			S_DIV4: if (DIVU) begin
				logic [50:0] pr;
				pr = 51'(q[26:0]) * 51'(dd[23:0]);
				drr <= -$signed(pr[26:0]);
				st <= S_DIV5;
			end
			S_DIV5: if (DIVU) begin
				// q is the quotient, or one off: the remainder is then below zero or not below the divisor
				// (not below the divisor: the sign of drr - dd, which cannot overflow while drr is not below zero;
				// 2026-12-19, room: there was a compare beside it)
				logic [27:0] qa;
				logic signed [26:0] ra, rs;
				qa = q; ra = drr;
				rs = drr - $signed({2'b00, dd});
				if (drr[26]) begin qa = q - 28'd1; ra = drr + $signed({2'b00, dd}); end
				else if (!rs[26]) begin qa = q + 28'd1; ra = rs; end
				rm <= {1'b0, qa, 22'd0};
				rst_k <= ra != 27'sd0;
				st <= S_LZ;
			end
			S_SQRT: if (DIVU) begin
				// restoring square root, a root bit a clock: 27 bits of sqrt(N)
				// (rr >= tt from the borrow of rr - tt, 2026-12-19, room: there was a compare beside it)
				logic [28:0] rr, tt;
				logic [29:0] rd;
				rr = {srem[26:0], sr[53:52]};
				tt = {sq, 2'b01};
				rd = {1'b0, rr} - {1'b0, tt};
				if (!rd[29]) begin srem <= rd[28:0]; sq <= {sq[25:0], 1'b1}; end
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
			// (the divider's quotient or root has its leading one at bit 49 or 48: a quotient of two normal mantissas
			// is above 0.5 and below 2, a root's is at 49; everything else is a special value, sp. Two places to
			// shift by instead of 51, 2026-12-17, room; checked below in simulation)
			S_LZ: begin
				nm <= DIVU ? (rm[49] ? rm << 1 : rm << 2) : rm << lz;
				ne <= re + 11'sd1 - (DIVU ? (rm[49] ? 11'sd1 : 11'sd2) : 11'(lz));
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
					dq <= B.m;
					dd <= {1'b0, A.m};
					q <= 28'd0;
					it <= 6'd0;
					st <= S_DIV0;
				end
				else begin
					res <= r32;
					done <= 1'b1;
					st <= (!DIVU && ego) ? nx : S_IDLE;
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
		if (!rst && !cancel && (go_now || ego) && ((use_a && a_x != a) || (use_b && b_x != b) || (op == FMAC && c_x != c) ||
		                                  (op == FLOAT && i_l != i) || op_l != op))
			$fatal(1, "sh4_fpu: go with operands that changed (op %0d: a %08x/%08x b %08x/%08x c %08x/%08x i %08x/%08x)",
			       op, a_x, a, b_x, b, c_x, c, i_l, i);
	// the divider's normalising (S_LZ): its leading one is at bit 49 or 48 unless the result is a special value
	always_ff @(posedge clk)
		if (DIVU && !rst && !cancel && st == S_LZ && !sp && !rm[49] && !rm[48])
			$fatal(1, "sh4_fpu: the divider's result has its leading one below bit 48 (op %0d, rm %013x)", o, rm);
`endif

endmodule
`default_nettype wire

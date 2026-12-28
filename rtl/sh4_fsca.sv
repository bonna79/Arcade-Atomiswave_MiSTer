// sh4_fsca.sv: the sine table that FSCA reads (int_pipe.sv: two longword loads at physical 0x18000000 + 4 * i, i =
// FPUL[15:0] for the sine and (FPUL + 0x4000) & 0xFFFF for the cosine), computed beside the core on the CPU's clock:
// sin(i * 2pi / 65536) as a single-precision float, from a quarter-wave table of 1024 entries (fsca_quarter.hex,
// tools/sh4_fsca/mkquarter.py) and a linear step between entries, rounded to nearest. Within about 2^-21 of the sine
// (the chip's own FSCA is within about 2^-22; Flycast's measured table is not shipped). sin(0x8000 + j) = -sin(j), so
// sin(0x8000) is -0, as the chip's table has it.
// It was fsca_unit.sv, a register device of aw_bus.sv behind the clock crossing: each of the two loads cost the CPU 21
// clocks at 115.7 MHz (tb_bus). Here the first is answered ten clocks after it is taken, and the cosine, computed right
// behind the sine, is kept: the second load has it the next clock. (It is in c_r the clock after the sine's answer comes
// up, and a load cannot come before that answer is taken.) Only the address decides what is answered: a load that is
// not the cosine of the last sine starts again.
`default_nettype none
module sh4_fsca (
	input  wire         clk,
	input  wire         rst_n,
	input  wire         req,            // a load taken (none is while busy)
	input  wire  [15:0] i,
	output logic        busy,           // its answer is owed
	output logic        valid,          // ... and up, until taken
	output logic [31:0] rdata,
	input  wire         take
);
	(* ramstyle = "M10K" *) logic [30:0] tq [0:1023];
	initial $readmemh("fsca_quarter.hex", tq);

	localparam int N = 8;               // the steps from the angle folded to the float
	logic [N:0]  sv, cv;                // where the sine and the cosine of the pair in hand are
	logic [15:0] iq;                    // the angle asked for a clock ago, whatever it was for (2026-12-28: the compare
	                                    // below was on ia's enable, behind the cache's request)
	logic [15:0] ia;                    // the sine's angle, from iq as its first step takes that
	logic        cok;                   // there has been one: c_r is its cosine once it is answered
	logic [31:0] c_r;                   // the cosine

	wire         is_c = cok && i == {ia[15:14] + 2'd1, ia[13:0]};
	// 0: the angle folded into 0..0x4000
	wire  [15:0] i0 = cv[0] ? {ia[15:14] + 2'd1, ia[13:0]} : iq;
	logic [14:0] x1;
	logic        n1;
	// 1: the entry and the next
	logic [9:0]  k2, l2;
	logic        o2, n2;                // the entry is the quarter's end: 1.0 (as the next one it reads as entry 0, 0.0:
	                                    // the same in d4's 22 bits, 1.0 being 2^30)
	logic [3:0]  f2;
	// 2: the table
	logic [30:0] q0, q1;
	logic        o3, n3;
	logic [3:0]  f3;
	// 3: the step
	logic [30:0] t4;
	logic [21:0] d4;                    // (2^30 * pi / 2048 at most)
	logic        n4;
	logic [3:0]  f4;
	wire  [30:0] t3 = o3 ? 31'h4000_0000 : q0;
	// 4: its part
	logic [30:0] t5;
	logic [25:0] m5;
	logic        n5;
	// 5: the value
	logic [30:0] v6;
	logic        n6;
	// 6, 7: normalized
	logic [30:0] v7, v8;
	logic [4:0]  z7, z8;                // the places shifted
	logic        n7, n8;
	logic [30:0] a6, b6, a7, b7;
	logic [4:0]  za, zb;
	always_comb
	begin
		za[4] = v6[30:15] == '0;   a6 = za[4] ? {v6[14:0], 16'd0} : v6;
		za[3] = a6[30:23] == '0;   b6 = za[3] ? {a6[22:0], 8'd0} : a6;
		za[2:0] = 3'd0;
		zb[4:3] = z7[4:3];
		zb[2] = v7[30:27] == '0;   a7 = zb[2] ? {v7[26:0], 4'd0} : v7;
		zb[1] = a7[30:29] == '0;   b7 = zb[1] ? {a7[28:0], 2'd0} : a7;
		zb[0] = !b7[30];
	end
	// 8: rounded
	wire  [23:0] mr = {1'b0, v8[29:7]} + {23'd0, v8[6]};
	wire  [7:0]  e8 = 8'd127 - {3'd0, z8} + {7'd0, mr[23]};
	wire  [31:0] r8 = v8[30] ? {n8, e8, mr[22:0]} : {n8, 31'd0};

	always_ff @(posedge clk)
	begin
		x1 <= i0[14] ? 15'h4000 - {1'b0, i0[13:0]} : {1'b0, i0[13:0]};
		n1 <= i0[15];
		k2 <= x1[13:4]; l2 <= x1[13:4] + 10'd1; f2 <= x1[3:0]; n2 <= n1;
		o2 <= x1[14];
		q0 <= tq[k2]; q1 <= tq[l2]; o3 <= o2; f3 <= f2; n3 <= n2;
		t4 <= t3; d4 <= 22'(q1 - t3); f4 <= f3; n4 <= n3;
		t5 <= t4; m5 <= d4 * f4; n5 <= n4;
		v6 <= t5 + {9'd0, m5[25:4]}; n6 <= n5;
		v7 <= b6; z7 <= za; n7 <= n6;
		v8 <= zb[0] ? {b7[29:0], 1'b0} : b7; z8 <= zb; n8 <= n7;
	end
	always_ff @(posedge clk or negedge rst_n)
		if (!rst_n)
		begin
			sv <= '0; cv <= '0; cok <= 1'b0; busy <= 1'b0; valid <= 1'b0;
		end
		else
		begin
			sv <= {sv[N-1:0], 1'b0};
			cv <= {cv[N-1:0], sv[0]};
			if (valid && take) begin valid <= 1'b0; busy <= 1'b0; end
			if (sv[N]) valid <= 1'b1;
			if (req)
			begin
				busy <= 1'b1;
				if (is_c) valid <= 1'b1;
				else begin sv[0] <= 1'b1; cok <= 1'b1; end
			end
		end
	always_ff @(posedge clk)
	begin
		iq <= i;
		if (sv[0]) ia <= iq;
		if (cv[N]) c_r <= r8;
		if (!valid) rdata <= sv[N] ? r8 : c_r;
	end
	// synthesis translate_off
	always_ff @(posedge clk) if (rst_n && req && sv[0]) $fatal(1, "sh4_fsca: a load right behind another");
	// synthesis translate_on
endmodule
`default_nettype wire

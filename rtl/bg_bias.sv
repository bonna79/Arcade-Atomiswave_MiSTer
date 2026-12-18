// bg_bias.sv: the background plane's depth as Flycast's FillBGP makes it: max(ISP_BACKGND_D - 1e-6, 1e-11) in single
// precision, rounded to nearest even. Four clocks from `go` to `done` and one more for each place the difference is
// normalized by (at most 30); for a positive normal D larger than 1e-6 an exact subtraction, +infinity stays, anything
// else (zero, negative, smaller, denormal, NaN) gives 1e-11. (A sky drawn at exactly the background's depth is hidden
// without the bias: Samurai Shodown VI.)
`default_nettype none
module bg_bias (
	input  logic        clk,
	input  logic        go,
	input  logic [31:0] d,
	output logic        done,
	output logic [31:0] q
);
	localparam logic [31:0] B = 32'h3586_37BD;      // 1e-6
	localparam logic [31:0] MIN = 32'h2D2F_EBFF;    // 1e-11
	logic        s_sub, s_nrm, s_rnd, s_done;
	logic        big;                               // D > 1e-6, positive and normal
	logic        inf;
	logic [7:0]  ea;
	logic [26:0] ma, mb;                            // 1.m with guard, round, sticky
	logic [26:0] df;
	logic [4:0]  lz;
	always_ff @(posedge clk)
	begin
		s_sub <= go;
		s_rnd <= 1'b0;
		s_done <= s_rnd;
		done <= s_done;
		// 1: align
		if (go)
		begin
			logic [7:0] sh;
			logic [49:0] w;
			big <= !d[31] && d[30:23] != 8'd0 && d[30:23] != 8'hFF && d[30:0] > B[30:0];
			ea <= d[30:23];
			inf <= d == 32'h7F80_0000;
			ma <= {1'b1, d[22:0], 3'b000};
			sh = d[30:23] - B[30:23];
			w = {1'b1, B[22:0], 26'd0} >> ((sh > 8'd30) ? 8'd30 : sh);
			mb <= {w[49:24], |w[23:0]};
		end
		// 2: subtract
		if (s_sub) begin df <= ma - mb; lz <= 5'd0; s_nrm <= 1'b1; end
		// 3: normalize, a place a clock until bit 26 is set (26 places for a zero difference); lz: the places. (It was a
		// leading-zero count and a 27-bit shifter in one clock, 2026-12-17, room: once a STARTRENDER, the clocks do not
		// matter; a difference with bit 26 set, the usual one, takes the four clocks as before.)
		else if (s_nrm)
		begin
			if (df[26] || lz == 5'd26) begin s_nrm <= 1'b0; s_rnd <= 1'b1; end
			else begin df <= {df[25:0], 1'b0}; lz <= lz + 5'd1; end
		end
		// 4: round to nearest even, and the floor at 1e-11 (df normalized: the same as df << lz before)
		if (s_rnd)
		begin
			logic [26:0] n;
			logic [23:0] m;
			logic [8:0]  e;
			logic        rnd;
			n = df;
			rnd = n[2] && (n[1] || n[0] || n[3]);
			m = {1'b0, n[25:3]} + {23'd0, rnd};
			e = {1'b0, ea} - {4'd0, lz} + {8'd0, m[23]};
			if (inf) q <= 32'h7F80_0000;
			else if (!big || df == 27'd0 || e[8] || e == 9'd0) q <= MIN;
			else
			begin
				logic [31:0] r;
				r = {1'b0, e[7:0], m[22:0]};
				q <= (r < MIN) ? MIN : r;
			end
		end
	end
endmodule
`default_nettype wire

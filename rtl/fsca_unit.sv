// fsca_unit.sv: the sine table that FSCA reads (rtl/sh4/int_pipe.sv: two longword loads at physical 0x18000000 + 4 * i,
// i = FPUL[15:0] for the sine and (FPUL + 0x4000) & 0xFFFF for the cosine), computed: sin(i * 2pi / 65536) as a single-
// precision float, from a quarter-wave table of 1024 entries (fsca_quarter.hex, tools/sh4_fsca/mkquarter.py) and a
// linear step between entries, rounded to nearest. Within about 2^-21 of the sine (the chip's own FSCA is within
// about 2^-22; Flycast's measured table is not shipped). sin(0x8000 + j) = -sin(j), so sin(0x8000) is -0, as the chip's
// table has it. A register device of aw_bus.sv: a read strobe, the answer six clocks later.
// Not in the core since 2026-12-23: sh4_fsca.sv does this beside the CPU. The benches keep it (tb_bus.cpp's register
// device, and what sh4_fsca.sv is compared with: sim/sh4/run_fsca.sh).
`default_nettype none
module fsca_unit (
	input  logic        clk,
	input  logic        rst,
	input  logic        req,
	input  logic [28:0] addr,
	output logic        ack,
	output logic [31:0] rdata
);
	(* ramstyle = "M10K" *) logic [30:0] tq [0:1023];
	initial $readmemh("fsca_quarter.hex", tq);

	logic [5:0]  ph;                    // the steps: read T[k], read T[k+1], take T[k+1], interpolate, normalize, round
	logic [4:0]  np;                    // the leading one's position
	logic [30:0] nm;                    // the value shifted to it
	logic [14:0] x;                     // the angle folded into 0..0x4000
	logic        neg;
	logic [30:0] t0, t1, q;
	logic [30:0] v;

	wire [15:0] i = addr[17:2];
	wire [10:0] kk = x[14:4];

	always_ff @(posedge clk)
	begin
		ack <= 1'b0;
		ph <= {ph[4:0], 1'b0};
		if (req)
		begin
			x <= i[14] ? 15'h4000 - {1'b0, i[13:0]} : {1'b0, i[13:0]};
			neg <= i[15];
			ph <= 6'b000001;
		end
		// T[k] (k = 1024 only at the quarter: 1.0)
		q <= tq[ph[0] ? kk[9:0] : kk[9:0] + 10'd1];
		if (ph[1]) t0 <= (kk == 11'd1024) ? 31'h4000_0000 : q;
		if (ph[2]) t1 <= (kk >= 11'd1023) ? 31'h4000_0000 : q;
		if (ph[3]) v <= t0 + 31'((({1'b0, t1} - {1'b0, t0}) * x[3:0]) >> 4);
		if (ph[4])
		begin
			logic [4:0] p;
			p = 5'd0;
			for (int b = 0; b < 31; b++) if (v[b]) p = 5'(b);
			np <= p;
			nm <= v << (5'd30 - p);
		end
		if (ph[5])
		begin
			logic [23:0] mr;
			logic [7:0]  e;
			mr = {1'b0, nm[29:7]} + {23'd0, nm[6]};
			e = 8'd97 + {3'd0, np} + {7'd0, mr[23]};
			rdata <= (v == 31'd0) ? {neg, 31'd0} : {neg, e, mr[22:0]};
			ack <= 1'b1;
		end
		if (rst) begin ph <= '0; ack <= 1'b0; end
	end
endmodule
`default_nettype wire

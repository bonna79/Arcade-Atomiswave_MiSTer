// cpu_clk.sv: the SH-4's clock, fixed at 115.71 MHz (810 MHz over 7, pll/pll_cpu.v's outclk_3). Until 2026-12-13 it was
// chosen in the OSD among four (73.64, 90, 101.25, 115.71 MHz) through a multiplexer in logic and a clock enable, and
// timing analysis signed the CPU off at 73.64 MHz only; now the one clock goes straight to the clock network and
// Atomiswave.sdc analyses (and the fitter places for) the true 115.71 MHz. `busy` is up until the PLL has locked and a
// millisecond more (the machine's reset is kept until it is down). `pclk_num`: the timers' Pphi tick is pclk_num / 81
// of the CPU's clocks (5 x the divider: 50 MHz of 810 / 7).
`default_nettype none
module cpu_clk (
	input  logic       clk_50,
	output logic       clk_cpu,
	output logic       busy,        // the clock is not up yet (this clock's)
	output logic [7:0] pclk_num
);
	wire locked;
	pll_cpu u_pll (.refclk(clk_50), .rst(1'b0), .outclk_0(), .outclk_1(), .outclk_2(), .outclk_3(clk_cpu),
		.locked(locked));

	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) logic lk_s1, lk_s2;
	logic [16:0] cnt = '0;
	logic        up = 1'b0;
	always_ff @(posedge clk_50)
	begin
		lk_s1 <= locked; lk_s2 <= lk_s1;
		if (!lk_s2) begin cnt <= '0; up <= 1'b0; end
		else if (!up) begin cnt <= cnt + 17'd1; if (cnt[16]) up <= 1'b1; end
	end
	assign busy = !up;
	assign pclk_num = 8'd35;
endmodule
`default_nettype wire

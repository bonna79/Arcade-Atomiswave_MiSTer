// PLL (from gaelco3d-mister, the same owner): 50 MHz reference in, the 81 MHz machine clock and the 27 MHz video clock
// out (pll_0002.v).
`timescale 1 ps / 1 ps
module pll (
		input  wire  refclk,   //  refclk.clk
		input  wire  rst,      //   reset.reset
		output wire  outclk_0, // outclk0.clk   81 MHz, the machine (the SH-4's clock: cpu_clk.sv)
		output wire  outclk_1, // outclk1.clk   27 MHz, the video (CLK_VIDEO)
		output wire  locked    //  locked.export
	);

	pll_0002 pll_inst (
		.refclk   (refclk),
		.rst      (rst),
		.outclk_0 (outclk_0),
		.outclk_1 (outclk_1),
		.locked   (locked)
	);

endmodule

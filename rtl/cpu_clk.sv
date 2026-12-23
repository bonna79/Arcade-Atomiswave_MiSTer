// cpu_clk.sv: the SH-4's clock, chosen in the OSD. A PLL of its own (pll/pll_cpu.v: VCO 1250 MHz) makes all four clocks
// at once, 1250 MHz over 17 (73.53 MHz, what timing analysis signs off), 12 (104.17), 11 (113.64) and 10 (125); one of them
// is picked while the machine is held in reset. Everything above 73.53 MHz runs the CPU faster than the analysis
// guarantees (docs/core.md); which a board takes is found by trying, and the choice is kept per game with the OSD's
// other settings. (Until 2026-12-02 the PLL had one output whose divider was rewritten through MiSTer's PLL
// reconfiguration block, sys/pll_cfg: about 600 ALMs, and the chip was full.)
//
// The pick goes through a multiplexer in logic and the clock control block's enable (cyclonev_clkena, which takes its
// enable on the clock's falling edge, so the clock stops and starts whole): the sequencer, on the 50 MHz reference,
// stops the clock, waits, switches, waits, and starts it again, with `busy` up all the while and a millisecond more
// (the machine's reset is kept until it is down). The constraints (Atomiswave.sdc) make the four clocks exclusive and
// analyse only 73.53 MHz's paths, as before. `pclk_num`: the timers' Pphi tick is pclk_num / 25 of the CPU's clocks
// (the divider: 50 MHz of 1250 / divider). A trial build's clocks (2026-12-23); the others have 73.64, 90, 101.25 and
// 115.71 MHz, 810 MHz over 11, 9, 8 and 7.
`default_nettype none
module cpu_clk (
	input  logic       clk_50,
	input  logic [1:0] sel,         // 0 73.53 (the default), 1 104.17, 2 113.64, 3 125 MHz (any clock: two flip-flops)
	input  logic       hold,        // the machine is held in reset (another clock: through two flip-flops)
	output logic       clk_cpu,
	output logic       busy,        // setting a clock (this clock's)
	output logic [7:0] pclk_num     // (this clock's; it changes only while busy)
);
	function automatic logic [4:0] div_of(input logic [1:0] s);
		case (s)
			2'd0:    return 5'd17;
			2'd1:    return 5'd12;
			2'd2:    return 5'd11;
			default: return 5'd10;
		endcase
	endfunction

	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) logic [1:0] sel_s1, sel_s2;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) logic hold_s1, hold_s2;
	logic        locked, lk_s1, lk_s2;
	always_ff @(posedge clk_50)
	begin
		sel_s1 <= sel; sel_s2 <= sel_s1;
		hold_s1 <= hold; hold_s2 <= hold_s1;
		lk_s1 <= locked; lk_s2 <= lk_s1;
	end

	wire c0, c1, c2, c3;
	pll_cpu u_pll (.refclk(clk_50), .rst(1'b0), .outclk_0(c0), .outclk_1(c1), .outclk_2(c2), .outclk_3(c3),
		.locked(locked));

	typedef enum logic [2:0] { S_START, S_IDLE, S_OFF, S_SW, S_ON } st_t;
	st_t         st = S_START;
	logic [1:0]  cs = 2'd0;             // the clock in use
	logic        ena = 1'b0;
	logic [16:0] cnt = '0;
	wire         cm = (cs == 2'd0) ? c0 : (cs == 2'd1) ? c1 : (cs == 2'd2) ? c2 : c3;
	cyclonev_clkena #(.clock_type("Auto"), .ena_register_mode("falling edge")) u_ena (.inclk(cm), .ena(ena),
		.outclk(clk_cpu), .enaout());

	assign busy = (st != S_IDLE);
	assign pclk_num = 8'(div_of(cs));
	always_ff @(posedge clk_50)
	begin
		cnt <= cnt + 17'd1;
		case (st)
			S_START:                        // at power-on: 73.53 MHz once the PLL has locked
				if (!lk_s2) cnt <= '0;
				else if (cnt[6]) begin ena <= 1'b1; cnt <= '0; st <= S_ON; end
			S_IDLE:
				if (hold_s2 && sel_s2 != cs) begin ena <= 1'b0; cnt <= '0; st <= S_OFF; end
			S_OFF:                          // stopped (the enable is taken on a falling edge, 14 ns at most)
				if (cnt[6]) begin cs <= sel_s2; cnt <= '0; st <= S_SW; end
			S_SW:                           // switched: the multiplexer's output settles
				if (cnt[6]) begin ena <= 1'b1; cnt <= '0; st <= S_ON; end
			S_ON:                           // running: a millisecond more before the machine starts
				if (cnt[16]) st <= S_IDLE;
			default: st <= S_IDLE;
		endcase
	end
endmodule
`default_nettype wire

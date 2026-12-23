derive_pll_clocks
derive_clock_uncertainty

# the SH-4's clock (cpu_clk.sv: one of its PLL's four outputs, picked from the OSD at reset) and the machine's (the main
# PLL's 81 MHz) meet only through cpu_bridge.sv's dual-clock FIFOs and synchronizers
set_clock_groups -asynchronous \
	-group [get_clocks {*u_cpuclk*divclk}] \
	-group [get_clocks {*pll_inst|altera_pll_i*general[0]*divclk}]

# cpu_clk.sv's four clocks (1250 MHz over 17, 12, 11 and 10) are never on at once: only 73.5 MHz's paths (output 0) are
# analysed, as when the PLL was compiled at 73.6 MHz and reconfigured; the switch's select and enable change only while
# the clock is stopped
set_clock_groups -exclusive \
	-group [get_clocks {*u_cpuclk*general[0]*divclk}] \
	-group [get_clocks {*u_cpuclk*general[1]*divclk}] \
	-group [get_clocks {*u_cpuclk*general[2]*divclk}] \
	-group [get_clocks {*u_cpuclk*general[3]*divclk}]
set_false_path -from [get_clocks {*u_cpuclk*general[1]*divclk *u_cpuclk*general[2]*divclk *u_cpuclk*general[3]*divclk}]
set_false_path -to [get_clocks {*u_cpuclk*general[1]*divclk *u_cpuclk*general[2]*divclk *u_cpuclk*general[3]*divclk}]
set_false_path -from [get_registers {*u_cpuclk|cs[*] *u_cpuclk|ena}]

# cpu_clk.sv's choice and the machine's hold cross into the 50 MHz reference's clock, its busy and the timers' ratio out
# of it, each through two flip-flops (the values change only while the machine is held)
set_false_path -to [get_registers {*u_cpuclk|sel_s1[*] *u_cpuclk|hold_s1 *u_cpuclk|lk_s1}]
set_false_path -to [get_registers {*ccb_s[0]}]
set_false_path -to [get_registers {*u_bridge|pclk_s1[*]}]

# (A trial build: up to 125 MHz, 1250 MHz over 10, analysed at 73.5 MHz, 13.600 ns. What follows is the other builds'.)
# The CPU runs at up to 115.7 MHz (the OSD's choice, divider 7 of 810 MHz: 8.642 ns), but only its 73.6 MHz clock is
# analysed (divider 11: 13.580 ns): timing analysis signs the CPU off at 73.6 MHz, and whether a placement runs at 115.7 MHz is
# found on a MiSTer (each release is run at 115.7 MHz on every game first). Constraining the CPU's paths for 115.7 MHz
# (a setup uncertainty of 4.938 ns on its clock) made no visible difference on the board, so the release is built without it:
#   set_clock_uncertainty -setup -add -from [get_clocks {*u_cpuclk*divclk}] -to [get_clocks {*u_cpuclk*divclk}] 4.938

# (This trial: 2.5 ns, not 0.5, on the CPU's clock, for shorter CPU paths at 125 MHz.)
# The fitter is told both clocks are tighter than they are (setup uncertainty 0.5 ns on the CPU's 73.6 MHz, 0.15 ns on
# the machine's 81 MHz (0.25 ns for the release 20261213); quartus_fit only, so the timing analysis still signs off at the
# true clocks): placements then meet timing more often with the chip 93-95% full. Every build since 2026-12-03 is made so,
# the release 20261218 (build 20261217b) with SEED 22.
if {$::quartus(nameofexecutable) == "quartus_fit"} {
	set_clock_uncertainty -setup -add -from [get_clocks {*u_cpuclk*general[0]*divclk}] -to [get_clocks {*u_cpuclk*general[0]*divclk}] 2.5
	set_clock_uncertainty -setup -add -from [get_clocks {*pll_inst|altera_pll_i*general[0]*divclk}] -to [get_clocks {*pll_inst|altera_pll_i*general[0]*divclk}] 0.15
}

derive_pll_clocks
derive_clock_uncertainty

# the SH-4's clock (cpu_clk.sv: its PLL's outclk_3, 115.71 MHz) and the machine's (the main
# PLL's 81 MHz) meet only through cpu_bridge.sv's dual-clock FIFOs and synchronizers
set_clock_groups -asynchronous \
	-group [get_clocks {*u_cpuclk*divclk}] \
	-group [get_clocks {*pll_inst|altera_pll_i*general[0]*divclk}]

# cpu_clk.sv: the CPU runs on its PLL's outclk_3 only (115.71 MHz, 8.642 ns), analysed at that frequency; outputs
# 0-2 drive nothing

# cpu_clk.sv's lock crosses into the 50 MHz reference's clock, its busy and the timers' ratio out of it, each through two
# flip-flops (the values change only while the machine is held)
set_false_path -to [get_registers {*u_cpuclk|lk_s1}]
set_false_path -to [get_registers {*ccb_s[0]}]
set_false_path -to [get_registers {*u_bridge|pclk_s1[*]}]

# The fitter is told both clocks are tighter than they are (setup uncertainty 0.15 ns on the machine's 81 MHz; the CPU's
# 115.7 MHz, far from met, gets none; quartus_fit only, so the timing analysis still signs off at the true clocks): placements then
# meet timing more often with the chip 93-95% full. Every build since 2026-12-03 is made so, the release with SEED 6.
if {$::quartus(nameofexecutable) == "quartus_fit"} {
	set_clock_uncertainty -setup -add -from [get_clocks {*pll_inst|altera_pll_i*general[0]*divclk}] -to [get_clocks {*pll_inst|altera_pll_i*general[0]*divclk}] 0.15
}

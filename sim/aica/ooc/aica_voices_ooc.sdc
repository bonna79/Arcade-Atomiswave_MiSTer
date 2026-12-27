# 81 MHz: the 2D core's clock (the ARM itself runs slower through ce)
create_clock -name clk -period 12.345 [get_ports clk]
derive_clock_uncertainty
set_false_path -from [get_ports {rst_n si}]
set_false_path -to [get_ports so]

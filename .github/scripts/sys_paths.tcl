# The system clock's (81 MHz) worst setup paths with every node (the summary annotation gives from -> to alone; to see
# where a chain goes, through which modules, these go to the reports branch). The slow 100C corner, where they fail.
project_open Atomiswave
create_timing_netlist
read_sdc
set_operating_conditions [lindex [get_available_operating_conditions] 0]
update_timing_netlist
set sys [get_clocks {*pll|pll_inst*general[0]*divclk}]
set f output_files/sys_paths.txt
report_timing -setup -from_clock $sys -to_clock $sys -npaths 16 -nworst 1 -detail full_path -file $f
# the chains watched: the texture request flag, the video memory copy's follower, the sound RAM's address, the render done count, the lane RAM's address
foreach to {{*u_tex|tx_req_q*} {*vw_addr*} {*u_sndram|sd_a*} {*rdcnt*} {*u_tex|*g_lane*}} {
	catch {report_timing -setup -from_clock $sys -to_clock $sys -to [get_registers $to] -npaths 2 -nworst 1 -detail full_path -append -file $f}
}
delete_timing_netlist
project_close

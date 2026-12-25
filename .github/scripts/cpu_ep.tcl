# Every failing CPU endpoint at 115.71 MHz (slow 100C corner) with its worst slack and the path's start point, one per
# line, sorted by name: two seeds' lists can be compared line by line (output_files/cpu_ep.txt).
project_open Atomiswave
create_timing_netlist
read_sdc
set cpu [get_clocks {*u_cpuclk*general[0]*divclk}]
set_clock_uncertainty -setup -add -from $cpu -to $cpu 4.958
set_operating_conditions 7_slow_1100mv_100c
update_timing_netlist
set out [open "output_files/cpu_ep.txt" w]
set rows {}
foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -npaths 200000 -nworst 1 -less_than_slack 0.0] {
	set f [get_node_info -name [get_path_info $p -from]]; set t [get_node_info -name [get_path_info $p -to]]
	regsub {^.*cpu_core:u_core\|} $f "" f; regsub {^.*cpu_core:u_core\|} $t "" t
	regsub -all {[a-z_0-9]+:} $f "" f; regsub -all {[a-z_0-9]+:} $t "" t
	lappend rows [format "%s\t%.3f\t%s" $t [get_path_info $p -slack] $f]
}
foreach r [lsort $rows] { puts $out $r }
close $out
delete_timing_netlist
project_close

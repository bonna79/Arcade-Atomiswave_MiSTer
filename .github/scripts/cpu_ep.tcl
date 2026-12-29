# Every failing CPU endpoint at 115.71 MHz (slow 100C corner) with its worst slack and the path's start point, one per
# line, sorted by name: two seeds' lists can be compared line by line (output_files/cpu_ep.txt).
project_open Atomiswave
create_timing_netlist
read_sdc
set cpu [get_clocks {*u_cpuclk*general[0]*divclk}]
set_clock_uncertainty -setup -add -from $cpu -to $cpu 3.951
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
# the 400 worst, one per endpoint, node by node: arrival, increment, node
set out [open "output_files/cpu_nodes.txt" w]
foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -npaths 400 -nworst 1 -less_than_slack 0.0] {
	puts $out [format "== %.3f skew %.3f" [get_path_info $p -slack] [get_path_info $p -clock_skew]]
	foreach_in_collection pt [get_path_info $p -arrival_points] {
		set node [get_point_info $pt -node]
		if {$node eq ""} continue
		set n [get_node_info -name $node]
		if {[regexp {(cin|cout|sumin|sharein|shareout)$} $n]} continue
		regsub {^.*u_core\|} $n "" n
		regsub {^emu\|u_sys\|} $n "" n
		puts $out [format "%.3f %+.3f %s" [get_point_info $pt -total] [get_point_info $pt -incremental_delay] $n]
	}
}
close $out
delete_timing_netlist
project_close

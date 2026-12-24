# Timing of the SH-4 at 115.71 MHz (the OSD's fastest clock): the release analyses the CPU only at 73.64 MHz; this
# adds Atomiswave.sdc's commented 4.938 ns setup uncertainty (4.691 here: 13.333 - 8.642 ns; a trial build's 120 MHz is 0.309 ns more) to the CPU's clock, as if constrained
# at 115.71 MHz, and lists per corner the worst slack, the failing endpoints, where they are and the worst paths.
project_open Atomiswave
create_timing_netlist
read_sdc
set cpu [get_clocks {*u_cpuclk*general[0]*divclk}]
set_clock_uncertainty -setup -add -from $cpu -to $cpu 4.691
update_timing_netlist
set out [open "output_files/cpu_115.txt" w]
foreach oc [get_available_operating_conditions] {
	set_operating_conditions $oc
	update_timing_netlist
	set n 0; set tns 0.0; set worst 999.0
	array unset grp
	foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -npaths 100000 -nworst 1 -less_than_slack 0.0] {
		set s [get_path_info $p -slack]
		incr n; set tns [expr {$tns + $s}]; if {$s < $worst} {set worst $s}
		set to [get_node_info -name [get_path_info $p -to]]
		set parts [split $to "|"]
		set key [join [lrange $parts 3 [expr {min(5, [llength $parts] - 2)}]] "|"]
		regsub -all {[a-z_0-9]+:} $key "" key
		if {![info exists grp($key)]} {set grp($key) 0}
		incr grp($key)
	}
	puts $out [format "== %s: %d failing endpoints, worst %.3f ns, TNS %.1f ns" $oc $n $worst $tns]
	set pairs {}
	foreach k [array names grp] { lappend pairs [list $k $grp($k)] }
	foreach kv [lsort -index 1 -integer -decreasing $pairs] { puts $out "  [lindex $kv 1] [lindex $kv 0]" }
	if {$n > 0} {
		puts $out "  worst paths (slack, data delay, from -> to):"
		foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -npaths 8 -nworst 1] {
			set f [get_node_info -name [get_path_info $p -from]]; set t [get_node_info -name [get_path_info $p -to]]
			regsub {^.*cpu_core:u_core\|} $f "" f; regsub {^.*cpu_core:u_core\|} $t "" t
			puts $out [format "  %.3f %.3f %s -> %s" [get_path_info $p -slack] [get_path_info $p -data_delay] $f $t]
		}
	}
}
# The same summary at 101.25 MHz (9.877 ns: 3.703 ns of added uncertainty), the OSD's middle clock: the first target.
set_clock_uncertainty -setup -add -from $cpu -to $cpu 3.456
update_timing_netlist
foreach oc [get_available_operating_conditions] {
	set_operating_conditions $oc
	update_timing_netlist
	set n 0; set tns 0.0; set worst 999.0
	foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -npaths 100000 -nworst 1 -less_than_slack 0.0] {
		set s [get_path_info $p -slack]
		incr n; set tns [expr {$tns + $s}]; if {$s < $worst} {set worst $s}
	}
	puts $out [format "== 101 MHz %s: %d failing endpoints, worst %.3f ns, TNS %.1f ns" $oc $n $worst $tns]
}
close $out
delete_timing_netlist
project_close

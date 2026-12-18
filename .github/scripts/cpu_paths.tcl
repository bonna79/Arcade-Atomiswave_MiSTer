# Where the SH-4's failing paths at 115.71 MHz go through (slow 100C corner): which cells appear in the most failing
# paths (the shared late signals), and the worst path into each big block, cell by cell. Written to
# output_files/cpu_paths.txt; the workflow makes annotations of it.
project_open Atomiswave
create_timing_netlist
read_sdc
set cpu [get_clocks {*u_cpuclk*general[3]*divclk}]
if {[get_collection_size [get_registers -nowarn {*u_cpuclk|cs[*]}]] > 0} {
	set cpu [get_clocks {*u_cpuclk*general[0]*divclk}]
	set_clock_uncertainty -setup -add -from $cpu -to $cpu 4.938
}
update_timing_netlist
set oc [lindex [get_available_operating_conditions] 0]
set_operating_conditions $oc
update_timing_netlist
set out [open "output_files/cpu_paths.txt" w]

proc short {n} {
	regsub {^.*cpu_core:u_core\|} $n "" n
	regsub {^.*sh4_cpu:u_cpu\|} $n "" n
	regsub -all {[a-zA-Z_0-9]+:} $n "" n
	return $n
}
# a cell's name without its port/LUT suffix, so the same signal's cells count together
proc sig {n} {
	set n [short $n]
	regsub {~[0-9]+$} $n "" n
	regsub {\|(combout|dataa|datab|datac|datad|datae|dataf|q|d|ena|sclr|portadataout.*|portbdataout.*)$} $n "" n
	return $n
}

# 1. the cells most failing paths pass through (up to 20000 paths, worst first, one per endpoint)
array set cnt {}
set np 0
foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -npaths 20000 -nworst 1 -less_than_slack 0.0] {
	incr np
	array unset seen
	foreach_in_collection pt [get_path_info $p -arrival_points] {
		set node [get_point_info $pt -node]
		if {$node eq ""} continue
		set s [sig [get_node_info -name $node]]
		if {[info exists seen($s)]} continue
		set seen($s) 1
		if {![info exists cnt($s)]} {set cnt($s) 0}
		incr cnt($s)
	}
}
puts $out "== shared: of $np failing paths ($oc), the signals most of them pass through"
set pairs {}
foreach k [array names cnt] { lappend pairs [list $k $cnt($k)] }
set i 0
foreach kv [lsort -index 1 -integer -decreasing $pairs] {
	puts $out [format "  %6d %s" [lindex $kv 1] [lindex $kv 0]]
	if {[incr i] >= 60} break
}

# 2. the worst path into each block, cell by cell (total arrival, incremental, cell)
proc chain {out title pat cpu} {
	set k [get_keepers -nowarn $pat]
	if {[get_collection_size $k] == 0} { puts $out "== $title: no keepers"; return }
	foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -to $k -npaths 1 -nworst 1] {
		puts $out [format "== %s: slack %.3f, data delay %.3f" $title [get_path_info $p -slack] [get_path_info $p -data_delay]]
		puts $out "  from [short [get_node_info -name [get_path_info $p -from]]]"
		set last ""
		foreach_in_collection pt [get_path_info $p -arrival_points] {
			set node [get_point_info $pt -node]
			if {$node eq ""} continue
			set s [sig [get_node_info -name $node]]
			if {$s eq $last} continue
			if {[regexp {\|(cin|cout)$} $s]} continue
			set last $s
			puts $out [format "  %6.3f %+6.3f %s" [get_point_info $pt -total] [get_point_info $pt -incremental_delay] $s]
		}
		puts $out "  to   [short [get_node_info -name [get_path_info $p -to]]]"
	}
}
# the worst path out of a group of registers, the same way
proc chainf {out title pat cpu} {
	set k [get_keepers -nowarn $pat]
	if {[get_collection_size $k] == 0} { puts $out "== $title: no keepers"; return }
	foreach_in_collection p [get_timing_paths -setup -from_clock $cpu -to_clock $cpu -from $k -npaths 1 -nworst 1] {
		puts $out [format "== %s: slack %.3f, data delay %.3f" $title [get_path_info $p -slack] [get_path_info $p -data_delay]]
		puts $out "  to   [short [get_node_info -name [get_path_info $p -to]]]"
		set last ""
		foreach_in_collection pt [get_path_info $p -arrival_points] {
			set node [get_point_info $pt -node]
			if {$node eq ""} continue
			set s [sig [get_node_info -name $node]]
			if {$s eq $last} continue
			if {[regexp {\|(cin|cout)$} $s]} continue
			set last $s
			puts $out [format "  %6.3f %+6.3f %s" [get_point_info $pt -total] [get_point_info $pt -incremental_delay] $s]
		}
	}
}
chain $out "T flag (r_t)" {*int_pipe:u_int_pipe|r_t} $cpu
chainf $out "from FPSCR" {*int_pipe:u_int_pipe|fpscr_r[*]} $cpu
chainf $out "from oc_tag" {*u_cache|*u_oc_tag*} $cpu
chain $out "FPR (FP registers)" {*u_int_pipe|sh4_fpr:u_fpr*} $cpu
chain $out "int_pipe" {*cpu_core:u_core|int_pipe:u_int_pipe|*} $cpu
chain $out "periph" {*sh4_cpu:u_cpu|sh4_periph:u_periph*} $cpu
chain $out "ic_data" {*u_cache|*u_ic_data*} $cpu
chain $out "fpu" {*u_int_pipe|sh4_fpu:u_fpu*} $cpu
chain $out "oc data RAM d0o" {*u_d0o*} $cpu
chain $out "cache" {*cpu_core:u_core|sh4_cache:g_cache.u_cache|*} $cpu
chain $out "mac_dsp" {*u_mac_dsp*} $cpu
close $out
delete_timing_netlist
project_close

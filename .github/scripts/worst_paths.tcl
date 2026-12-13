# Lists the worst setup paths of every operating corner (read by the workflow, shown as an annotation).
project_open Atomiswave
create_timing_netlist
read_sdc
update_timing_netlist
set out [open "output_files/worst_paths.txt" w]
foreach oc [get_available_operating_conditions] {
	set_operating_conditions $oc
	update_timing_netlist
	puts $out "== $oc"
	foreach_in_collection p [get_timing_paths -setup -npaths 12 -nworst 1] {
		puts $out [format "%.3f %s -> %s" [get_path_info $p -slack] [get_node_info -name [get_path_info $p -from]] [get_node_info -name [get_path_info $p -to]]]
	}
}
close $out
delete_timing_netlist
project_close

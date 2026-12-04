# ci/paths.tcl: the worst setup paths (slow 100C) of the system clock family, one line each, for closure analysis:
# slack | levels | data delay | from | from location | to | to location | launch clock -> latch clock
project_open Model3 -revision Model3
create_timing_netlist -model slow
read_sdc
update_timing_netlist
set fh [open paths_setup.tsv w]
set n 0
foreach_in_collection p [get_timing_paths -setup -npaths 2000 -nworst 1 -pairs_only] {
  set s [get_path_info $p -slack]
  if {$s >= 0} { continue }
  set f [get_path_info $p -from]; set t [get_path_info $p -to]
  set fn [get_node_info -name $f]; set tn [get_node_info -name $t]
  set fl ""; set tl ""; catch {set fl [get_node_info -location $f]}; catch {set tl [get_node_info -location $t]}
  set lv ""; catch {set lv [get_path_info $p -num_logic_levels]}
  set dd ""; catch {set dd [expr {[get_path_info $p -arrival_time] - [get_path_info $p -launch_time]}]}
  set lc ""; set rc ""; catch {set lc [get_clock_info -name [get_path_info $p -from_clock]]}; catch {set rc [get_clock_info -name [get_path_info $p -to_clock]]}
  puts $fh "$s\t$lv\t$dd\t$fn\t$fl\t$tn\t$tl\t$lc -> $rc"
  incr n
}
close $fh
post_message "paths.tcl: $n failing setup paths written"
report_timing -setup -npaths 40 -detail path_only -file paths_detail.rpt
delete_timing_netlist
project_close

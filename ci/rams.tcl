# ci/rams.tcl: every RAM atom (ram_block) with its M10K / MLAB site, one line each: atom | location
project_open Model3 -revision Model3
create_timing_netlist -model slow
read_sdc
update_timing_netlist
set fh [open rams.tsv w]
array set seen {}
set n 0
foreach_in_collection k [get_registers -nowarn *ram_block*] {
  set nm [get_node_info -name $k]
  set a [lindex [split $nm "~"] 0]
  if {[info exists seen($a)]} { continue }
  set l ""; catch {set l [get_node_info -location $k]}
  set seen($a) 1
  puts $fh "$a\t$l"
  incr n
}
close $fh
post_message "rams.tcl: $n RAM atoms written"
delete_timing_netlist
project_close

# Diagnostic only. Reads the fitted 140 MHz netlist: no RTL or SDC waivers.
# One report per seed, with actual endpoints and full routing detail.
project_open Model3
create_timing_netlist -model slow
read_sdc
update_timing_netlist

file mkdir ci_timing
report_timing -setup -npaths 120 -detail full_path -file ci_timing/setup_top120.rpt
report_timing -setup -npaths 40 -detail summary -to [get_registers {*ppc_core*}] -file ci_timing/setup_cpu.rpt
report_timing -setup -npaths 40 -detail summary -to [get_registers {*r3d_rast*}] -file ci_timing/setup_raster.rpt
report_timing -setup -npaths 40 -detail summary -to [get_registers {*m3_system*}] -file ci_timing/setup_system.rpt
report_timing -setup -npaths 20 -detail summary -to [get_registers {*r3d_geo*}] -file ci_timing/setup_geometry.rpt
report_timing -setup -npaths 20 -detail summary -to [get_registers {*ascal*}] -file ci_timing/setup_video.rpt
report_timing -hold -npaths 40 -detail full_path -file ci_timing/hold_top40.rpt
delete_timing_netlist
project_close

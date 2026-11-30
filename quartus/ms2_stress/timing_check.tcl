# Run after a successful Quartus compile to make upper-frequency evidence
# visible as a downloadable report. A generated RBF is NOT automatically safe.
project_open ms2_stress -revision ms2_stress
create_timing_netlist -model slow
read_sdc
update_timing_netlist
report_clock_fmax_summary -file fmax_slow.txt
report_timing -setup -npaths 50 -detail full_path -file worst_setup_slow.txt
report_timing -hold -npaths 30 -detail summary -file worst_hold_slow.txt
# Preserve the actual IO-to-first-stage route even when moving that register
# displaces the bottleneck to DDRAM or CPU and it drops out of the worst 50.
set sdram_rx_from [get_registers -nowarn {*sdram_stress*|*g_dqp.dq_c*}]
set sdram_rx_to [get_registers -nowarn {*sdram_stress*|*g_dqp.dq_x*}]
if {[get_collection_size $sdram_rx_from] == 0 || [get_collection_size $sdram_rx_to] == 0} {
    error "MS2 STRESS: missing SDRAM1 capture registers in post-fit TimeQuest"
}
report_timing -setup -from $sdram_rx_from -to $sdram_rx_to -npaths 20 -detail full_path -file sdram_capture_slow.txt

# The automatic multicorner gate has seen a colder (-40 C) failure which
# the former slow-100C-only detail log cannot identify. Keep both reports.
set_operating_conditions -model slow -temperature -40 -voltage 1100
update_timing_netlist
report_clock_fmax_summary -file fmax_cold.txt
report_timing -setup -npaths 50 -detail full_path -file worst_setup_cold.txt
report_timing -hold -npaths 30 -detail summary -file worst_hold_cold.txt
report_timing -setup -from $sdram_rx_from -to $sdram_rx_to -npaths 20 -detail full_path -file sdram_capture_cold.txt
post_message -type info "MS2 STRESS: inspect both temperature corners and multicorner STA before hardware use"
delete_timing_netlist
project_close

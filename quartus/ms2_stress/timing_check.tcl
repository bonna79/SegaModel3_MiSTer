# Run after a successful Quartus compile to make upper-frequency evidence
# visible as a downloadable report. A generated RBF is NOT automatically safe.
project_open ms2_stress -revision ms2_stress
create_timing_netlist -model slow
read_sdc
update_timing_netlist
report_clock_fmax_summary -file fmax_slow.txt
report_timing -setup -npaths 50 -detail full_path -file worst_setup_slow.txt
report_timing -hold -npaths 30 -detail summary -file worst_hold_slow.txt
post_message -type info "MS2 STRESS: inspect fmax_slow.txt and all-corner STA reports before hardware use"
delete_timing_netlist
project_close

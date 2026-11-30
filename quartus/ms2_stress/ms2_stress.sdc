# The two PLLs are separate. The DDRAM/CPU/SDRAM stress PLL is physically
# reprogrammed at runtime; its *compiled* 125 MHz does not establish 150 MHz
# timing closure. SH3Test's method is to explicitly constrain the PLL output
# to the TARGET period even though the PLL starts at another frequency.
# Unlike SH3Test's 102.8-MHz target, our upper limit is strictly 150 MHz.
derive_pll_clocks
set sweep_pin [get_pins -compatibility_mode {emu|sweep_pll|pll_var|pll_inst|altera_pll_i|cyclonev_pll|counter[0].output_counter|divclk}]
if {[get_collection_size $sweep_pin] == 0} {
    error "ms2_stress: sweep PLL output pin missing; cannot constrain to 150 MHz"
}
create_clock -period 6.666 $sweep_pin
derive_clock_uncertainty

set sweep_clocks [get_clocks -nowarn {*sweep_pll|pll_var|pll_inst|altera_pll_i|*divclk}]
if {[get_collection_size $sweep_clocks] == 0} {
    post_message -type critical_warning "ms2_stress: stress PLL clock not found: timing certification BLOCKED"
} else {
    set_clock_groups -asynchronous -group $sweep_clocks
    # Explicit max-delay also covers routes whose fitter clock association
    # would otherwise conceal a physical fabric path at this frequency.
    set_max_delay -from $sweep_clocks -to $sweep_clocks 6.666
}

# TimeQuest/Fitter-specific pressure on the input-DDIO -> first SDRAM1 fabric
# capture hop. Unlike LogicLock, this is supported by Quartus 17 Lite.
# Fail rather than silently ignoring unmatched register names: that would
# reproduce the previous 0.089-ns setup miss without exercising the change.
set s1_ddio_capture [get_registers -nowarn {*sdram_stress*|*g_dqp.dq_c*}]
set s1_stage1_capture [get_registers -nowarn {*sdram_stress*|*g_dqp.dq_x*}]
if {[get_collection_size $s1_ddio_capture] == 0 ||
    [get_collection_size $s1_stage1_capture] == 0} {
    error "ms2_stress: SDRAM1 input capture endpoint not found; cannot enforce 150-MHz timing"
}
set_max_delay -from $s1_ddio_capture -to $s1_stage1_capture 6.550

# The DDRAM interface's addresses/data/ready are synchronous to its own
# test clock through the MiSTer HPS bridge. SDRAM pin timings require a
# per-board TimeQuest review (especially the external inverted SDRAM_CLK).
# DO NOT label this RBF timing-closed until both setup/hold across all corners
# and real SDRAM pin tAC/tOH/tSU/tH constraints have passed.

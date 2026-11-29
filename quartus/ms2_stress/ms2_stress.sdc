# The two PLLs are separate. The DDRAM/CPU/SDRAM stress PLL is physically
# reprogrammed at runtime; its *compiled* 125 MHz does not establish 150 MHz
# timing closure. Apply a conservative 6.666-ns datapath maximum as well.
derive_pll_clocks
derive_clock_uncertainty

set sweep_clocks [get_clocks -nowarn {*sweep_pll|pll_var|pll_inst|altera_pll_i|*divclk}]
if {[get_collection_size $sweep_clocks] == 0} {
    post_message -type critical_warning "ms2_stress: stress PLL clock not found: timing certification BLOCKED"
} else {
    set_clock_groups -asynchronous -group $sweep_clocks
    set_max_delay -from $sweep_clocks -to $sweep_clocks 6.666
}

# The DDRAM interface's addresses/data/ready are synchronous to its own
# test clock through the MiSTer HPS bridge. SDRAM pin timings require a
# per-board TimeQuest review (especially the external inverted SDRAM_CLK).
# DO NOT label this RBF timing-closed until both setup/hold across all corners
# and real SDRAM pin tAC/tOH/tSU/tH constraints have passed.

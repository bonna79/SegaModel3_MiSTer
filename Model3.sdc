derive_pll_clocks
derive_clock_uncertainty

# core specific constraints

# The CPU's reset crosses from the template's 20 MHz domain through a 3-flop
# synchroniser (cpu_rst_sync); the first stage is not a timed path.
set_false_path -to [get_registers {*cpu_rst_sync[0]}]

# The Model 3 system: the reset synchronisers take RESET and the PLL lock
# asynchronously; their first stages are not timed paths.
set_false_path -to [get_registers {*emu|mem_rst_s[0]}]
set_false_path -to [get_registers {*sys3|rst_s[0]}]

# ----------------------------------------------------------------------------
# The SDRAM interfaces (study R187)
# ----------------------------------------------------------------------------
# SDRAM_CLK is outclk_2 (clk_sys's rate, 0.5 ns before its 180 degrees: 3500 ps at 125 MHz) and SDRAM2_CLK outclk_3
# (0.75 ns before: 3250 ps), each from its pin's DDIO output register (m3_sdr_clk, u_sdclk1 / u_sdclk2 in Model3.sv),
# so each pin has a generated clock from its PLL output, with the path through the clock network, the DDIO and the
# output buffer as its latency. These always exist (they constrain no path by themselves).
#
# The I/O delays are Model 2's set (sega-model2-mister Model2.sdc, its R57: W9825G6KH-class parts):
#   input  max = tAC 5.4 + 1.0 PCB = 6.4 ns, min = tOH + PCB = 1.0 ns   (SDRAM_DQ / SDRAM2_DQ)
#   output max = tSU 1.5 ns, min = -tH = -0.8 ns   (address, bank, command, DQ, DQM, CKE)
# against each pin's own clock. Multicycles, as m2_sdram captures at CL 2:
#   - read: the READ leaves on a clk_sys edge (0), the device takes it at the pin's next rising edge (T / 2 less
#     the lead), drives the word tAC after the edge after that (1.5 T less the lead: the launch edge here), and dq_r
#     (the DQ pin's input register) takes it at clk_sys edge CL + rd_lat_sel - 1: 3 T for CL+2 (the OSD's default),
#     2 T for CL+1, 4 T for CL+3. From the launch that is setup multicycle 2, 1 or 3 (-end, on clk_sys). No hold multicycle: a burst
#     changes the word every clock, so the hold check stays one clock before the capture edge (the next word must
#     not reach dq_r before it), and setup + hold slack is the eye's margin.
#   - write and command: launched on clk_sys edge 0 and taken at the pin's next rising edge (T / 2 less the lead):
#     the default relation, no multicycle.
#
# Only for TimeQuest, and only when asked: `set m3_sdram_io 1` before read_sdc (fit.sh's sdram_io.tcl does this
# after every fit, at each read capture edge; `m3_sdram_rd_edge` picks the read multicycle, default 2 = CL+2).
# Not for the fitter: every SDRAM register sits in its I/O cell, so placement cannot move these paths, but the
# fitter's automatic delay chains would add input or output delay to meet Model 2's figures (its read eye is shut
# at 120-130 MHz on every build, the board-proven ones included: R184), which moves the board's capture point.
# Not in the flow's own timing report either: those figures' read hold would stand among clk_sys's paths and hide
# the core's own setup and hold.
set m3_exe ""
catch { set m3_exe $::quartus(nameofexecutable) }
if {![string equal $m3_exe "quartus_map"]} {
	# sys140: each SDRAM's DQ input registers are on a capture clock of their own (outclk_4 / outclk_5, m2_sdram
	# CAPCLK), so the read is timed from the pin clock to that clock; the capture edge is the same count of edges
	# after the launch as before (each capture clock's phase is under the pin clock's), so the multicycle stands.
	# Without a capture clock (no outclk_4 / outclk_5) the reads are timed to clk_sys as before.
	foreach {m3_n m3_pfx m3_ddio m3_k m3_kc} {sd1 SDRAM u_sdclk1 2 4 sd2 SDRAM2 u_sdclk2 3 5} {
		set m3_sdr_src [get_pins -nowarn -compatibility_mode "*|pll|pll_inst|altera_pll_i|*\[${m3_k}\].*|divclk"]
		set m3_prt [get_ports -nowarn ${m3_pfx}_CLK]
		# no DDIO (the CPU test build, or a single build's SDRAM2): no clock on that pin
		if {[get_collection_size $m3_prt] == 0 || [get_collection_size [get_cells -nowarn -compatibility_mode "*|${m3_ddio}|*"]] == 0} continue
		create_generated_clock -name ${m3_n}_pin -source $m3_sdr_src $m3_prt
		if {[info exists ::m3_sdram_io] && $::m3_sdram_io} {
			set m3_sys [get_clocks -nowarn "*|pll|pll_inst|altera_pll_i|*\[${m3_kc}\].*|divclk"]
			if {[get_collection_size $m3_sys] == 0} { set m3_sys [get_clocks {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}] }
			set m3_nr 2
			if {[info exists ::m3_sdram_rd_edge]} { set m3_nr $::m3_sdram_rd_edge }
			set_input_delay -clock ${m3_n}_pin -max 6.4 [get_ports ${m3_pfx}_DQ[*]]
			set_input_delay -clock ${m3_n}_pin -min 1.0 [get_ports ${m3_pfx}_DQ[*]]
			set m3_out [get_ports -nowarn [list ${m3_pfx}_A[*] ${m3_pfx}_BA[*] ${m3_pfx}_DQ[*] ${m3_pfx}_nCS ${m3_pfx}_nRAS \
				${m3_pfx}_nCAS ${m3_pfx}_nWE ${m3_pfx}_DQML ${m3_pfx}_DQMH ${m3_pfx}_CKE]]
			set_output_delay -clock ${m3_n}_pin -max 1.5 $m3_out
			set_output_delay -clock ${m3_n}_pin -min -0.8 $m3_out
			if {$m3_nr > 1} { set_multicycle_path -setup -end $m3_nr -from [get_clocks ${m3_n}_pin] -to $m3_sys }
		}
	}
}

# sys140: the read-capture calibration moves each capture clock (outclk_4 / outclk_5) to its window's centre, held
# within the band m3_sdr_cal BAND_LO / BAND_HI sets: 8 PLL steps (8 x 148.8 ps = 1.19 ns) below the generated phase to
# 14 above (2.083 ns). The capture registers' transfers into clk_sys are analysed for that whole band, as uncertainty
# on them: a later capture clock launches later (setup, 2.083 ns), an earlier one earlier (hold, 1.190 ns). (The
# pins-to-capture-register reads are what the calibration measures; sdram_io.tcl's figures are at the generated
# phase.)
foreach m3_kc {4 5} {
	set m3_cc [get_clocks -nowarn "*|pll|pll_inst|altera_pll_i|*\[${m3_kc}\].*|divclk"]
	set m3_cs [get_clocks -nowarn {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}]
	if {[get_collection_size $m3_cc] > 0 && [get_collection_size $m3_cs] > 0} {
		set_clock_uncertainty -add -setup -from $m3_cc -to $m3_cs 2.160
		set_clock_uncertainty -add -hold  -from $m3_cc -to $m3_cs 1.235
	}
}
# The calibration counts 48 PLL steps to a period (148.8 ps each), which holds only with the PLL's VCO at 840 MHz:
# the IP tool's physical parameters keep it there (rtl/pll.v). A PLL regenerated without them may run its counters at
# 420 MHz (steps of 297.6 ps, 24 to a period: the board's 99 / 18 on t6_s1, R198); say so loudly.
set m3_vco [get_clocks -nowarn "*|pll|pll_inst|altera_pll_i|*|vcoph\[0\]"]
if {[get_collection_size $m3_vco] > 0} {
	set m3_vp [get_clock_info -period $m3_vco]
	if {abs($m3_vp - 1.235) > 0.01} {
		post_message -type critical_warning "Model3.sdc: the PLL's VCO period is $m3_vp ns, not 1.190 (840 MHz): m3_sdr_cal's NSTEP 48 and the stepper's modulo do not match the PLL"
	}
}

# sys-timing: while the fitter runs only, 0.1 ns more hold uncertainty on the system clock and between it and clk_hps
# (tighter for the fitter, not for the sign-off): the fitter left same-clock hold paths at -0.005 to -0.054 ns at one
# corner in two fits of three (the rasteriser's queues), having padded them to within a few picoseconds of zero.
# Measured since (R234): on its own this reaches no path. TimeQuest gives a register-to-register hold check on the
# system clock 0 uncertainty with or without it; it is added only to a path that carries a set_min_delay, as the
# named pairs at the end of this file do.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_hs [get_clocks -nowarn {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}]
	set m3_hh [get_clocks -nowarn {*|pll|pll_inst|altera_pll_i|*[6].*|divclk}]
	if {[get_collection_size $m3_hs] > 0} { set_clock_uncertainty -add -hold -from $m3_hs -to $m3_hs 0.100 }
	if {[get_collection_size $m3_hs] > 0 && [get_collection_size $m3_hh] > 0} {
		set_clock_uncertainty -add -hold -from $m3_hs -to $m3_hh 0.100
		set_clock_uncertainty -add -hold -from $m3_hh -to $m3_hs 0.100
	}
}

# The download port's fields (2026-12-11). io_ix_q / io_a_q (Model3.sv) take hps_io's ioctl_index / ioctl_addr on every
# clk_sys edge. Both clocks come from the one PLL (clk_hps is clk_sys / 2), so the crossing is timed like any other
# path. Its hold check sits at the common edge of the two clocks (relationship 0 ns) and failed by up to 0.39 ns on
# three fits I have. I take that check off these pairs only, for this reason:
#   - ioctl_addr changes only at a write strobe's clk_hps edge, with the data, and holds until the next strobe, which
#     cannot come for another clk_hps clock (hps_io's rack); ioctl_index changes only between downloads;
#   - nothing reads io_ix_q / io_a_q except under ioctl_wr or ioctl_download (m3_loader, through its registered
#     decodes), and those come one or two clk_sys clocks after the edge where the field could race;
#   - so the value a racing edge takes is never used, and the next edge takes the settled one.
# Setup stays timed on these pairs. The strobe and the download flag (io_wr_q, io_dl_q) are not covered and stay timed
# both ways: a racing strobe could make a two-clock write pulse. ioctl_dout -> io_do_q is not covered either.
# Registers only, by their full names, so the exception cannot widen to anything else.
set m3_dlf [get_registers -nowarn {emu:emu|hps_io:hps_io|ioctl_index[*] emu:emu|hps_io:hps_io|ioctl_addr[*]}]
set m3_dlq [get_registers -nowarn {emu:emu|io_ix_q[*] emu:emu|io_a_q[*]}]
if {[get_collection_size $m3_dlf] > 0 && [get_collection_size $m3_dlq] > 0} {
	set_false_path -hold -from $m3_dlf -to $m3_dlq
}
post_message -type info "Model3.sdc: the download port's hold exception, [get_collection_size $m3_dlf] hps_io registers to [get_collection_size $m3_dlq] emu registers"

# The fitter's hold margin on named transfers (study R234-R236), while the fitter runs only; quartus_sta never sees it.
# Each pair below is a register into a register, a DSP block's or an MLAB's / M10K's input register whose clock arrives
# 0.2-0.9 ns later (1.9 ns at slow -40 for the I/O cell), and each came within +0.05 ns of hold, or under it, on a
# fit at 95 MHz where the fitter had padded it to a few picoseconds:
#   - m2_sdram's pin registers -> m3_sdr_opipe's I/O-cell registers (fcp s7 +0.040, s10 +0.043 at fast -40);
#   - ring B's rq_b -> the colour stage's DSP input registers (fcp s3 +0.004 at slow -40; r3d5c s2 +0.005);
#   - m3_xmem's queue ra -> the issuer's i_pc / i_left (fcp s9 +0.035 at fast -40);
#   - the texel stage's fu4 -> its fu4b copies (cmb8 s7 -0.010);
#   - two crossings that carry fields held between strobes, as the download port's io_ix_q / io_a_q do: the video into
#     clk_hps, vq -> vh (vq loads at ce_pix, 8.75 clk_sys clocks apart, and vh takes it at the one clk_hps edge vh_ce
#     marks; fcm s15 +0.022), and hps_io's ioctl_dout -> io_do_q (ioctl_dout changes only with a write strobe and holds
#     to the next; m3_loader reads it under ioctl_wr; fcm s15 +0.059). This is a margin, not an exception: both stay
#     timed both ways at sign-off;
#   - the band's p1_f -> p2_f, packed twice into the band's two multipliers as p2_f~_Duplicate_1 / _2 (r16fxh s12
#     -0.063 at slow -40);
#   - the VPU's opA / b_op -> each lane's multiplier input q_as / q_bs (r16fxh s8 +0.042, r16fxd s14 +0.037);
#   - the reciprocals' r1s4 -> r1s5, a multiplier input, in the interpolator (xmq s12 -0.065) and in the VPU (fh3 s7
#     +0.027);
#   - the interpolator's reciprocal r -> r13, packed into the multipliers pu14 / pv14 as r13~_Duplicate_2 / _3 with
#     0.93 ns of skew (fth s5 +0.020 at slow -40);
#   - each lane's bwd_r -> its bank M10Ks (fh3 s9 +0.017) and r3d_mem's o_st -> its rf M10K (fh3 s15 +0.027);
#   - u_vpu's write queue (wq lanes / dstb) -> its u_wq delay-line M10K (fcm2r2 s7 +0.029 at fast -40);
#   - each lane's c_op -> its delay line u_cd's M10K (fh5 s7 +0.019 at fast -40), and sys_top's line_cnt -> sync_line
#     (fh5 s6 +0.044; a framework path, constrained here, its RTL not edited);
#   - the geometry's model stream wp -> its FIFO MLAB's address register (hmd s12 -0.090 / -0.068);
#   - the HPS bridge's read word into u_ddr3's dout (f2sdram~FF_* -> dout[*]; 1,636 / 64 keepers on t100 s5, the pair's
#     paths only the 64 read-data registers): +0.012 at slow -40 on t100 s5 at 100 MHz. In place of ddb (an identity
#     cell a bit in RTL), whose 64 cells drew the CPU about 0.6 ns worse on its fits (R238);
#   - the interpolator's m2 -> its reciprocal's m0, a DSP block's input register (x13 s7 -0.016 at slow -40, skew
#     +0.931 ns) (R241);
#   - eight register -> DSP input register groups whose least hold over x12's, x13's and x14's 15 fits at 100 MHz came
#     within +0.15 ns, each with least setup +2.06 ns or more on all 15: the rasteriser's r_r -> f1_r (x14 s5 -0.082
#     at slow -40), the VPU divider's c6p / r1s6 -> r27 (x12 s7 +0.044), u_tb's fv5a -> fv5, both reciprocals' t1 ->
#     t2, the fog unit's n25 -> dm_a and dm_cs -> dm_c, and the interpolator's reciprocal c6p / r1s6 -> q07; 149 DSP
#     keepers (R241). The groups whose setup came within 1 ns on some fit are not margined beyond opA / b_op above.
# Named pairs only: one set_min_delay on every Real3D register into every Real3D memory (hmd4) held hold everywhere
# but ran its own setup paths into the memories it padded. A pair swr_r -> u_vsa / u_vsb was tried and taken out:
# u_add -> swr_r then failed setup by -1.035 ns (fcm2r3 s2).
# The fitter's margin on each pair is the 0.05 ns here, plus the 0.080 ns TimeQuest derives once a path carries a
# set_min_delay, plus the sys-timing block's 0.1 ns, which reaches a path only then: 0.23 ns (R234).
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_hmn {}
	foreach {m3_hf m3_ht} {
		{*|m2_sdram:u_sdram|sd_dq_o[*] *|m2_sdram:u_sdram|sd_dq_oe *|m2_sdram:u_sdram|sd_a[*] *|m2_sdram:u_sdram|sd_ba[*] *|m2_sdram:u_sdram|sd_dqm[*] *|m2_sdram:u_sdram|sd_cs_n *|m2_sdram:u_sdram|sd_ras_n *|m2_sdram:u_sdram|sd_cas_n *|m2_sdram:u_sdram|sd_we_n}
		{*|m3_sdr_opipe:*|*}
		{*|r3d_rast:u_rast|rq_b[*]}
		{*|r3d_rast:u_rast|r3d_rast_colour:u_col|*}
		{*|m3_xmem:g_xmem.u_xmem|g_pipe.ra[*]*}
		{*|m3_xmem:g_xmem.u_xmem|g_pipe.i_pc[*] *|m3_xmem:g_xmem.u_xmem|g_pipe.i_left[*]}
		{*|r3d_rast_texel:u_tb|fu4[*]}
		{*|r3d_rast_texel:u_tb|fu4b[*]*}
		{emu:emu|vq[*]}
		{emu:emu|vh[*]}
		{emu:emu|hps_io:hps_io|ioctl_dout[*]}
		{emu:emu|io_do_q[*]}
		{*|r3d_rast_band:u_band|p1_f[*]*}
		{*|r3d_rast_band:u_band|p2_f[*]*}
		{*|r3d_vpu:u_vpu|opA[*]* *|r3d_vpu:u_vpu|g_lane[*].b_op[*]*}
		{*|r3d_vpu:u_vpu|r3d_fp_mul:g_lane[*].u_mul|q_as[*]* *|r3d_vpu:u_vpu|r3d_fp_mul:g_lane[*].u_mul|q_bs[*]*}
		{*|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|r1s4[*]* *|r3d_vpu:u_vpu|r3d_recip:i_div|r1s4[*]*}
		{*|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|r1s5[*]* *|r3d_vpu:u_vpu|r3d_recip:i_div|r1s5[*]*}
		{*|r3d_vpu:u_vpu|g_lane[*].bwd_r[*]*}
		{*|r3d_vpu:u_vpu|r3d_ram:g_bank[*].*ram_block*}
		{*|r3d_mem:u_r3mem|o_st[*]*}
		{*|r3d_mem:u_r3mem|*rf_rtl*ram_block*}
		{*|r3d_vpu:u_vpu|g_lane[*].c_op[*]*}
		{*|r3d_vpu:u_vpu|r3d_dline:g_lane[*].u_cd|*ram_block*}
		{line_cnt[*]*}
		{sync_line[*]*}
		{*|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|r[*]*}
		{*|r3d_rast_interp:u_interp|r13[*]*}
		{*|r3d_mstream:u_ms|wp[*]*}
		{*|r3d_mstream:u_ms|*fifo_rtl*}
		{*|r3d_vpu:u_vpu|wq[*].lanes[*]* *|r3d_vpu:u_vpu|wq[*].dstb[*]*}
		{*|r3d_vpu:u_vpu|r3d_dline:u_wq|*ram_block*}
		{sysmem_lite:sysmem|sysmem_HPS_fpga_interfaces:fpga_interfaces|f2sdram~FF_*}
		{emu:emu|m3_system:sys3|m3_ddr3p:u_ddr3|dout[*]}
		{*|r3d_rast_interp:u_interp|m2[*]*}
		{*|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|m0[*]*}
		{*|r3d_rast:u_rast|r_r[*]*}
		{*|r3d_rast:u_rast|f1_r[*]*}
		{*|r3d_vpu:u_vpu|r3d_recip:i_div|c6p[*]* *|r3d_vpu:u_vpu|r3d_recip:i_div|r1s6[*]*}
		{*|r3d_vpu:u_vpu|r3d_recip:i_div|r27[*]*}
		{*|r3d_rast_texel:u_tb|fv5a[*]*}
		{*|r3d_rast_texel:u_tb|fv5[*]*}
		{*|r3d_vpu:u_vpu|r3d_recip:i_div|t1[*]* *|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|t1[*]*}
		{*|r3d_vpu:u_vpu|r3d_recip:i_div|t2[*]* *|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|t2[*]*}
		{*|r3d_rast_fogvp:u_fv|n25[*]*}
		{*|r3d_rast_fogvp:u_fv|dm_a[*]*}
		{*|r3d_rast_fogvp:u_fv|dm_cs[*]*}
		{*|r3d_rast_fogvp:u_fv|dm_c[*]*}
		{*|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|c6p[*]* *|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|r1s6[*]*}
		{*|r3d_rast_interp:u_interp|r3d_rast_recip:u_recip|q07[*]*}
	} {
		set m3_ha [get_keepers -nowarn $m3_hf]; set m3_hb [get_keepers -nowarn $m3_ht]
		lappend m3_hmn "[get_collection_size $m3_ha]>[get_collection_size $m3_hb]"
		if {[get_collection_size $m3_ha] > 0 && [get_collection_size $m3_hb] > 0} { set_min_delay -from $m3_ha -to $m3_hb 0.050 }
	}
	post_message -type info "Model3.sdc: the fitter's hold margin of 0.050 ns (plus the sys-timing block's 0.100 ns uncertainty, which applies once a set_min_delay names the path) on $m3_hmn keepers"
}

# While the fitter runs only, 0.30 ns more setup uncertainty on the HDMI clock to itself (R235). With fcm's CPU and
# xmq the scaler's output side lands further west, some of its counter / divider pairs across the X66-68 clock branch
# boundary (-0.46 to -0.52 ns of skew), and HDMI failed at slow -40 on 8 of 11 seeds. This asks the fitter to rank
# those paths as critical; 0 of 5 seeds failed HDMI with it. quartus_map and the sign-off never see it.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_hd [get_clocks -nowarn {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}]
	if {[get_collection_size $m3_hd] > 0} { set_clock_uncertainty -add -setup -from $m3_hd -to $m3_hd 0.30 }
	post_message -type info "Model3.sdc: 0.30 ns setup on the HDMI clock for '$m3_exe': [get_collection_size $m3_hd] clock(s) matched"
}

# While the fitter runs only, the CPU's census families' endpoints held to 0.200 ns under the system clock's period,
# so placement and routing spend their effort there (R236): each cross-unit family runs at 0 to +1 ns even on a closed
# seed, and a 1-2 ns route draw decides which one fails. Every path into these registers from any keeper, setup only.
# The figure is the period less 0.200 ns, so it is a clock line: 6.943 ns at 140 MHz (7.143 ns), 10.300 at 95.238 (bonna79 fork 135 MHz build: 7.207)
# MHz (the closed build, R237), 9.800 at 100 MHz (the board-tested cmb2, R242). quartus_map and the sign-off never
# see it.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_fm {}
	foreach {m3_fn m3_fp} {
		PD   {*u_core|lq_w *u_core|lq_e *u_core|lq_m *u_q|g_sl[*].e0[*] *u_q|g_sl[*].e1[*]}
		FR   {*u_core|ex_ffw *u_core|m.cmpv[*] *u_sfma|g_s1ef.g_s1ef.r1x_q.* *u_sfma|r1_q.* *u_sfma|g_s1ef.g_shc[*].x_sh[*]}
		MCRF {*u_core|ex_mfv[*] *u_core|ex_cra *u_core|ex_crb *u_core|m.cr[*] *u_core|cr_q[*]}
		OPR  {*u_core|op_x[*] *u_core|op_y[*] *u_core|op_c[*] *u_core|op_s[*] *u_core|op_a[*] *u_core|g_oxt[*].u_oxt|q *u_core|g_oct[*].u_oct|q}
		FH   {*u_core|pend[*] *u_core|wsk_q *u_core|ex_fbl_d[*][*] *u_core|ex_fbh_d[*][*] *u_core|hd_fz *u_core|hd_sel *u_core|hd_val *u_core|fc_q[*]}
		DC   {*u_dc|d_idle_q *u_dc|d_rdy_q *u_dc|d_valid_q *u_dc|x_v *u_dc|x_vc *u_dc|r_post *u_dc|dq_v *u_dc|s_v *u_dc|uq_v *u_dc|sb_v *u_dc|r_a[*] *u_dc|r_fresh *u_dc|r_v}
		UTLB {*u_core|m.rp *u_core|m_rpq}
		XA   {*u_core|mf4o[*] *u_core|mf4c[*] *u_core|qf_m[*] *u_core|qf_w[*] *u_core|cm_fl.* *u_core|cm_at[*] *u_core|ex_s0ok *u_core|ex_lsf *u_core|ex_lsw}
		FMA  {*u_fma|g_it.q1_alo[*] *u_fma|g_it.q1_ahi[*] *u_fma|g_it.q1_clo[*] *u_fma|g_it.q1_chi[*] *u_fma|g_it.g_it.q1.esum[*] *u_fma|g_it.g_it.q1.b[*]}
	} {
		set m3_fk [get_keepers -nowarn $m3_fp]
		lappend m3_fm "$m3_fn [get_collection_size $m3_fk]"
		if {[get_collection_size $m3_fk] > 0} { set_max_delay -to $m3_fk 7.207 }
	}
	post_message -type info "Model3.sdc: the CPU's census families' endpoints at 7.207 ns for the fitter: $m3_fm keepers"
}

# While the fitter runs only, two Real3D setup pairs at the same margin (R236), the rows that led once the CPU's margin
# moved the fitter's effort: the VPU lane's register file (u_rfa's M10K) into its operand register opA (c3m s2
# -0.813, s5 -0.649), and the geometry's pq_wb_d into the u_pqb side banks' M10K (fcm2r2 s5 -1.096). Two more at
# 100 MHz (R241): the FPS overlay's ci -> dig_p (x20 s6 -0.514, 4 levels over 2.0-2.3 ns hops; the overlay's
# behaviour kept, so no register goes in), and the tile generator's name RAM -> its pattern request address p_addr
# (x20 s7 -0.956 at slow -40, the M10K's clock 2.3 ns late). Named pairs only. A clock line as above: the period less
# 0.200 ns.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_rm {}
	foreach {m3_rf m3_rt} {
		{*|r3d_vpu:u_vpu|r3d_ram:g_lane[*].u_rfa|*ram_block*}
		{*|r3d_vpu:u_vpu|opA[*][*]*}
		{*|r3d_geo:u_geo|pq_wb_d[*]*}
		{*|r3d_ram:g_side[*].u_pqb|*ram_block*}
		{*|m3_fps:g_fps.u_fps|ci[*]*}
		{*|m3_fps:g_fps.u_fps|dig_p[*]*}
		{*|m3_tilegen_fetch:u_fetch|*nram*ram_block*}
		{*|m3_tilegen_fetch:u_fetch|p_addr[*]*}
	} {
		set m3_ra [get_keepers -nowarn $m3_rf]; set m3_rb [get_keepers -nowarn $m3_rt]
		lappend m3_rm "[get_collection_size $m3_ra]>[get_collection_size $m3_rb]"
		if {[get_collection_size $m3_ra] > 0 && [get_collection_size $m3_rb] > 0} { set_max_delay -from $m3_ra -to $m3_rb 7.207 }
	}
	post_message -type info "Model3.sdc: four Real3D / system setup pairs at 7.207 ns for the fitter: $m3_rm keepers"
}

# While the fitter runs only, the CPU endpoints that failed on t100's five fits at 100 MHz and that no set of the CPU's
# census block above names (134 of 489 rows), held to the same 0.200 ns under the period, so the fitter spends the same
# effort there (R240): the FP operand registers' enables (dec_pend -> fa_q, 27 endpoints on one fit), the I-cache's
# next index and hazard, the FMA's S6 bias and the reciprocal unit's registers, the branch unit's redirect /
# mispredict, EX's issue bits. Setup only. A clock line as above: 6.943 ns at 140 MHz, 9.800 at 100 MHz (cmb2).
# quartus_map and the sign-off never see it.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_xm {}
	foreach {m3_fn m3_fp} {
		FOP  {*u_core|fa_q[*] *u_core|fb_q[*] *u_core|ex_fbh_c[*] *u_core|ex_fbl_c[*]}
		IC   {*u_ic|nxi_q[*] *u_ic|t_haz *u_ic|kl_v *u_ic|kl_way[*] *u_ic|i_valid}
		FMA2 {*u_fma|m6q.bias_u[*] *u_fma|m6q.bias_o[*] *u_rsqe|ra_q.* *u_rsqe|rd_q[*].sdx[*] *u_fma|out_res[*]}
		BR   {*u_core|redir_q *u_core|bmis_q *u_core|pt_q}
		EXI  {*u_core|ex_k0 *u_core|ex_iss *u_core|ex_isl *u_core|ex_ld *u_core|ex_ls}
	} {
		set m3_fk [get_keepers -nowarn $m3_fp]
		lappend m3_xm "$m3_fn [get_collection_size $m3_fk]"
		if {[get_collection_size $m3_fk] > 0} { set_max_delay -to $m3_fk 7.207 }
	}
	post_message -type info "Model3.sdc: more CPU endpoints at 7.207 ns for the fitter: $m3_xm keepers"
}

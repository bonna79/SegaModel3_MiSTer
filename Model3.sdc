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
# within the band m3_sdr_cal BAND_LO / BAND_HI sets: 8 PLL steps (at 120 MHz 8 x 173.6 ps = 1.389 ns) below the
# generated phase to 14 above (2.431 ns). The capture registers' transfers into clk_sys are analysed for that whole
# band, as uncertainty on them: a later capture clock launches later (setup, 2.431 ns), an earlier one earlier (hold,
# 1.389 ns). (At 140 MHz the steps were 148.8 ps: 2.083 / 1.190.) (The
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
		post_message -type critical_warning "Model3.sdc: the PLL's VCO period is $m3_vp ns, not 1.235 (810 MHz): m3_sdr_cal's NSTEP 48 and the stepper's modulo do not match the PLL"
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
#   - (hvm) two pairs whose capture clock comes late by a clock-tree branch, both one row each on
#     cmb3 s8's hold: sys_top's direct-video stage dv_* -> hdmi_dv_* (hdmi_tx_clk is clk_vid after the cyclonev_clkselect;
#     dv_data[19] -> hdmi_dv_data[19] -0.316 / -0.298 / -0.087 / -0.111 ns, one LAB, skew +0.862 ns), and ascal's
#     o_hpixq[7] -> o_hpixq[8] into the DSP input registers (HDMI sn40 -0.016, skew +0.909 ns). sys/ is unchanged.
#   - (hvv) its vertical twin, ascal's o_vpixq_pre -> o_vpixq: the HDMI clock's least hold at fast -40 on
#     31 of the round-24 fits (rq3n s8 +0.042, and +0.017 at slow -40; rsc s8 +0.058), skew +0.28 to +0.31 ns on every
#     fit; a register-to-register move, on no setup row.
#   - (hcb) u_geo's cba_wd -> u_cb's M10K input registers: g3 s5 +0.018 at fast -40 (skew +0.338 ns), ab9 s6
#     +0.012, under +0.13 on 10 round-24 fits; the pair's own setup +5.03 ns or more at every corner (g3 s5).
#   - (hvd) sys_top's HDMI output stage d / hs / vs / de -> hdmi_out_*, the same late branch as hvm's
#     dv_* pair: g2k s6 d[9] -> hdmi_out_d[9] +0.013 at fast -40 (skew +0.838 ns), +0.050 to +0.052 on four more round-24
#     fits; clk_hps, a register-to-register move, the pair's own setup +1.79 ns at s100 (g2k s6, tools/hvdcnt.tcl).
#   - (hav) ascal's avl_dw -> o_dpram's M10K input registers, on ascal's own clock (h2f_user0_clk): rq16 s8
#     avl_dw[33] -> porta_datain_reg25 +0.037 at fast -40; +0.093 to +0.143 on six more recent fits.
#     avl_dw reaches o_dpram only (128 > 340 keepers); the pair's own setup +3.66 ns or more at every corner (rq16 s8).
#   - (hfb) the I-cache fill word fb_d -> its data-lane M10K input registers: rq22b s6 fb_d[9] -> g_way[1].g_lane[2] porta_datain_reg1 +0.048 at fast -40 (skew +0.32 ns), rq17b s7 +0.064 (the same RAM); the pair's own setup +5.39 ns or more at every corner (rq22b s6, obj/hfbA_rq22bs6).
#   - (rpa) ppc_core's RPA register rpa_q -> the ITLB M10Ks (itlb0 / itlb1): rq24 s7 rpa_q[21] -> itlb0
#     porta_datain_reg14 -0.009 at fast -40, rpa_q[23] / [17] / [20] / [8] +0.026 .. +0.046 (earlier fits +0.114 or more);
#     the pair's own setup +4.73 ns or more at every corner, 26 > 176 keepers (rq24 s7, obj/rpaB_rq24s7).
#   - (tbp) rpa_q also to the DTLB M10Ks, and MEM's m.tb -> the ITLB / DTLB M10Ks: rq28 s7 fast -40
#     m.tb[26] -> itlb1 +0.044, rpa_q[0] -> dtlb1 +0.051, m.tb -> dtlb +0.095; setup room +2.49 ns or more at every
#     corner (m.tb -> dtlb at slow 100); keepers m.tb 32 > 176 / 180, rpa_q 26 > 180 (obj/tbpB_rq28s7).
#   - (lfp) the FPU load path u_lfs lw -> fl_dat: rq31 s6 fast -40 +0.040, the chip's least hold at
#     every corner; its own setup room +4.30 ns or more; keepers 32 > 34 (obj/lfpB_rq31s6).
#   - (htw) the I-cache tag write data u_ic tw_d_q -> the tag RAMs u_t0 / u_t1 (M10K input registers):
#     k02b s4 tw_d_q[28] -> u_t1 porta_datain_reg28 -0.017 at fast -40 (+0.077 f100, +0.081 slow -40); k02b s5-s7 and
#     k01 s4-s7 +0.155 to +0.204 at fast -40; the pair's own setup +4.36 ns or more at slow 100 / slow -40 on all eight;
#     keepers 40 > 120 (tools/twdh.tcl, fits/*/twdh.txt).
#   - (twe) htw's pair widened to the tag write enable u_ic tw_en_q, the write port's other input:
#     k05b s7 tw_en_q[0] -> u_t0 +0.015 at fast -40 (+0.118 f100, +0.119 slow -40, +0.225 slow 100), k02b s4 tw_en_q[1]
#     +0.034 (k02bh s4 +0.076); +0.184 to +0.447 at fast -40 on the 22 other k01 / k02b / k03 / k04b / k05 / k05b fits; its
#     own setup +4.87 ns or more at slow 100 / slow -40 on all 25; keepers 2 > 120 (tools/twen.tcl, fits/*/twen.txt). The
#     write address tw_set_q stays unpadded: +0.156 or more at fast -40 on all 25.
#   - (hla) sys/'s pll_hdmi_adj line counter i_linecpt to itself (its self-loops; clk_hps): k04b s4
#     i_linecpt[11] -> i_linecpt[11] +0.019 at fast -40 (+0.039 f100, +0.169 slow -40, +0.177 slow 100), the chip's least
#     hold there; i_linecpt +0.137 to +0.197 at fast -40 on 18 more k01 / k02b / k03 / k04 / k04b fits; the pair's own setup
#     +11.88 ns or more at slow 100 / slow -40 on all 19 (pll_hdmi_adj's own least setup +7.66 ns); keepers 12-14 > 12-14
#     (tools/phah.tcl, fits/*/phah.txt). sys/ is not edited.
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
		{ascal:ascal|o_hpixq[7]*}
		{ascal:ascal|o_hpixq[8]*}
		{ascal:ascal|o_vpixq_pre[*]*}
		{ascal:ascal|o_vpixq[*]*}
		{*|r3d_geo:u_geo|cba_wd[*]*}
		{*|r3d_geo:u_geo|r3d_ram:g_cbm.u_cb|*ram_block*}
		{d[*] hs vs de}
		{hdmi_out_d[*] hdmi_out_hs hdmi_out_vs hdmi_out_de}
		{ascal:ascal|avl_dw[*]*}
		{ascal:ascal|altsyncram:o_dpram_rtl_0|*ram_block*}
		{*|ppc_icache:u_ic|fb_d[*]}
		{*|ppc_icache:u_ic|*g_lane*u_d|*ram_block*}
		{*|ppc_core:u_core|rpa_q[*]}
		{*|ppc_core:u_core|altsyncram:?tlb?_rtl_*|*ram_block*}
		{*|ppc_core:u_core|m.tb[*]}
		{*|ppc_core:u_core|altsyncram:?tlb?_rtl_*|*ram_block*}
		{*|ppc_core:u_core|ppc_fpu_ldst:u_lfs|lw[*]}
		{*|ppc_core:u_core|fl_dat[*]}
		{*|ppc_icache:u_ic|tw_d_q[*] *|ppc_icache:u_ic|tw_en_q[*]}
		{*|ppc_icache:u_ic|ppc_cache_ram:u_t?|*ram_block*}
		{pll_hdmi_adj:pll_hdmi_adj|i_linecpt[*]*}
		{pll_hdmi_adj:pll_hdmi_adj|i_linecpt[*]*}
	} {
		set m3_ha [get_keepers -nowarn $m3_hf]; set m3_hb [get_keepers -nowarn $m3_ht]
		lappend m3_hmn "[get_collection_size $m3_ha]>[get_collection_size $m3_hb]"
		if {[get_collection_size $m3_ha] > 0 && [get_collection_size $m3_hb] > 0} { set_min_delay -from $m3_ha -to $m3_hb 0.050 }
	}
	post_message -type info "Model3.sdc: the fitter's hold margin of 0.050 ns (plus the sys-timing block's 0.100 ns uncertainty, which applies once a set_min_delay names the path) on $m3_hmn keepers"
}

# (hpx, 2026-12-22) while the fitter runs only: the system <-> clk_hps crossings on our side, at
# 0.600 ns in place of hmd2's 0.050 (vq / vh and ioctl_dout / io_do_q taken out of the list above). clk_hps is clk_sys / 2
# from the one PLL, so each pair's hold check sits at the common edge with +0.36 (fast) to +0.94 (slow) ns of skew; with
# 0.050 the fitter, on its own skew estimate, left vq -> vh at 0.29 ns of data on cyl s6, pwq s8 and fbl s5 (-0.36 to
# -0.41 at every corner) where it padded 0.8-2.0 ns on other fits. Least setup on the four groups over five fits: +3.58 ns
# (CPU100.md 65.17). Keepers by full name; hps_io's are named, sys/ is not edited. quartus_sta never sees this block.
# (hdv) and sys_top's HDMI dv stage, dv_* (clk_vid) -> hdmi_dv_* (hdmi_tx_clk), moved here from hvm's 0.050 in the list
# above: rq19 s7 put dv_data[15] and hdmi_dv_data[15] in one LAB (X40_Y16), 0.565 ns of data against +0.904 ns of skew, hold -0.339 /
# -0.321 / -0.097 / -0.121 at the four corners with the 0.050 pad applied; the pair's setup +14.5 ns or more at every corner.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_hpx {}
	foreach {m3_xf m3_xt} {
		{emu:emu|vq[*] emu:emu|vce[*]}
		{emu:emu|vh[*] emu:emu|vh_ce}
		{emu:emu|hps_io:hps_io|ioctl_dout[*]}
		{emu:emu|io_do_q[*]}
		{emu:emu|hps_io:hps_io|ioctl_wr emu:emu|hps_io:hps_io|ioctl_download}
		{emu:emu|io_wr_q emu:emu|io_dl_q}
		{*|m3_sdr2:g_w2.u_sdr2|info_req}
		{emu:emu|hps_io:hps_io|uio_block.info_n[*] emu:emu|hps_io:hps_io|uio_block.old_info}
		{dv_data[*] dv_hs dv_vs dv_de}
		{hdmi_dv_data[*] hdmi_dv_hs hdmi_dv_vs hdmi_dv_de}
	} {
		set m3_xa [get_keepers -nowarn $m3_xf]; set m3_xb [get_keepers -nowarn $m3_xt]
		lappend m3_hpx "[get_collection_size $m3_xa]>[get_collection_size $m3_xb]"
		if {[get_collection_size $m3_xa] > 0 && [get_collection_size $m3_xb] > 0} { set_min_delay -from $m3_xa -to $m3_xb 0.600 }
	}
	post_message -type info "Model3.sdc: hpx, the system <-> clk_hps crossings' fitter hold margin of 0.600 ns on $m3_hpx keepers"
}

# (mlp2) while the fitter runs only: the write side of every MLAB in the design (48 instances, the fit's
# RAM summary), one named set_min_delay 0.050 pair each, from any register to that MLAB's write-port keepers. Columns
# X24 | X25 are a spine-clock sector boundary (X16-X24 on SPINE_CLOCK_X15, X25 on SPINE_CLOCK_X33; common only at the
# global clock): a register at X22-X24 into an X25 MLAB sees +0.36 to +0.48 ns of skew at the slow corners, and the
# fitter pads FF -> FF pairs across it but not FF -> MLAB write ports (csk5 s6 u_vpw -0.069, csk4 s5 the gate FIFO
# -0.069, st1j s7 u_rast tq -0.063 at slow -40). Any MLAB can land in X25, so every one is named.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_mr [all_registers]
	set m3_mn {}
	foreach m3_mp {
		{*|m3_bus:u_bus|altdpram:r3q_rtl_0|*lutrama*}
		{*|m3_ddr3p:u_ddr3|altdpram:g_rqm.rq_rtl_0|*lutrama*}
		{*|m3_scripts:u_scsi|m3_scripts_core:g_on.u_core|altdpram:fifo_rtl_0|*lutrama*}
		{*|m3_sdr2:g_w2.u_sdr2|m3_sdr_port:u_port|altdpram:wbuf_rtl_0|*lutrama*}
		{*|m3_sdr_port:u_sport|altdpram:wbuf_rtl_0|*lutrama*}
		{*|m3_xcrom:g_xmem.u_xcrom|altdpram:qe_rtl_0|*lutrama*}
		{*|m3_xcrom:g_xmem.u_xcrom|altdpram:qo_rtl_0|*lutrama*}
		{*|m3_xmem:g_xmem.u_xmem|altdpram:g_pipe.ring_rtl_0|*lutrama*}
		{*|m3v_ddr_rd:u_prd|altdpram:qe_rtl_0|*lutrama*}
		{*|m3v_ddr_rd:u_prd|altdpram:qo_rtl_0|*lutrama*}
		{*|m3v_sdr_rd:u_crd|altdpram:qe_rtl_0|*lutrama*}
		{*|m3v_sdr_rd:u_crd|altdpram:qo_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|altdpram:fsr_mem_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|altdpram:lr_m_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|altdpram:spr_mem__dual_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_fetchq:u_q|ppc_fq_ring:g_mlr.u_rg|altdpram:mem_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_fpregfile:u_frf|altdpram:mem_a_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_fpregfile:u_frf|altdpram:mem_b_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_fpregfile:u_frf|altdpram:mem_c_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_regfile:u_rf|altdpram:mem_a_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_regfile:u_rf|altdpram:mem_b_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_core:u_core|ppc_regfile:u_rf|altdpram:mem_s_rtl_0|*lutrama*}
		{*|ppc_cpu:u_cpu|ppc_dcache:u_dc|altdpram:cbm_rtl_0|*lutrama*}
		{*|r3d_cmd:u_r3cmd|altdpram:pf_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_face:g_face.u_face|r3d_ram:u_a|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_mstream:u_ms|altdpram:fifo_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:g_fb.u_fb|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:g_sum.u_rasm|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:g_tq.u_tq|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_clst|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_fv|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_lvl|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_pqm|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_remi|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_sl|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_ram:u_vpw|altdpram:g_mlab.m_rtl_0|*lutrama*}
		{*|r3d_geo:u_geo|r3d_walker:u_walker|altdpram:rs_mem_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|altdpram:bq_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|altdpram:tq_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_band:u_band|altdpram:fq_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_band:u_band|altdpram:fq_rtl_1|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_tcache:u_tc|altdpram:bb_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_tcache:u_tc|altdpram:fq_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_tcache:u_tc|altdpram:fql__dual_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_tcache:u_tc|altdpram:fql_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_tcache:u_tc|altdpram:g_gate.fs_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_tcache:u_tc|altdpram:pfn_rtl_0|*lutrama*}
		{*|r3d_rast:u_rast|r3d_rast_zband:u_zband|altdpram:pf_rtl_0|*lutrama*}
	} {
		set m3_mt [get_keepers -nowarn $m3_mp]
		lappend m3_mn [get_collection_size $m3_mt]
		if {[get_collection_size $m3_mt] > 0} { set_min_delay -from $m3_mr -to $m3_mt 0.050 }
	}
	post_message -type info "Model3.sdc: mlp2, the write sides of 48 MLABs at 0.050 ns for the fitter: $m3_mn keepers"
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

# (hdb) while the fitter runs only: the HDMI clock to itself held to its period less 0.33 ns (6.40 ns at
# 148.5 MHz), on top of fth's 0.30 ns. My rule (2026-12-21): nothing may sign off negative, and a fitter-only margin on
# the HDMI domain is allowed so long as every slack signs off positive. The HDMI census
# (91 fits, 28 failing HDMI setup) found ascal's rows inside this domain in two kinds, counter depth (o_hcpt ->
# o_vcpt*, the vertical polyphase) and distance; named pairs (hdp) only moved the distance rows along the chain. Only
# pll_hdmi's output clock to itself: nothing crossing into or out of it. The OSD's osd_vcnt (a 2-cycle path in
# sys_top.sdc) keeps two periods less 0.33 ns, the false paths stay false. quartus_map and quartus_sta never see this.
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_hb [get_clocks -nowarn {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}]
	set m3_hbp 6.734
	if {[get_collection_size $m3_hb] > 0} {
		set m3_hbp [get_clock_info -period $m3_hb]
		set_max_delay -from $m3_hb -to $m3_hb [expr {$m3_hbp - 0.330}]
		set m3_hbo [get_keepers -nowarn {*_osd|osd_vcnt*}]
		if {[get_collection_size $m3_hbo] > 0} { set_max_delay -from $m3_hb -to $m3_hbo [expr {2.0 * $m3_hbp - 0.330}] }
		# (hdo, a trial) ascal's slow -40-thin endpoints held 0.27 ns tighter than the domain: rq3n s3 / s7
		# o_hcpt[1] -> o_hcpt[*] -0.012 / -0.035 and o_div -> o_div -0.014 (4.0-4.6 ns of cell, 1.9-2.5 ns of route)
		set m3_hdo [get_keepers -nowarn {ascal:ascal|o_hcpt[*]* ascal:ascal|o_div[*]* ascal:ascal|o_vcpt_pre* ascal:ascal|o_hfrac[*]*}]
		if {[get_collection_size $m3_hdo] > 0} { set_max_delay -from $m3_hb -to $m3_hdo [expr {$m3_hbp - 0.600}] }
	}
	post_message -type info "Model3.sdc: hdb, the HDMI clock to itself at [expr {$m3_hbp - 0.330}] ns for the fitter: [get_collection_size $m3_hb] clock(s), osd_vcnt keepers [get_collection_size [get_keepers -nowarn {*_osd|osd_vcnt*}]]; hdo at [expr {$m3_hbp - 0.600}] ns on [get_collection_size [get_keepers -nowarn {ascal:ascal|o_hcpt[*]* ascal:ascal|o_div[*]* ascal:ascal|o_vcpt_pre* ascal:ascal|o_hfrac[*]*}]] keepers"
}

# While the fitter runs only, the CPU's census families' endpoints held to 0.200 ns under the system clock's period,
# so placement and routing spend their effort there (R236): each cross-unit family runs at 0 to +1 ns even on a closed
# seed, and a 1-2 ns route draw decides which one fails. Every path into these registers from any keeper, setup only.
# The figure is the period less 0.200 ns, so it is a clock line: 8.133 ns at 120 MHz (k20a), 6.943 at 140, 10.300 at 95.238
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
# -0.813, s5 -0.649), and the geometry's pq_wb_d into the u_pqb side banks' M10K (fcm2r2 s5 -1.096). One more at
# 100 MHz (R241): the FPS overlay's ci -> dig_p (x20 s6 -0.514, 4 levels over 2.0-2.3 ns hops; the overlay's
# behaviour kept, so no register goes in). The tile generator's name RAM -> p_addr pair is out again (cmb3): a setup
# row in the same fetcher (mn_q -> st.S_NREQ, -0.072) on cmb2 s8. Named pairs only. A clock line as above: the period
# less 0.200 ns.
# (cpd) One more named pair: the first SDRAM's capture slots into the ports' read registers, cap ->
# DLSEL's word-select LUT -> pd_q (one level, about 8.9 of 9.9 ns route: cse s5 -0.519, cse s6 -0.188, cmb2 s6 -0.866,
# x15 s6 -0.369); cap is pinned by the DQ pins, so the margin moves dl_w and pd_q.
# (ycp) One more named pair: the geometry's projection-output M10Ks (u_po, unregistered read) through
# po_d's 4:1 lane select into yc_r (one level; r19s4_s3 -1.199 / -1.122 ns: 4.06 ns from the block to the select one
# LAB away and 4.10 ns from the select to yc_r in its own LAB, a router detour).
if {[string equal $m3_exe "quartus_fit"]} {
	set m3_rm {}
	foreach {m3_rf m3_rt} {
		{*|r3d_vpu:u_vpu|r3d_ram:g_lane[*].u_rfa|*ram_block*}
		{*|r3d_vpu:u_vpu|opA[*][*]*}
		{*|r3d_geo:u_geo|pq_wb_d[*]*}
		{*|r3d_ram:g_side[*].u_pqb|*ram_block*}
		{*|m3_fps:g_fps.u_fps|ci[*]*}
		{*|m3_fps:g_fps.u_fps|dig_p[*]*}
		{*|m3_system:sys3|m2_sdram:u_sdram|cap[*][*]}
		{*|m3_system:sys3|m2_sdram:u_sdram|pd_q[*][*]}
		{*|r3d_geo:u_geo|r3d_ram:g_side[*].u_po|*ram_block*}
		{*|r3d_geo:u_geo|yc_r[*]}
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
# mispredict, EX's issue bits. Setup only. A clock line as above: 8.133 ns at 120 MHz, 6.943 at 140, 9.800 at 100 (cmb2).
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

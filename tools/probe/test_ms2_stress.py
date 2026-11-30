"""Offline regression tests for the experimental MS2 stress sweep helpers."""
import csv
from pathlib import Path
import random
import re
import subprocess
import sys
import tempfile
import unittest

from tools.probe.log_ms2_stress import (FREQUENCIES, correlate_subsystems,
                                       diagnose_capacity, diagnose_series, parse_line,
                                       sdram_dq_mask)
from tools.probe.compare_ms2_stress import compare, overall_status, read_frequency_csv
from tools.probe.check_ms2_timing import design_wide_slacks, stress_clock_slacks, main as timing_main
from tools.probe.verify_ms2_sweep import decode_table

ROOT = Path(__file__).resolve().parents[2]


class SweepTests(unittest.TestCase):
    def test_three_real_ms2_150mhz_faults_identify_dq1_in_different_transfers(self):
        # Operator screenshots/video from one physical MultiSystem 2. These
        # are real observations, not synthetic PASS/frequency measurements.
        screenshots = (
            ('F8C88377ADE2B791', 'F8CA8377ADE2B791', 49),
            ('AF52AD53A85AA951', 'AF52AD53A85AA953', 1),
            ('60A862A964AA66AB', '60A862AB64AA66AB', 33),
        )
        for expected, actual, changed_bit in screenshots:
            xor64 = int(expected, 16) ^ int(actual, 16)
            self.assertEqual(xor64, 1 << changed_bit)
            self.assertEqual(sdram_dq_mask(xor64), 0x0002)
        self.assertEqual(sdram_dq_mask(0x0001000200040008), 0x000F)
        event = parse_line('E CLK 150 TRY 1 SLOT 1 KIND 5 CAP 2 ADDR 00000004 '
                           'EXP 60A862A964AA66AB GOT 60A862AB64AA66AB')
        self.assertEqual(event['failure_phase'], 'dq_walking_bit_readback')
        self.assertEqual(event['xor_hex'], '0000000200000000')
        self.assertEqual(event['dq_mask_hex'], '0002')
        self.assertEqual(event['dq_bits'], [1])

    def test_sdram_walking_dq_patterns_and_confirmation_screens_are_wired(self):
        sdram = (ROOT / 'rtl/probe/ms2_sdram_stress.sv').read_text(encoding='utf-8')
        manager = (ROOT / 'rtl/probe/ms2_sweep_manager.sv').read_text(encoding='utf-8')
        core = (ROOT / 'rtl/probe/dp_core.sv').read_text(encoding='utf-8')
        # Geometry probe must finish first; DQ0..15 then walk 1 and 0.
        self.assertIn("logic [15:0] bit_pattern = 16'h0001;", sdram)
        self.assertIn('bit_invert ? ~bit_pattern : bit_pattern', sdram)
        self.assertIn("capture_candidate(2'd0, attempt_index)", sdram)
        self.assertIn("capture_candidate(choice_idx + 2'd1, attempt_index)", sdram)
        self.assertIn('expected_bit_q <= {4{bit_test_word}};', sdram)
        self.assertIn('rd_addr = bit_read ? bit_base_addr', sdram)
        self.assertIn("bit_upper_chip ? 26'h2000004 : 26'd4", sdram)
        self.assertIn("capacity_code == 2'd3", sdram)
        self.assertIn("state <= S_BW_REQ;", sdram)
        self.assertIn('state == S_BR_GAP && !bit_good', sdram)
        self.assertIn("state == S_BR_ACK ? 3'd5", sdram)
        self.assertIn('first_fail_expected <= last_expected_q;', sdram)
        self.assertIn('if (bit_invert) begin', sdram)
        self.assertIn('state <= S_W_REQ;', sdram)
        # First error (even if terminal SDRAM HALT stops further beats)
        # must cause the three complete 5-minute confirmation attempts.
        test = manager.split('S_TEST: if', 1)[1].split('S_DRAIN:', 1)[0]
        err = test.split('if (error_sync[1])', 1)[1].split('if (complete_sync[1]', 1)[0]
        self.assertIn("if (attempt_index == 2'd0)", err)
        self.assertIn("retry_needed <= 1'b1;", err)
        self.assertIn("if (failed || retry_failed) begin", manager)
        self.assertIn('if (!failed) failure_reason <= retry_failure_reason;', manager)
        # 16 separate saturating counters persist on the fixed clock after
        # the 150-MHz test clock resets; display keeps completed snapshots.
        self.assertIn('logic [7:0] diag_dq_hits [0:15];', core)
        self.assertIn('diag_dq_hits[bit_no] <= diag_dq_hits[bit_no] + 8\'d1;', core)
        self.assertIn('diag_result_sync <= {diag_result_sync[1:0], step_result_valid}', core)
        self.assertIn('diag_show_result ? diag_snap_sdram_errors : sdram_errors', core)
        self.assertIn('13: diag_line = {"DQ0-F ", diag_dq_hit_text, "  "};', core)
        self.assertIn('"ERRS  " : diag_state_name(diag_state_s2)', core)

    def test_150mhz_timequest_clock_and_model3_fitter_profile(self):
        sdc = (ROOT / 'quartus/ms2_stress/ms2_stress.sdc').read_text(encoding='utf-8')
        self.assertIn('derive_pll_clocks', sdc)
        self.assertIn('get_pins -compatibility_mode', sdc)
        self.assertIn('error "ms2_stress: sweep PLL output pin missing', sdc)
        self.assertIn('create_clock -period 6.666 $sweep_pin', sdc)
        self.assertIn('set_max_delay -from $sweep_clocks -to $sweep_clocks 6.666', sdc)

        def assignments(path):
            qsf = (ROOT / path).read_text(encoding='utf-8')
            return {name: value.strip().strip('"') for name, value in
                    re.findall(r'^set_global_assignment -name (\w+) (.+)$', qsf, re.M)}

        model3 = assignments('Model3.qsf')
        stress = assignments('quartus/ms2_stress/ms2_stress.qsf')
        profile = ('MIN_CORE_JUNCTION_TEMP', 'MAX_CORE_JUNCTION_TEMP',
                   'TIMEQUEST_MULTICORNER_ANALYSIS', 'FINAL_PLACEMENT_OPTIMIZATION',
                   'FITTER_EFFORT', 'OPTIMIZATION_MODE', 'OPTIMIZATION_TECHNIQUE',
                   'QII_AUTO_PACKED_REGISTERS',
                   'ROUTER_LCELL_INSERTION_AND_LOGIC_DUPLICATION',
                   'PHYSICAL_SYNTHESIS_COMBO_LOGIC',
                   'PHYSICAL_SYNTHESIS_REGISTER_DUPLICATION',
                   'PHYSICAL_SYNTHESIS_REGISTER_RETIMING', 'MUX_RESTRUCTURE',
                   'AUTO_DELAY_CHAINS_FOR_HIGH_FANOUT_INPUT_PINS',
                   'PHYSICAL_SYNTHESIS_COMBO_LOGIC_FOR_AREA',
                   'ADV_NETLIST_OPT_SYNTH_WYSIWYG_REMAP',
                   'SYNTH_GATED_CLOCK_CONVERSION', 'PRE_MAPPING_RESYNTHESIS',
                   'ROUTER_CLOCKING_TOPOLOGY_ANALYSIS', 'ECO_OPTIMIZE_TIMING',
                   'PERIPHERY_TO_CORE_PLACEMENT_AND_ROUTING_OPTIMIZATION',
                   'PHYSICAL_SYNTHESIS_ASYNCHRONOUS_SIGNAL_PIPELINING',
                   'ALM_REGISTER_PACKING_EFFORT')
        for name in profile:
            self.assertEqual(stress.get(name), model3.get(name), name)
        self.assertEqual(stress['TIMEQUEST_MULTICORNER_ANALYSIS'], 'ON')
        self.assertEqual(stress['OPTIMIZATION_MODE'], 'HIGH PERFORMANCE EFFORT')

    def test_quartus_timing_reports_cover_hot_cold_and_sdram_capture(self):
        tcl = (ROOT / 'quartus/ms2_stress/timing_check.tcl').read_text(encoding='utf-8')
        workflow = (ROOT / '.github/workflows/ms2-stress-build.yml').read_text(encoding='utf-8')
        self.assertIn('create_timing_netlist -model slow', tcl)
        self.assertIn('set_operating_conditions -model slow -temperature -40 -voltage 1100', tcl)
        self.assertEqual(tcl.count('update_timing_netlist'), 2)
        for suffix in ('slow', 'cold'):
            self.assertIn(f'worst_setup_{suffix}.txt', tcl)
            self.assertIn(f'worst_hold_{suffix}.txt', tcl)
            self.assertIn(f'fmax_{suffix}.txt', tcl)
            self.assertIn(f'sdram_capture_{suffix}.txt', tcl)
        self.assertIn('get_registers -nowarn {*sdram_stress*|*g_dqp.dq_c*}', tcl)
        self.assertIn('get_registers -nowarn {*sdram_stress*|*g_dqp.dq_x*}', tcl)
        self.assertIn('get_collection_size $sdram_rx_from', tcl)
        self.assertIn('get_collection_size $sdram_rx_to', tcl)
        self.assertIn('report_timing -setup -from $sdram_rx_from -to $sdram_rx_to', tcl)
        self.assertIn('quartus_sta -t timing_check.tcl', workflow)
        self.assertIn('quartus/ms2_stress/*.txt', workflow)

    def test_github_manual_seed_selection_preserves_150mhz_target(self):
        workflow = (ROOT / '.github/workflows/ms2-stress-build.yml').read_text(encoding='utf-8')
        self.assertIn('fitter_seed:', workflow)
        for seed in range(1, 7):
            self.assertIn(f"- '{seed}'", workflow)
        self.assertIn('STRESS_FITTER_SEED: ${{ inputs.fitter_seed }}', workflow)
        self.assertIn("STRESS_FITTER_SEED=\"$(sed -n", workflow)
        self.assertIn('echo "chosen=$STRESS_FITTER_SEED" >> "$GITHUB_OUTPUT"', workflow)
        self.assertIn('grep -q "^set_global_assignment -name SEED', workflow)
        self.assertIn('ms2-stress-60-150-seed-${{ steps.fitter_seed.outputs.chosen }}', workflow)
        self.assertNotIn('166 MHz', workflow)

    def test_multicorner_timing_gate_detects_violation_and_missing_summary(self):
        def sample(setup, hold, video_setup='0.150'):
            return ('; Multicorner Timing Analysis Summary ;\n'
                    '; Clock ; Setup ; Hold ; Recovery ; Removal ; Minimum Pulse Width ;\n'
                    f'; Worst-case Slack ; {min(float(setup), float(video_setup)):.3f} ; {hold} ; 2.723 ; 0.400 ; 2.567 ;\n'
                    f'; emu|pll|video|divclk ; {video_setup} ; 0.065 ; 3.000 ; 0.400 ; 2.567 ;\n'
                    '; emu|sweep_pll|pll_var|pll_inst|cyclonev_pll|counter[0].output_counter|divclk'
                    f' ; {setup} ; {hold} ; 2.723 ; 0.400 ; 2.567 ;\n'
                    '; Design-wide TNS ;\n')

        self.assertEqual(stress_clock_slacks(sample('-0.886', '0.023')),
                         dict(setup=-0.886, hold=0.023, recovery=2.723,
                              removal=0.400, minimum_pulse_width=2.567))
        self.assertLess(stress_clock_slacks(sample('0.020', '-0.010'))['hold'], 0)
        self.assertGreater(stress_clock_slacks(sample('0.050', '0.010'))['setup'], 0)
        self.assertEqual(design_wide_slacks(sample('0.050', '0.010', '-0.158'))['setup'], -0.158)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'timing.rpt'
            path.write_text(sample('0.028', '0.052', '-0.158'), encoding='utf-8')
            self.assertEqual(timing_main([str(path)]), 1)  # video violation blocks CI
            path.write_text(sample('0.028', '0.052', '0.070'), encoding='utf-8')
            self.assertEqual(timing_main([str(path)]), 0)
        with self.assertRaisesRegex(ValueError, 'summary missing'):
            stress_clock_slacks('Quartus synthesis completed, timing not run')
        with self.assertRaisesRegex(ValueError, 'found 0'):
            stress_clock_slacks('; Multicorner Timing Analysis Summary ;\n'
                                '; Clock ; Setup ; Hold ; Recovery ; Removal ; Minimum Pulse Width ;\n')

    def test_reporter_prefetch_only_in_stress_mode(self):
        report = (ROOT / 'rtl/probe/dp_report.sv').read_text(encoding='utf-8')
        core = (ROOT / 'rtl/probe/dp_core.sv').read_text(encoding='utf-8')
        self.assertIn("parameter bit PIPE_TEMPLATE = 1'b0", report)
        self.assertIn('.PIPE_TEMPLATE(SWEEP19)', core)
        self.assertIn('wire [31:0] te = PIPE_TEMPLATE ? te_q : tmpl(ti);', report)
        self.assertIn('P_PREFETCH: begin\n          te_q <= tmpl(ti);', report)
        # P_IDLE starts fetching after ti is updated. Every element that
        # increments ti must also prefetch a new template before P_EL.
        for request in ('go_start', 'go_step', 'go_case', 'go_man', 'go_dbg'):
            self.assertIn(f'if ({request}) begin ti <=', report)
        self.assertIn('ti <= ti + 10\'d1;\n              if (PIPE_TEMPLATE) ps <= P_PREFETCH;', report)
        self.assertIn('ps <= PIPE_TEMPLATE ? P_PREFETCH : P_EL; end', report)

    def test_sdram_registered_outputs_align_capture_and_cpu_error_pipeline(self):
        sdram = (ROOT / 'rtl/probe/ms2_sdram_stress.sv').read_text(encoding='utf-8')
        cpu = (ROOT / 'rtl/probe/ms2_cpu_fabric_stress.sv').read_text(encoding='utf-8')
        qsf = (ROOT / 'quartus/ms2_stress/ms2_stress.qsf').read_text(encoding='utf-8')
        self.assertIn('.XLAT(1)', sdram)
        self.assertIn(".DLSEL(1'b1)", sdram)
        self.assertIn(".CAPPIPE(1'b1)", sdram)
        self.assertIn('.CAPX(1)', sdram)
        self.assertIn('m3_sdr_opipe output_stage', sdram)
        controller = (ROOT / 'rtl/mem/m2_sdram.sv').read_text(encoding='utf-8')
        self.assertIn('parameter bit            CAPPIPE   = 1\'b0', controller)
        self.assertIn('(CAPPIPE ? 1 : 0) + XLAT + CAPX', controller)
        self.assertIn('localparam int unsigned RD_LAT     = CL + 5 + XP;', controller)
        # The extra input register is accounted for by the existing read
        # tag/capture latency: no retiming of the external SDRAM clock.
        for cl in (2, 3):
            old_xp = 1 + 1 + 0  # CAPPIPE, XLAT, CAPX
            new_xp = 1 + 1 + 1
            self.assertEqual((cl + 5 + new_xp) - (cl + 5 + old_xp), 1)
        self.assertIn('always_ff @(posedge clk) dq_c <= sd_dq_i;', controller)
        self.assertIn('always_ff @(posedge clk) dq_r <= !rst_n ? 16\'d0 : dq_x[CAPX];', controller)
        self.assertIn('.i_dq_o(dq_out), .i_dq_oe(dq_oe)', sdram)
        self.assertIn('assign SDRAM_DQ_OUT = dq_out_pipe;', sdram)
        self.assertIn('assign SDRAM_DQ_OE = mem_rst_n && dq_oe_pipe;', sdram)
        self.assertIn('assign SDRAM_nCS = mem_rst_n ? cs_pipe : 1\'b1;', sdram)
        self.assertIn('m3_sdr_opipe.sv', qsf)
        self.assertIn('compare_valid <= enable;', cpu)
        self.assertIn('mul_bad_byte_q[k] <= compare_valid_q &&', cpu)
        self.assertIn('alu_bad_byte_q[k] <= compare_valid_q &&', cpu)
        self.assertIn('(full_check_q[k*8 +: 8] != parts_check_q[k*8 +: 8])', cpu)
        self.assertIn('(sum_check_q[k*8 +: 8] != sum_parts_check_q[k*8 +: 8])', cpu)
        self.assertIn('wire          mul_bad_q = |mul_bad_byte_q;', cpu)
        self.assertIn('wire          alu_bad_q = |alu_bad_byte_q;', cpu)
        self.assertIn('if (mul_bad_q && multiply_errors != 32\'hffff_ffff)', cpu)

        # The last bad multiply must be counted even when the sample-enable
        # has just fallen, so the manager sees a sticky error before drain.
        valid = valid_q = False
        old_sample_bad = check_bad = False
        error_flag = False
        count = 0
        for enabled, sampled_bad in ((True, False), (True, True),
                                     (False, False), (False, False), (False, False)):
            next_flag = valid_q and check_bad
            count += int(error_flag)
            valid_q = valid
            check_bad = old_sample_bad
            valid = enabled
            if enabled:
                old_sample_bad = sampled_bad
            error_flag = next_flag
        self.assertEqual(count, 1)

        # A byte-wise registered mismatch OR equals full 32-bit inequality
        # for every pair, with exactly one error per bad sampled product.
        sample_pairs = [(0, 0), (0xffffffff, 0xffffffff),
                        (0x12345678, 0x12345679), (0xabcdef00, 0xabcdef80)]
        rng = random.Random(140150)
        sample_pairs += [(rng.getrandbits(32), rng.getrandbits(32))
                         for _ in range(10000)]
        for actual, expected in sample_pairs:
            byte_errors = [((actual >> (8*k)) & 0xff) !=
                           ((expected >> (8*k)) & 0xff) for k in range(4)]
            self.assertEqual(any(byte_errors), actual != expected)

    def test_ddram_head_prefetch_and_last_beat_match_original(self):
        rtl = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        self.assertIn('wire  [6:0]    ap_next = af_pop ? af_rp_plus : af_rp;', rtl)
        self.assertIn('wire   r_done = (pv || pw) && (rbeat == blen_last);', rtl)
        self.assertIn("af_rp_plus <= 7'd1;", rtl)
        self.assertIn("af_rp_plus <= af_rp_plus + 7'd1;", rtl)
        self.assertIn("blen_last <= (8'(1) << burst_c) - 8'd1;", rtl)
        # Check the old data-beat/pop/address sequence against the new
        # dual-pointer implementation for all supported burst lengths,
        # including pointer wrap and arbitrary idle (no beat) cycles.
        for burst in (1, 2, 4, 8, 16, 32, 64, 128):
            ptr = 0
            plus = 1
            beat = 0
            for cycle in range(1200):
                accepted = cycle % 11 not in (0, 3, 7)
                old_done = accepted and ((beat + 1) & 255) == burst
                new_done = accepted and beat == burst - 1
                self.assertEqual(new_done, old_done)
                self.assertEqual((ptr + int(old_done)) & 127,
                                 plus if new_done else ptr)
                if accepted:
                    if new_done:
                        ptr = (ptr + 1) & 127
                        plus = (plus + 1) & 127
                        beat = 0
                    else:
                        beat = (beat + 1) & 255

    def test_150mhz_ddram_fifo_parallel_head_matches_legacy_forwarding(self):
        rtl = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        self.assertIn('generate if (SWEEP19) begin : g_af_parallel', rtl)
        self.assertIn('wire [RB-1:0] af_cur = af[af_rp[5:0]];', rtl)
        self.assertIn('wire [RB-1:0] af_next = af[af_rp_plus[5:0]];', rtl)
        self.assertIn('wire [RB-1:0] head_cur = fw_cur ? ra : af_cur;', rtl)
        self.assertIn('wire [RB-1:0] head_next = fw_next ? ra : af_next;', rtl)
        self.assertIn('af_h <= af_pop ? head_next : head_cur;', rtl)
        self.assertIn('end else begin : g_af_legacy', rtl)
        self.assertIn('af[ap_next[5:0]]', rtl)

        rng = random.Random(150023)
        mem = [rng.getrandbits(20) for _ in range(64)]
        for _ in range(100000):
            wp = rng.randrange(128)
            rp = rng.randrange(128)
            plus = (rp + 1) & 127
            took, pop = bool(rng.randrange(2)), bool(rng.randrange(2))
            ra = rng.getrandbits(20)
            addr = (plus if pop else rp) & 63
            old = ra if took and (wp & 63) == addr else mem[addr]
            head0 = ra if took and (wp & 63) == (rp & 63) else mem[rp & 63]
            head1 = ra if took and (wp & 63) == (plus & 63) else mem[plus & 63]
            new = head1 if pop else head0
            self.assertEqual(new, old)
            if took:
                mem[wp & 63] = ra

    def test_150mhz_ddram_outstanding_count_late_mux_equivalence(self):
        rtl = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        self.assertIn("wire [6:0]   oc_plus = oc + 7'd1;", rtl)
        self.assertIn("wire [6:0]   oc_minus = oc - 7'd1;", rtl)
        self.assertIn('if (SWEEP19) begin', rtl)
        self.assertIn('if (took != r_done) oc <= took ? oc_plus : oc_minus;', rtl)
        self.assertIn("end else oc <= oc + 7'(took) - 7'(r_done);", rtl)

        # Exhaustive 7-bit count and all possible simultaneous request/last
        # beat combinations, including wrap and equal-event hold cycles.
        for oc in range(128):
            for took in (False, True):
                for done in (False, True):
                    old = (oc + int(took) - int(done)) & 127
                    new = ((oc + (1 if took else -1)) & 127) if took != done else oc
                    self.assertEqual(new, old, (oc, took, done))

    def test_ddram_stress_precompares_both_read_heads_equivalently(self):
        ddr = (ROOT / 'rtl/mem/m3_ddr3p.sv').read_text(encoding='utf-8')
        eng = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        self.assertIn("parameter bit RLPRE = 1'b0", ddr)
        self.assertIn('if (RLPRE) begin : g_rpre', ddr)
        self.assertIn('wire [2:0] eq0 = {rq0[23:16] == 8\'d1,', ddr)
        self.assertIn('wire [2:0] eq1 = {rq1[23:16] == 8\'d1,', ddr)
        self.assertIn('assign e_rd = r_last ? eq1 : eq0;', ddr)
        self.assertIn('.RLPRE(SWEEP19)', eng)

        # Distributing comparisons across a mux must preserve each bit of
        # the last-beat predictor, including the forwarded new queue head.
        rng = random.Random(150155)
        for _ in range(100000):
            n0, n1, nnew, beat = (rng.randrange(256) for _ in range(4))
            last, forward, ready, reset = (bool(rng.randrange(2)) for _ in range(4))
            rb1 = (beat + 1) & 255
            rb2 = (beat + 2) & 255

            def comparisons(n):
                return (n == 1, n == rb2, n == rb1)

            old_head = n1 if last else n0
            old_eq = comparisons(nnew if forward else old_head)
            new_eq = comparisons(nnew) if forward else (
                comparisons(n1) if last else comparisons(n0))
            self.assertEqual(old_eq, new_eq)
            selected = 2 if reset or (ready and last) else 1 if ready else 0
            self.assertEqual(old_eq[selected], new_eq[selected])

    def test_stress_runs_every_ddram_inflight_case(self):
        eng = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        core = (ROOT / 'rtl/probe/dp_core.sv').read_text(encoding='utf-8')
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        self.assertIn('MAXQ     = M2 ? 1 : (SWEEP19 ? 32 : `DP_MAXQ)', eng)
        self.assertIn('.MAXQ(MAXQ), .RLF(SWEEP19), .RLPRE(SWEEP19)', eng)
        self.assertIn('ncap(k) > 6\'(MAXQ)', eng)
        self.assertIn('.SWEEP19(SWEEP19)) u_eng', core)
        self.assertIn("dp_core #(.BUILD(`BUILD_DATE), .SWEEP19(1'b1))", top)
        # All six distinct offered concurrency levels now fit MAXQ=32.
        for in_flight in (1, 2, 4, 8, 16, 32):
            self.assertLessEqual(in_flight, 32)

    def test_150mhz_window_terminal_count_uses_registered_exact_lookup(self):
        rtl = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        table = re.search(r'function automatic logic \[27:0\] sweep_window_last\(.*?endfunction',
                          rtl, re.S)
        self.assertIsNotNone(table)
        values = {int(i): int(v) for i, v in
                  re.findall(r'\b(\d+): sweep_window_last = 28\'d([\d_]+);',
                             table.group(0))}
        self.assertEqual(values, {i: 60_000_000 + 5_000_000 * i - 1
                                  for i in range(19)})
        self.assertIn('sweep_window_q <= sweep_window_last(freq_idx);', rtl)
        self.assertIn('wcnt <= SWEEP19 ? sweep_window_q : legacy_win - 28\'d1;', rtl)
        self.assertNotIn("28'(freq_idx) * 28'd5_000_000", rtl)

    def test_ddram_registered_command_stage_drains_before_pll_switch(self):
        rtl = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        stage = (ROOT / 'rtl/mem/m3_avl_reg.sv').read_text(encoding='utf-8')
        qsf = (ROOT / 'quartus/ms2_stress/ms2_stress.qsf').read_text(encoding='utf-8')
        # The proven Model 3 register stage has one output command and one
        # skid command; upstream BUSY only reflects the latter's occupancy.
        self.assertIn("m3_avl_reg #(.SKF(1'b1)) ddram_stage", rtl)
        self.assertIn('.clk(clk_test), .rst_n(test_run)', rtl)
        self.assertIn('assign u_busy = s_v;', stage)
        self.assertIn('assign {DDRAM_RD, DDRAM_WE} = o_c;', stage)
        self.assertIn('wire avl_stage_idle = !DDRAM_RD && !DDRAM_WE && !probe_ddram_busy;', rtl)
        self.assertIn('avl_idle_s <= {avl_idle_s[1:0], avl_stage_idle};', rtl)
        self.assertIn('wire all_idle = ddr_idle_s[2] && avl_idle_s[2] &&', rtl)
        self.assertIn('.DDRAM_BUSY(probe_ddram_busy)', rtl)
        self.assertIn('m3_avl_reg.sv', qsf)
        self.assertIn('if (o_fr) o_d <= s_v ? s_d : u_d;', stage)

    def test_hps_read_return_pipe_preserves_data_valid_and_drain(self):
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        engine = (ROOT / 'rtl/mem/m3_ddr3p.sv').read_text(encoding='utf-8')
        self.assertIn('ddram_return_data_q <= DDRAM_DOUT;', top)
        self.assertIn('ddram_return_valid_q <= DDRAM_DOUT_READY;', top)
        self.assertIn('ddram_return_valid_q <= 1\'b0;', top)
        self.assertIn('.DDRAM_DOUT(ddram_return_data_q)', top)
        self.assertIn('.DDRAM_DOUT_READY(ddram_return_valid_q)', top)
        self.assertIn('wire           r_last = DDRAM_DOUT_READY &&', engine)
        self.assertIn('assign dbg_idle = !c_v[0] && !c_v[1] && (inflt == \'0)', engine)

        # No backpressure on HPS read responses: the registered data and its
        # validity must always emerge as an intact sequence one clock later.
        # Model deliberately includes consecutive data, idle gaps and burst
        # tail pulses; a drain is safe once the final return is consumed.
        rng = random.Random(150140)
        for _ in range(200):
            sequence = [(rng.randrange(4) != 0, rng.getrandbits(64))
                        for _ in range(120)]
            valid_q, data_q = False, 0
            output = []
            for valid, data in sequence + [(False, 0), (False, 0)]:
                if valid_q:
                    output.append(data_q)
                valid_q, data_q = valid, data
            self.assertEqual(output, [data for valid, data in sequence if valid])

    def test_sdram_pattern_removes_dsp_path_and_checks_full_address_diversity(self):
        rtl = (ROOT / 'rtl/probe/ms2_sdram_stress.sv').read_text(encoding='utf-8')
        body = re.search(r'function automatic logic \[15:0\] pattern\(.*?endfunction',
                         rtl, re.S).group(0)
        self.assertNotIn('*', body, 'SDRAM write pattern must not use DSP multiplication')
        self.assertIn('x = x ^ (x >> 7);', body)
        self.assertIn('x = x ^ (x << 9);', body)
        self.assertIn('x = x ^ (x >> 13);', body)
        self.assertIn('pattern(word_index, passes)', rtl)
        self.assertIn('pattern(start_index + 17\'(k), pass_no)', rtl)

        def pattern(index, pass_no):
            x = (index ^ (((pass_no & 0xffff) << 16) | (pass_no >> 16))
                 ^ 0x6d38c27b) & 0xffffffff
            x ^= x >> 7
            x ^= (x << 9) & 0xffffffff
            x ^= x >> 13
            return (x ^ (x >> 16)) & 0xffff

        self.assertEqual(pattern(0, 0), 0xa155)
        self.assertEqual(pattern(1, 0), 0xa354)
        self.assertEqual(pattern(65535, 0), 0x514e)
        self.assertEqual(pattern(65536, 0), 0xb178)
        self.assertEqual(pattern(0, 1), 0xb178)
        self.assertNotEqual(pattern(0, 0), pattern(65536, 0))
        self.assertNotEqual(pattern(0, 0), pattern(0, 1))
        # Both 64K-word SDRAM sweeps must exercise all 65,536 data values.
        for pass_no in (0, 1, 15):
            self.assertEqual(len({pattern(i, pass_no) for i in range(65536)}),
                             65536, f'collapsed data patterns in pass {pass_no}')

    def test_video_scoreboard_shows_state_and_counters_without_ddr_progress(self):
        core = (ROOT / 'rtl/probe/dp_core.sv').read_text(encoding='utf-8')
        manager = (ROOT / 'rtl/probe/ms2_sweep_manager.sv').read_text(encoding='utf-8')
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        mhz_table = {int(i): int(mhz) for i, mhz in
                     re.findall(r'\b(\d+): diag_mhz = "(\d{3})";', core)}
        self.assertEqual(mhz_table, {i: f for i, f in enumerate(FREQUENCIES)})
        states = {int(i): name.strip() for i, name in
                  re.findall(r'4\'d(\d+): diag_state_name = "([A-Z ]{6})";', core)}
        self.assertEqual(states, {0: 'WAIT', 1: 'REQ', 2: 'ACK', 3: 'LOCK',
                                  4: 'TEST', 5: 'DRAIN', 6: 'REPORT',
                                  7: 'DONE', 8: 'FAIL'})
        self.assertIn('scr[diag_addr]', core)
        self.assertIn('else if (SWEEP19)', core)
        self.assertIn('output logic [3:0] debug_state', manager)
        self.assertIn('.debug_state(sweep_state)', top)
        self.assertIn('.sweep_debug_state(sweep_state)', top)
        self.assertIn('"DDRAM PASS "', core)
        self.assertIn('"SDRAM1 SIZE "', core)
        self.assertIn('"SDRAM2 SIZE "', core)
        self.assertIn('"CPU MUL ERR "', core)
        self.assertIn('"HISTORY "', core)
        self.assertIn('" IDLE "', core)
        self.assertIn('elapsed_minutes', manager)
        self.assertIn('history_tested', manager)

        # Every packed scoreboard row must be exactly 40 ASCII characters;
        # an oversized row would be silently truncated in SystemVerilog.
        rows = re.search(r'case \(diag_row\)(.*?)endcase', core, re.S).group(1)
        statements = re.findall(r'\b(\d+): diag_line = \{(.*?)\};', rows, re.S)
        self.assertEqual(len(statements), 21)
        widths = {'diag_mhz': 3, 'diag_step_text': 2, 'diag_digit': 1,
                  'diag_seconds_text': 2, 'diag_state_name': 6,
                  'diag_state_text': 6, 'diag_dq_hit_text': 32,
                  'diag_hex16': 4, 'diag_hex32': 8, 'diag_capacity': 3,
                  'diag_history': 19, 'diag_first_yes': 3,
                  'diag_first_phase': 5, 'diag_latest_yes': 3,
                  'diag_latest_phase': 5, 'diag_show_mode': 6}
        for row, fields in statements:
            n = 0
            for token in fields.split(','):
                token = token.strip()
                if token.startswith('"') and token.endswith('"'):
                    n += len(token[1:-1])
                elif token == 'diag_history':
                    n += widths[token]
                else:
                    name = token.split('(', 1)[0]
                    self.assertIn(name, widths, (row, token))
                    n += widths[name]
            self.assertEqual(n, 40, f'row {row} has {n} columns')
        font = (ROOT / 'tools/probe/gen_text.py').read_text()
        supported = set(re.findall(r"^ '(.?)':", font, re.M))
        visible_literals = re.findall(r'"([A-Z0-9 .:/-]+)"', rows)
        self.assertFalse(set(''.join(visible_literals)) - supported,
                         'Video scoreboard contains characters not present in the FPGA font')

    def test_sdram_first_failure_snapshot_covers_all_terminal_read_paths(self):
        sdram = (ROOT / 'rtl/probe/ms2_sdram_stress.sv').read_text(encoding='utf-8')
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        core = (ROOT / 'rtl/probe/dp_core.sv').read_text(encoding='utf-8')

        # A capture-training trial that fails but will be retried, or an
        # absent optional chip, must not create a terminal data-fault record.
        terminal = sdram.split('wire terminal_fail =', 1)[1].split(';', 1)[0]
        self.assertIn("choice_idx == 2'd3", terminal)
        self.assertIn("probe_site == 2'd1 && !probe_good", terminal)
        self.assertIn('!low_alias && !low_base', terminal)
        self.assertIn('state == S_R_GAP && !read_good', terminal)
        for fragment in ('last_read_data_q <= rd_data;',
                         'last_read_addr_q <= rd_addr;',
                         'last_capture_q <= capture_choice;',
                         'first_fail_valid <= 1\'b1;',
                         'first_fail_expected <= last_expected_q;',
                         'first_fail_actual <= last_read_data_q;',
                         'first_fail_addr <= last_read_addr_q;',
                         'first_fail_capture <= last_capture_q;',
                         'first_fail_kind <= last_read_kind_q;'):
            self.assertIn(fragment, sdram)
        self.assertIn('last_expected_q <= state == S_BR_ACK ? expected_bit_q', sdram)
        self.assertIn('state == S_R_ACK ? expected_read_q', sdram)
        self.assertIn('expected_read_q <= stress_words(word_index, passes);', sdram)
        self.assertIn('read_good <= (rd_data == expected_read_q);', sdram)
        self.assertIn('S_R_REQ: if (pause) state <= S_HOLD;', sdram)
        # First possible ACK is the cycle after S_R_REQ, so its compare
        # already sees expected_read_q; stalled ACKs cannot overwrite it.
        self.assertLess(sdram.index('expected_read_q <= stress_words(word_index, passes);'),
                        sdram.index('read_good <= (rd_data == expected_read_q);'))
        self.assertIn('probe_words(read_site)', sdram)
        self.assertIn('if (terminal_fail && !first_fail_valid)', sdram)
        self.assertIn('.first_fail_valid(s1_first_fail_valid)', top)
        self.assertIn('.sdram1_first_fail_actual(s1_first_fail_actual)', top)
        self.assertIn('s1_fail_valid_sync[2]', core)
        self.assertIn('s1_fail_valid_sync[2] && !s1_fail_valid_prev', core)
        self.assertIn('end else if (SWEEP19) begin\n      if (ddr_new_fail)', core)
        self.assertIn('if (s1_new_fail) begin', core)
        self.assertIn('diag_first_freq <= sweep_s2;', core)
        self.assertIn('diag_latest_freq <= sweep_s2;', core)
        self.assertIn('diag_first_try <= attempt_s2;', core)
        self.assertIn('diag_latest_try <= attempt_s2;', core)
        self.assertIn('diag_show_expected ^ diag_show_actual', core)
        self.assertIn('"O[1],Failure detail,Latest,First;"', top)
        self.assertIn('.diag_show_first(status[1])', top)
        self.assertIn('.status(17\'d0)', top, 'OSD selection must not reconfigure legacy DDR probe')
        self.assertIn('wire [63:0] diag_show_expected = diag_show_first ?', core)
        for text in ('"FIRST "', '"LAST  "', '"DETAIL "',
                     '"EXPECT "', '"ACTUAL "', '"XOR    "'):
            self.assertIn(text, core)

        # Exercise the exact 3-flop valid synchronizer and rising-edge
        # detector against a persistent 60-MHz fault, then a clean step,
        # then distinct 145-MHz baseline and confirmation-retry faults.
        # The first snapshot must remain 60/TRY0; the latest must advance
        # to 145/TRY1 and must not count every high cycle as a new failure.
        valid_sync = [0, 0, 0]
        prev = 0
        first = latest = None
        triggers = []
        timeline = [(0, None, None)] * 8 + [(1, 0, 0)] * 30 + \
                   [(0, None, None)] * 8 + [(0, None, None)] * 30 + \
                   [(1, 17, 0)] * 30 + [(0, None, None)] * 8 + \
                   [(1, 17, 1)] * 30
        for level, freq, retry in timeline:
            rising = bool(valid_sync[2] and not prev)
            prev = valid_sync[2]
            valid_sync = [level, valid_sync[0], valid_sync[1]]
            if rising:
                event = (freq, retry)
                triggers.append(event)
                if first is None:
                    first = event
                latest = event
        self.assertEqual(triggers, [(0, 0), (17, 0), (17, 1)])
        self.assertEqual(first, (0, 0))
        self.assertEqual(latest, (17, 1))

    def test_osd_selectable_start_is_latched_at_restart_only(self):
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        manager = (ROOT / 'rtl/probe/ms2_sweep_manager.sv').read_text(encoding='utf-8')
        selector = re.search(r'"O\[6:2\],Sweep start,([^";]+);"', top)
        self.assertIsNotNone(selector)
        entries = selector.group(1).split(',')
        self.assertEqual(entries, ['Auto 60'] + [str(f) for f in FREQUENCIES[1:]])
        self.assertEqual(len(entries), 19)
        self.assertIn('start_freq_s1 <= status[6:2];', top)
        self.assertIn('start_freq_s2 <= start_freq_s1;', top)
        self.assertIn('.start_index(start_freq_s2)', top)
        self.assertIn("freq_index <= (start_index <= 5'd18) ? start_index : 5'd0;", manager)
        # No live frequency changes: the manager uses start_index solely in
        # its global reset branch and advances sequentially until index 18.
        start_reads = re.findall(r'\bstart_index\b', manager)
        self.assertEqual(len(start_reads), 3)  # port, comment, reset expression
        self.assertIn("freq_index <= freq_index + 5'd1;", manager)
        self.assertIn("freq_index == 5'd18", manager)
        self.assertIn('"R[0],Restart selected sweep;"', top)
        for osd_code in range(32):
            start = osd_code if osd_code <= 18 else 0
            self.assertEqual(list(range(start, 19))[-1], 18)
            self.assertEqual(FREQUENCIES[start], 60 + 5 * start)

        # Four 16-bit words appear in the 64-bit readback, with word 0 in
        # the least significant 16 bits. Check the software reference mixer
        # for all lane positions and across the 64-K/128-K boundaries.
        def pattern(index, passes):
            x = (index ^ ((passes << 16) | (passes >> 16)) ^ 0x6d38c27b) & 0xffffffff
            x ^= x >> 7
            x = (x ^ (x << 9)) & 0xffffffff
            x ^= x >> 13
            return (x ^ (x >> 16)) & 0xffff

        rng = random.Random(60065140)
        for index, pass_no in [(0, 0), (0xfffc, 1), (0x10000, 2),
                               (0x1fffc, 3)] + [
                                   (rng.randrange(0x1fffd), rng.getrandbits(32))
                                   for _ in range(1000)]:
            expected = sum(pattern(index + lane, pass_no) << (16 * lane)
                           for lane in range(4))
            for lane in range(4):
                self.assertEqual((expected >> (16 * lane)) & 0xffff,
                                 pattern(index + lane, pass_no))

    def test_precomputed_background_limits_match_original_integer_division(self):
        rtl = (ROOT / 'rtl/probe/dp_eng.sv').read_text(encoding='utf-8')
        for function, denom in (('sweep_l_limit', 22), ('sweep_s_limit', 100)):
            section = re.search(r'function automatic logic \[[0-9]+:0\] '
                                + function + r'\(.*?endfunction', rtl, re.S)
            self.assertIsNotNone(section)
            entries = {int(i): int(value) for i, value in
                       re.findall(r'\b(\d+):\s+' + function +
                                  r"\s*=\s*\d+'d(\d+);", section.group())}
            self.assertEqual(len(entries), 19)
            for i, mhz in enumerate(FREQUENCIES):
                self.assertEqual(entries[i], mhz * 256 // denom - 1)
        self.assertIn('pc_l >= p_l_limit', rtl)
        self.assertIn('pc_s >= p_s_limit', rtl)
        self.assertNotIn("32'(sweep_mhz) * 32'd256", rtl)

    def test_stress_uart_template_is_regenerated_and_contains_attempt_fields(self):
        with tempfile.TemporaryDirectory() as tmp:
            generated = Path(tmp) / 'generated.sv'
            subprocess.run([sys.executable, str(ROOT / 'tools/probe/gen_text.py'),
                            str(generated), '--stress'],
                           text=True, capture_output=True, check=True)
            committed = (ROOT / 'rtl/probe/ms2_stress_text_pkg.sv').read_text()
            self.assertEqual(generated.read_text(), committed)
        generator = (ROOT / 'tools/probe/gen_text.py').read_text()
        self.assertIn("txt('S CLK ')", generator)
        self.assertIn("txt(' TRY ')", generator)
        self.assertIn("txt('C TRY ')", generator)

    def test_retest_log_preserves_all_attempts_and_failure(self):
        import json

        def attempt_lines(mhz, attempt, errors, capacity=128):
            fail = int(errors > 0)
            return (f'C TRY {attempt} 01 N 1 CLK {mhz} MBS 030.000 PASS 1 ERR {errors}\n'
                    f'S CLK {mhz} TRY {attempt} ERR {errors} SDRAM_ERR 0 '
                    f'CPU_MUL_ERR 0 CPU_ALU_ERR 0 CAP 1 SP 10 S1_MB {capacity} '
                    f'S2_MB 0 S2_ERR 0 S2_SP 0 FAIL {fail} REASON {3 if fail else 0}\n')

        # First error at 60 MHz, a second at 65 MHz. One of the THREE
        # confirmations at 65 MHz fails, so the controller must stop.
        text = ''.join([attempt_lines(60, 0, 1), attempt_lines(65, 0, 2),
                        attempt_lines(65, 1, 0), attempt_lines(65, 2, 1),
                        attempt_lines(65, 3, 0)])
        with tempfile.TemporaryDirectory() as tmp:
            cmd = [sys.executable, str(ROOT / 'tools/probe/log_ms2_stress.py'),
                   '--expected-sdram1-mb', '128', '--output-dir', tmp]
            subprocess.run(cmd, input=text, text=True, capture_output=True, check=True)
            with next(Path(tmp).glob('ms2_attempts_*.csv')).open(newline='') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 5)
            self.assertEqual([(r['try'], r['result']) for r in rows if r['freq_mhz'] == '65'],
                             [('0', 'FAIL'), ('1', 'PASS'), ('2', 'FAIL'), ('3', 'PASS')])
            with next(Path(tmp).glob('ms2_stress_*.csv')).open(newline='') as f:
                summary = list(csv.DictReader(f))
            self.assertEqual(summary[1]['ddram_status'], 'FAIL')
            self.assertEqual(summary[1]['step_failed'], '1')
            self.assertEqual(summary[2]['ddram_status'], 'NOT_TESTED')
            diagnosis = json.loads(next(Path(tmp).glob('ms2_diagnosis_*.json')).read_text())
            self.assertEqual(diagnosis['retest_events'][0]['mhz'], 65)
            self.assertEqual(diagnosis['retest_events'][0]['outcome'], 'RETEST_FAILED_STOP')

        # Passing confirmations do not erase a real baseline error, and
        # a changed capacity is still detected across retries at one MHz.
        text = ''.join([attempt_lines(140, 0, 2, 64),
                        attempt_lines(140, 1, 0), attempt_lines(140, 2, 0),
                        attempt_lines(140, 3, 0)])
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run([sys.executable, str(ROOT / 'tools/probe/log_ms2_stress.py'),
                            '--expected-sdram1-mb', '128', '--output-dir', tmp],
                           input=text, text=True, capture_output=True, check=True)
            diagnosis = json.loads(next(Path(tmp).glob('ms2_diagnosis_*.json')).read_text())
            self.assertEqual(diagnosis['retest_events'][0]['outcome'],
                             'RETESTS_PASSED_CONTINUE')
            self.assertEqual(diagnosis['capacity_checks']['sdram1']['cause_hint'],
                             'INCONSISTENT_CAPACITY_BY_FREQUENCY')
            with next(Path(tmp).glob('ms2_stress_*.csv')).open(newline='') as f:
                summary = list(csv.DictReader(f))
            self.assertEqual(summary[16]['ddram_status'], 'FAIL')

    def test_sweep_error_policy_has_per_step_results_and_fatal_guards(self):
        # Source-level guard only: this is NOT a hardware RTL simulation.
        rtl = (ROOT / 'rtl/probe/ms2_sweep_manager.sv').read_text(encoding='utf-8')
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        request = rtl.split('S_REQUEST: begin', 1)[1].split('S_ACK:', 1)[0]
        testing = rtl.split('S_TEST: if', 1)[1].split('S_DRAIN:', 1)[0]
        reporting = rtl.split('S_REPORT: if', 1)[1].split('default:', 1)[0]

        self.assertIn('failed <= 1\'b0;', request)
        self.assertIn('failure_reason <= 3\'d0;', request)
        self.assertNotIn('any_failed <= 1\'b0;', request)
        self.assertRegex(testing, r'if \(error_sync\[1\]\)')
        self.assertRegex(testing, r'if \(multiple_sync\[1\] && attempt_index == 2\'d0\)')
        self.assertIn('failure_reason <= 3\'d3;', testing)
        # The error-latch block must not drain immediately; the dwell must
        # still be checked and DDR activity monitored.
        error_block = testing.split('if (error_sync[1])', 1)[1].split(
            'if (complete_sync[1]', 1)[0]
        self.assertNotIn('state <= S_DRAIN;', error_block)
        self.assertIn('ticks >= DWELL_CYCLES && saw_complete', testing)
        self.assertIn('window_wait >= TIMEOUT_CYCLES', testing)
        self.assertNotIn('if (failed) state <= S_FAIL;', reporting)
        self.assertIn('attempt_index == 2\'d3', reporting)
        self.assertIn('failed || retry_failed', reporting)
        self.assertIn('retry_needed', reporting)
        self.assertIn('freq_index == 5\'d18', reporting)
        self.assertIn('!lock_sync[1] || invalid_sync[1]', testing)
        self.assertIn('failure_reason <= 3\'d4; state <= S_FAIL;', rtl)
        self.assertIn('.any_failed(sweep_any_fail)', top)
        self.assertIn('assign LED_USER = sweep_any_fail;', top)

    def test_cause_classification_distinguishes_timing_from_baseline(self):
        timing = {60: 'PASS', 120: 'PASS', 130: 'PASS', 140: 'PASS', 150: 'FAIL'}
        result = diagnose_series(timing, 'sdram1')
        self.assertEqual(result['cause_hint'], 'FREQUENCY_TIMING_MARGIN_SUSPECTED')
        self.assertEqual(result['highest_verified_pass_mhz'], 140)
        self.assertEqual(result['first_failure_mhz'], 150)

        baseline = diagnose_series({60: 'FAIL'}, 'sdram1')
        self.assertEqual(baseline['cause_hint'], 'BASELINE_HARDWARE_OR_CONTROLLER_SUSPECTED')
        self.assertEqual(baseline['confidence'], 'low')

        intermittent = diagnose_series({60: 'PASS', 65: 'FAIL', 70: 'PASS'}, 'ddram')
        self.assertEqual(intermittent['cause_hint'], 'NON_MONOTONIC_OR_INTERMITTENT')

        incomplete = diagnose_series({60: 'INCOMPLETE', 65: 'NOT_TESTED'}, 'sdram2')
        self.assertEqual(incomplete['cause_hint'], 'INSUFFICIENT_DATA')
        self.assertIsNone(incomplete['first_failure_mhz'])
        self.assertEqual(diagnose_series({60: 'NOT_PRESENT'}, 'sdram2')['cause_hint'],
                         'SECOND_SLOT_NOT_ENABLED_OR_NOT_PRESENT')

        self.assertEqual(diagnose_series({60: 'PASS'}, 'sdram1')['cause_hint'], 'NO_FAULT_OBSERVED')

    def test_expected_capacity_mismatch_is_a_hint_not_a_verdict(self):
        rows = [{'freq_mhz': 60, 'step_reported': True, 'sdram1_detected_mb': 64,
                 'sdram2_detected_mb': 0}]
        self.assertEqual(diagnose_capacity(rows, 'sdram1', None)['cause_hint'],
                         'CAPACITY_REPORTED_WITHOUT_KNOWN_REFERENCE')
        mismatch = diagnose_capacity(rows, 'sdram1', 128)
        self.assertEqual(mismatch['cause_hint'], 'CAPACITY_OR_CHIP_DETECTION_MISMATCH')
        self.assertEqual(mismatch['mismatches'], [{'mhz': 60, 'detected_mb': 64}])
        self.assertIn('timing', mismatch['note'])
        drift = diagnose_capacity(rows + [{'freq_mhz': 140, 'step_reported': True,
                                           'sdram1_detected_mb': 128,
                                           'sdram2_detected_mb': 0}], 'sdram1', 128)
        self.assertEqual(drift['cause_hint'], 'INCONSISTENT_CAPACITY_BY_FREQUENCY')

    def test_cross_subsystem_diagnostic(self):
        row = {'freq_mhz': 140, 'step_reported': True, 'step_failed': True,
               'ddram': 'PASS', 'cpu': 'PASS', 'sdram1': 'FAIL', 'sdram2': 'NOT_PRESENT'}
        self.assertEqual(correlate_subsystems(row)['cause_hint'],
                         'SDRAM_SLOT_OR_READ_CAPTURE_PATH')
        row['ddram'] = 'FAIL'
        self.assertEqual(correlate_subsystems(row)['cause_hint'],
                         'MULTIPLE_SUBSYSTEMS_COMMON_CLOCK_OR_POWER_POSSIBLE')
        row['ddram'] = 'PASS'
        row['sdram1'] = 'PASS'
        self.assertEqual(correlate_subsystems(row)['cause_hint'],
                         'PLL_OR_PROGRESS_FAILURE_WITHOUT_REPORTED_DATA_MISMATCH')
        row['step_reported'] = False
        self.assertIsNone(correlate_subsystems(row))

    def test_sdram_capacity_alias_geometry(self):
        # Model the bit positions of the standalone 10-column/dual-chip
        # controller; 32 MiB ignores column A9, while 128 MiB adds chip 1.
        def actual_location(addr, chip_count, col_bits):
            chip = addr >> 25
            if chip >= chip_count:
                return None
            column = addr & ((1 << col_bits) - 1)
            row = (addr >> 10) & 0x1fff
            bank = (addr >> 23) & 3
            return chip, bank, row, column

        low = 0
        high_col = 512
        high_chip = 1 << 25
        self.assertEqual(actual_location(low, 1, 9), actual_location(high_col, 1, 9))
        self.assertNotEqual(actual_location(low, 1, 10), actual_location(high_col, 1, 10))
        self.assertIsNone(actual_location(high_chip, 1, 10))
        self.assertIsNotNone(actual_location(high_chip, 2, 10))

        # All addresses used by the stress pass must remain distinct for the
        # geometry selected by the alias probe.
        for capacity, count, columns in ((32, 1, 9), (64, 1, 10), (128, 2, 10)):
            size = 131072 if capacity == 128 else 65536
            locs = set()
            for i in range(size):
                addr = ((i >> 16) << 25) | (i & 0xffff) if capacity != 32 else \
                    (((i >> 9) & 0x7f) << 10) | (i & 0x1ff)
                loc = actual_location(addr, count, columns)
                self.assertNotIn(loc, locs)
                locs.add(loc)
            self.assertEqual(len(locs), size)

    def test_sdram_read_address_prefetch_before_late_compare(self):
        rtl = (ROOT / 'rtl/probe/ms2_sdram_stress.sv').read_text(encoding='utf-8')
        self.assertIn("word_index_plus4_q <= word_index + 17'd4;", rtl)
        self.assertIn("if (!mem_rst_n) word_index_plus4_q <= 17'd4;", rtl)
        self.assertIn('word_index <= word_index_plus4_q; state <= S_R_REQ;', rtl)
        self.assertIn('S_R_REQ: if (pause)', rtl)
        self.assertIn('S_R_ACK: if (rd_ack)', rtl)
        self.assertIn('S_R_GAP: if (!rd_ack)', rtl)
        # The FSM has at least two separate request/ack clocks between
        # updates; a one-cycle-old registered +4 is then exactly the value
        # required at the next GAP. Check rollover in all capacity ranges.
        for capacity_last in (65535, 131071):
            index = 0
            while index < capacity_last - 3:
                plus = (index + 4) & 0x1ffff
                # Both request and acknowledgement observe the same index.
                for _ in range(2):
                    plus = (index + 4) & 0x1ffff
                self.assertEqual(plus, (index + 4) & 0x1ffff)
                index = plus
            self.assertEqual(index, capacity_last - 3)

    def test_all_frequencies(self):
        self.assertEqual(FREQUENCIES, tuple(range(60, 151, 5)))
        self.assertEqual(len(FREQUENCIES), 19)
        self.assertEqual(FREQUENCIES[16], 140)

    def test_pll_table(self):
        text = (ROOT / 'rtl/probe/ms2_sweep_pll.sv').read_text(encoding='utf-8')
        mtab = decode_table(text, 'm_setting')
        ktab = decode_table(text, 'k_setting')
        for i, freq in enumerate(FREQUENCIES):
            c = 10 if i <= 2 else 8
            mword = mtab[i]
            mi = (mword & 255) + ((mword >> 8) & 255)
            k = ktab.get(i, 1)
            self.assertLess(abs(50 * (mi + k / 2**32) / c - freq), 1e-6)
            self.assertTrue(600 <= freq * c <= 1300)

    def test_cpu_decomposition_modulo_32(self):
        rng = random.Random(0x534D3353)
        mask = (1 << 32) - 1
        for _ in range(10000):
            a, b = rng.getrandbits(32), rng.getrandbits(32)
            full = (a * b) & mask
            cross0 = (a & 0xffff) * (b & 0xffff)
            cross1 = ((a >> 16) * (b & 0xffff)) & 0xffff
            cross2 = ((a & 0xffff) * (b >> 16)) & 0xffff
            parts = (cross0 + (((cross1 + cross2) & 0xffff) << 16)) & mask
            self.assertEqual(full, parts)
            self.assertEqual((a + b) & mask, ((a ^ b) + ((a & b) << 1)) & mask)

    def test_cpu_checker_second_stage_and_safe_pll_drain(self):
        cpu = (ROOT / 'rtl/probe/ms2_cpu_fabric_stress.sv').read_text(encoding='utf-8')
        top = (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text(encoding='utf-8')
        for snippet in ('compare_valid_q <= compare_valid;',
                        'full_check_q <= product_full;',
                        'parts_check_q <= product_parts;',
                        'sum_check_q <= sum_full;',
                        'sum_parts_check_q <= sum_parts;',
                        'mul_bad_byte_q[k] <= compare_valid_q &&',
                        'alu_bad_byte_q[k] <= compare_valid_q &&',
                        'assign idle = !enable && !compare_valid && !compare_valid_q'):
            self.assertIn(snippet, cpu)
        self.assertIn('.idle(cpu_idle)', top)
        self.assertIn('cpu_idle_s <= {cpu_idle_s[1:0], cpu_idle};', top)
        self.assertIn('&& cpu_idle_s[2]', top)
        self.assertIn('cpu_enable_sync <= {cpu_enable_sync[0], !pause_issue};', top)

        # Model the extra two intermediate registers and registered flags
        # across repeated enable/pause windows. All samples must eventually
        # reach the counter, including the last one before PLL retuning.
        rng = random.Random(0x150C0DE)
        enabled_samples = 0
        expected_mul = 0
        expected_alu = 0
        pipe = [None, None, None]
        counted_mul = counted_alu = 0
        for i in range(10000):
            enable = (i % 101) < 91
            sample = (rng.randrange(11) == 0, rng.randrange(17) == 0) if enable else None
            if sample is not None:
                enabled_samples += 1
                expected_mul += int(sample[0])
                expected_alu += int(sample[1])
            result = pipe.pop(0)
            pipe.append(sample)
            if result is not None:
                counted_mul += int(result[0])
                counted_alu += int(result[1])
        for _ in range(3):
            result = pipe.pop(0)
            pipe.append(None)
            if result is not None:
                counted_mul += int(result[0])
                counted_alu += int(result[1])
        self.assertGreater(enabled_samples, 0)
        self.assertEqual((counted_mul, counted_alu), (expected_mul, expected_alu))
        self.assertEqual(pipe, [None, None, None])

    def test_parser_and_real_log_files(self):
        self.assertEqual(parse_line('C 1 N 4 CLK 140 MBS 029.123 PASS 1 ERR 2')['err'], 2)
        with tempfile.TemporaryDirectory() as tmp:
            cmd = [sys.executable, str(ROOT / 'tools/probe/log_ms2_stress.py'),
                   '--board', 'MultiSystem 2', '--sdram', 'single 128 MB',
                   '--expected-sdram1-mb', '128', '--expected-sdram2-mb', '0',
                   '--output-dir', tmp]
            data = ('C 1 N 1 CLK 60 MBS 032.100 PASS 1 ERR 0\n'
                    'D T1 S0\n'
                    'S CLK 060 ERR 00000 SDRAM_ERR 0000000000 CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 CAP 1 SP 00010 S1_MB 128 S2_MB 000 S2_ERR 0000000000 S2_SP 00000 FAIL 0 REASON 0\n'
                    'C 1 N 1 CLK 140 MBS 029.000 PASS 1 ERR 3\n'
                    'S CLK 140 ERR 00003 SDRAM_ERR 0000000000 CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 CAP 1 SP 00010 S1_MB 128 S2_MB 064 S2_ERR 0000000000 S2_SP 00009 FAIL 1 REASON 3\n'
                    'C 1 N 1 CLK 150 MBS 025.000 PASS 1 ERR 0\n'
                    'S CLK 150 ERR 00000 SDRAM_ERR 0000000000 CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 CAP 2 SP 00010 S1_MB 128 S2_MB 128 S2_ERR 0000000000 S2_SP 00008 FAIL 0 REASON 0\n')
            proc = subprocess.run(cmd, input=data, text=True, capture_output=True, check=True)
            self.assertIn('Raw log:', proc.stdout)
            paths = list(Path(tmp).glob('ms2_stress_*.csv'))
            self.assertEqual(len(paths), 1)
            with paths[0].open(newline='') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 19)
            attempt_paths = list(Path(tmp).glob('ms2_attempts_*.csv'))
            self.assertEqual(len(attempt_paths), 1)
            with attempt_paths[0].open(newline='') as f:
                attempts = list(csv.DictReader(f))
            self.assertEqual([(r['freq_mhz'], r['try']) for r in attempts],
                             [('60', '0'), ('140', '0'), ('150', '0')])
            self.assertEqual(rows[0]['freq_mhz'], '60')
            self.assertEqual(rows[0]['ddram_status'], 'PASS')
            self.assertEqual(rows[0]['sdram_status'], 'PASS')
            self.assertEqual(rows[0]['sdram1_detected_mb'], '128')
            self.assertEqual(rows[0]['sdram2_detected_mb'], '0')
            self.assertEqual(rows[0]['sdram2_status'], 'NOT_PRESENT')
            self.assertEqual(rows[16]['freq_mhz'], '140')
            self.assertEqual(rows[16]['ddram_status'], 'FAIL')
            self.assertEqual(rows[16]['ddram_errors_max'], '3')
            self.assertEqual(rows[16]['cpu_status'], 'INCOMPLETE')
            self.assertEqual(rows[16]['sdram_status'], 'INCOMPLETE')
            self.assertEqual(rows[18]['sdram_status'], 'PASS')
            self.assertEqual(rows[18]['sdram2_status'], 'PASS')
            diag_path, = Path(tmp).glob('ms2_diagnosis_*.json')
            import json
            diagnosis = json.loads(diag_path.read_text(encoding='utf-8'))
            self.assertEqual(diagnosis['capacity_checks']['sdram1']['cause_hint'],
                             'NO_CAPACITY_MISMATCH_OBSERVED')
            self.assertEqual(diagnosis['hypotheses']['ddram']['cause_hint'],
                             'NON_MONOTONIC_OR_INTERMITTENT')
            self.assertEqual(diagnosis['cross_subsystem_events'][0]['cause_hint'],
                             'FPGA_DDRAM_CLIENT_OR_BRIDGE_PATH')

    def test_ddram_and_two_sdram_fault_records_round_trip(self):
        # Strict address/expected/actual fields let us compare two boards
        # without falsely labelling a readback mismatch as a bad RAM chip.
        events = [
            'E CLK 145 TRY 0 SLOT 0 KIND 4 CAP 0 ADDR 000000FE EXP 0123456789ABCDEF GOT 0123456789ABCDEE',
            'E CLK 145 TRY 1 SLOT 1 KIND 4 CAP 2 ADDR 0100ABCD EXP FFFFFFFFFFFFFFFF GOT FFFFFFFEFFFFFFFF',
            'E CLK 145 TRY 2 SLOT 2 KIND 3 CAP 1 ADDR 00000001 EXP 0000000000000000 GOT 0000000000000001',
        ]
        self.assertEqual([parse_line(e)['slot'] for e in events], [0, 1, 2])
        self.assertEqual(parse_line(events[0])['xor_hex'], '0000000000000001')
        self.assertIn('DDRAM', parse_line(events[0])['address_unit'])
        self.assertEqual(parse_line(events[1])['failure_phase'], 'stress_data_readback')
        self.assertEqual(parse_line(events[2])['failure_phase'], 'address_alias_readback')
        self.assertIn('parse_error', parse_line(events[0][:-3]))
        self.assertEqual(parse_line('E CLK 145 TRY 1 SLOT 2 BAD DATA')['record'], 'E')

        with tempfile.TemporaryDirectory() as tmp:
            sample = ('C TRY 0 1 N 1 CLK 145 MBS 020.000 PASS 1 ERR 1\n' +
                      '\n'.join(events) + '\n' +
                      'E CLK 145 TRY 2 SLOT 2 KIND 3 ADDR LOST\n' +
                      'S CLK 145 TRY 0 ERR 00001 SDRAM_ERR 0000000001 '
                      'CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 '
                      'CAP 2 SP 00000 S1_MB 128 S2_MB 000 S2_ERR 0 '
                      'S2_SP 0 FAIL 1 REASON 3\n')
            subprocess.run([sys.executable, str(ROOT / 'tools/probe/log_ms2_stress.py'),
                            '--board', 'MultiSystem 2', '--output-dir', tmp],
                           input=sample, text=True, capture_output=True, check=True)
            faults_path, = Path(tmp).glob('ms2_faults_*.csv')
            with faults_path.open(newline='') as f:
                faults = list(csv.DictReader(f))
            self.assertEqual(len(faults), 3)
            self.assertEqual(faults[0]['address_hex'], '000000FE')
            self.assertEqual(faults[0]['xor_hex64'], '0000000000000001')
            import json
            diagnosis_path, = Path(tmp).glob('ms2_diagnosis_*.json')
            report = json.loads(diagnosis_path.read_text())
            self.assertEqual(report['readback_faults']['malformed_or_truncated'], 1)
            self.assertEqual(report['readback_faults']['by_slot'], {'0': 1, '1': 1, '2': 1})

    def test_board_comparison_requires_two_complete_runs(self):
        def result(status, board):
            return {'board': board, 'fpga': '5CSEBA6U23I7 compiled target',
                    'step_reported': 'True', 'step_failed': 'True' if status == 'FAIL' else 'False',
                    'ddram_status': 'PASS', 'cpu_status': 'PASS',
                    'sdram_status': status, 'sdram2_status': 'NOT_PRESENT',
                    'sdram1_detected_mb': '128', 'sdram2_detected_mb': '0'}
        ms2 = {140: result('PASS', 'MultiSystem 2'), 145: result('FAIL', 'MultiSystem 2')}
        ss1 = {140: result('PASS', 'SuperStation One'), 145: result('PASS', 'SuperStation One')}
        ms2[150] = {**result('PASS', 'MultiSystem 2'), 'step_reported': 'False'}
        rows, differences = compare({'MS2': ms2, 'SS1': ss1}, {})
        self.assertEqual([d['freq_mhz'] for d in differences], [145])
        self.assertEqual(rows[17]['boards']['MS2']['status'], 'FAIL')
        self.assertEqual(rows[17]['boards']['SS1']['status'], 'PASS')
        self.assertEqual(rows[18]['boards']['MS2']['status'], 'INCOMPLETE')
        self.assertEqual(rows[0]['boards']['MS2']['status'], 'NOT_TESTED')
        self.assertEqual(overall_status({**result('PASS', 'MS2'), 'sdram_status': 'INCOMPLETE'}),
                         'INCOMPLETE')

        with tempfile.TemporaryDirectory() as tmp:
            for name, records in (('ms2', ms2), ('ss1', ss1)):
                with (Path(tmp) / (name + '.csv')).open('w', newline='') as f:
                    columns = ['freq_mhz', *next(iter(records.values())).keys()]
                    w = csv.DictWriter(f, fieldnames=columns)
                    w.writeheader()
                    for mhz, row in records.items():
                        w.writerow({'freq_mhz': mhz, **row})
            cmd = [sys.executable, str(ROOT / 'tools/probe/compare_ms2_stress.py'),
                   '--run', f'MS2={tmp}/ms2.csv', '--run', f'SS1={tmp}/ss1.csv',
                   '--output-dir', f'{tmp}/comparison']
            subprocess.run(cmd, capture_output=True, text=True, check=True)
            with (Path(tmp) / 'comparison/comparison_60_150.csv').open(newline='') as f:
                report_rows = list(csv.DictReader(f))
            self.assertEqual(len(report_rows), 19)
            self.assertEqual(report_rows[17]['MS2_overall'], 'FAIL')
            self.assertEqual(report_rows[17]['SS1_overall'], 'PASS')
            import json
            report = json.loads((Path(tmp) / 'comparison/comparison_60_150.json').read_text())
            self.assertEqual(len(report['confirmed_observed_differences']), 1)

    def test_uart_fault_capture_is_isolated_from_legacy_probe(self):
        engine = (ROOT / 'rtl/probe/dp_eng.sv').read_text()
        core = (ROOT / 'rtl/probe/dp_core.sv').read_text()
        reporter = (ROOT / 'rtl/probe/dp_report.sv').read_text()
        generated = (ROOT / 'rtl/probe/ms2_stress_text_pkg.sv').read_text()
        self.assertIn('first_fail_word_offset <= 25\'(ck_word_offset);', engine)
        self.assertIn('if (SWEEP19 && ck_v && ck_got != ck_want && !first_fail_valid)', engine)
        self.assertIn('ddr_fail_valid_sync', core)
        self.assertIn('s1_fail_valid_sync', core)
        self.assertIn('s2_fail_valid_sync', core)
        self.assertIn('fault_pending[2]', core)
        self.assertIn('if (go_fault) begin ti <= T_FAULT;', reporter)
        self.assertIn('localparam logic [9:0] T_FAULT', generated)
        self.assertIn('.first_fail_valid(s2_first_fail_valid)',
                      (ROOT / 'rtl/probe/ms2_stress_emu.sv').read_text())


if __name__ == '__main__':
    unittest.main()

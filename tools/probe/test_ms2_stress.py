"""Offline regression tests for the experimental MS2 stress sweep helpers."""
import csv
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest

from tools.probe.log_ms2_stress import (FREQUENCIES, correlate_subsystems,
                                       diagnose_capacity, diagnose_series, parse_line)
from tools.probe.verify_ms2_sweep import decode_table

ROOT = Path(__file__).resolve().parents[2]


class SweepTests(unittest.TestCase):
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
            paths = list(Path(tmp).glob('*.csv'))
            self.assertEqual(len(paths), 1)
            with paths[0].open(newline='') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 19)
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


if __name__ == '__main__':
    unittest.main()

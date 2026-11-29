"""Offline regression tests for the experimental MS2 stress sweep helpers."""
import csv
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest

from tools.probe.log_ms2_stress import FREQUENCIES, parse_line
from tools.probe.verify_ms2_sweep import decode_table

ROOT = Path(__file__).resolve().parents[2]


class SweepTests(unittest.TestCase):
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
                   '--output-dir', tmp]
            data = ('C 1 N 1 CLK 60 MBS 032.100 PASS 1 ERR 0\n'
                    'D T1 S0\n'
                    'S CLK 060 ERR 00000 SDRAM_ERR 0000000000 CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 CAP 1 SP 00010 FAIL 0 REASON 0\n'
                    'C 1 N 1 CLK 140 MBS 029.000 PASS 1 ERR 3\n'
                    'S CLK 140 ERR 00003 SDRAM_ERR 0000000000 CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 CAP 1 SP 00010 FAIL 1 REASON 3\n'
                    'C 1 N 1 CLK 150 MBS 025.000 PASS 1 ERR 0\n'
                    'S CLK 150 ERR 00000 SDRAM_ERR 0000000000 CPU_MUL_ERR 0000000000 CPU_ALU_ERR 0000000000 CAP 2 SP 00010 FAIL 0 REASON 0\n')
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
            self.assertEqual(rows[16]['freq_mhz'], '140')
            self.assertEqual(rows[16]['ddram_status'], 'FAIL')
            self.assertEqual(rows[16]['ddram_errors_max'], '3')
            self.assertEqual(rows[16]['cpu_status'], 'INCOMPLETE')
            self.assertEqual(rows[16]['sdram_status'], 'INCOMPLETE')
            self.assertEqual(rows[18]['sdram_status'], 'PASS')


if __name__ == '__main__':
    unittest.main()

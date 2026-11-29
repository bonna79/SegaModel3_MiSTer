#!/usr/bin/env python3
"""Independently decode the 19 Cyclone-V PLL register words in the RTL.

Exit nonzero for duplicate/missing frequency selectors or any wrong VCO / MHz.
This is a *static* check, not a Quartus synthesis or on-board PLL test.
"""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'rtl/probe/ms2_sweep_pll.sv'


def decode_table(source, function):
    body = source.split(f'function automatic logic [31:0] {function}', 1)[1].split('endfunction', 1)[0]
    entries = re.findall(r'(?m)^[ \t]*(\d+(?:[ \t]*,[ \t]*\d+)*)[ \t]*:[ \t]*'
                         + function + r"[ \t]*=[ \t]*32'h([a-fA-F0-9_]+)", body)
    table = {}
    for keys, word in entries:
        for key in keys.split(','):
            idx = int(key.strip())
            assert idx not in table, (function, idx, 'duplicated')
            table[idx] = int(word.replace('_', ''), 16)
    return table


def main():
    source = SOURCE.read_text(encoding='utf-8')
    mtab = decode_table(source, 'm_setting')
    ktab = decode_table(source, 'k_setting')
    for i in range(19):
        freq = 60 + 5 * i
        c = 10 if i <= 2 else 8
        integer_m = (freq * c) // 50
        remainder = (freq * c) % 50
        # RTL falls back to K=1 for integral frequencies.
        k = ktab.get(i, 1)
        m = mtab[i]
        high = (m >> 8) & 255
        low = m & 255
        odd = (m >> 17) & 1
        assert high + low == integer_m, (freq, 'M sum', high + low, integer_m)
        assert odd == (integer_m & 1), (freq, 'M odd flag')
        assert abs(k / 2**32 - remainder / 50) < 1e-8, (freq, 'fraction', k)
        actual = 50 * (high + low + k / 2**32) / c
        vco = actual * c
        assert abs(actual - freq) < 1e-6, (freq, actual)
        assert 600 <= vco <= 1300, (freq, vco)
        print(f'{i:02d}: {freq:3d} MHz  M={m:08x} C={c:2d} K={k:08x} VCO={vco:.3f} MHz OK')
    assert set(mtab) == set(range(19)), ('missing/extra M entries', set(mtab))
    assert set(ktab).issubset(set(range(19))), ('invalid K entries', set(ktab))
    print('PASS: 19/19 mathematical PLL settings, range 60..150 MHz (5-MHz steps).')


if __name__ == '__main__':
    main()

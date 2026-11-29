#!/usr/bin/env python3
"""Static integrity checks for the isolated stress Quartus source manifest."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
PROJ = ROOT / 'quartus/ms2_stress'
QSF = PROJ / 'ms2_stress.qsf'


def main():
    text = QSF.read_text(encoding='utf-8')
    assert 'sys_dual_sdram.tcl' not in text.replace('# Single SDRAM module: DO NOT include sys_dual_sdram.tcl.', ''), 'dual SDRAM QSF is forbidden'
    assert 'MISTER_DUAL_SDRAM=' not in text, 'dual SDRAM macro is forbidden'
    assert 'PROBE_SWEEP19=1' in text
    assert (PROJ / 'ms2_stress.sdc').is_file()
    assert (PROJ / 'timing_check.tcl').is_file()
    paths = []
    for path in re.findall(r'(?m)^[ \t]*set_global_assignment[ \t]+-name[ \t]+(?:SYSTEMVERILOG_FILE|QIP_FILE)[ \t]+([^\r\n]+)', text):
        paths.append((PROJ / path.strip()).resolve())
    assert len(paths) >= 20, f'only {len(paths)} RTL and QIP sources'
    missing = [str(p.relative_to(ROOT)) for p in paths if not p.is_file()]
    assert not missing, f'missing QSF sources: {missing}'
    names = [p.name for p in paths]
    for needed in ('dp_core.sv', 'dp_eng.sv', 'ms2_sdram_stress.sv',
                   'ms2_sweep_pll.sv', 'ms2_cpu_fabric_stress.sv',
                   'ms2_stress_emu.sv', 'ms2_stress_text_pkg.sv'):
        assert needed in names, needed
    assert names.count('dp_text_pkg.sv') == 0, 'legacy package duplicates stress package'
    print(f'PASS: {len(paths)} source/IP files exist; single SDRAM; stress top and timing scripts present.')


if __name__ == '__main__':
    main()

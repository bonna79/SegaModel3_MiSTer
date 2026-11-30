#!/usr/bin/env python3
"""Compare independent 60..150 MHz FPGA stress UART captures across boards.

Usage:
  python3 tools/probe/compare_ms2_stress.py \
      --run MS2=ms2_stress_ms2.csv --run SS1=ms2_stress_ss1.csv \
      --faults MS2=ms2_faults_ms2.csv --faults SS1=ms2_faults_ss1.csv \
      --output-dir comparison

Results are observations, not proof that two boards have identical PHY timing.
Only full, reported steps are comparable PASS/FAIL results. Different RBF
versions, temperature, SDRAM fitments or run durations invalidate conclusions
about one board's absolute margin until controlled repeat testing.
"""

import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path

try:
    from tools.probe.log_ms2_stress import FREQUENCIES
except ModuleNotFoundError:  # standalone direct invocation from the repo
    from log_ms2_stress import FREQUENCIES


def named_path(spec):
    label, sep, path = spec.partition('=')
    if not sep or not label.strip() or not path.strip():
        raise argparse.ArgumentTypeError('Expected LABEL=path.csv')
    return label.strip(), Path(path)


def overall_status(row):
    """Never promote an incomplete partial run to PASS."""
    reported = str(row.get('step_reported', '')).lower() in ('true', '1')
    failed = str(row.get('step_failed', '')).lower() in ('true', '1')
    subsystems = [row.get(k, '') for k in ('ddram_status', 'cpu_status',
                                          'sdram_status', 'sdram2_status')]
    if failed or 'FAIL' in subsystems:
        return 'FAIL'
    if not reported:
        return 'INCOMPLETE' if any(s not in ('NOT_TESTED', '') for s in subsystems) else 'NOT_TESTED'
    if subsystems[0:3] == ['PASS', 'PASS', 'PASS'] and subsystems[3] in ('PASS', 'NOT_PRESENT'):
        return 'PASS'
    return 'INCOMPLETE'


def read_frequency_csv(path):
    by_mhz = {}
    with path.open(newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            mhz = int(row['freq_mhz'])
            if mhz not in FREQUENCIES or mhz in by_mhz:
                raise ValueError(f'{path}: duplicate or unsupported frequency {mhz}')
            by_mhz[mhz] = row
    return by_mhz


def read_fault_csv(path):
    by_mhz = defaultdict(list)
    with path.open(newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            mhz = int(row['freq_mhz'])
            if mhz not in FREQUENCIES:
                raise ValueError(f'{path}: unsupported fault frequency {mhz}')
            by_mhz[mhz].append({
                k: row[k] for k in ('try', 'slot', 'phase', 'capture',
                                    'address_hex', 'expected_hex64',
                                    'actual_hex64', 'xor_hex64')
            })
    return dict(by_mhz)


def compare(runs, faults):
    """Return 19 independent frequency rows and warranted differences only."""
    rows = []
    differences = []
    names = list(runs)
    for mhz in FREQUENCIES:
        one = {'freq_mhz': mhz, 'boards': {}}
        for name in names:
            source = runs[name].get(mhz)
            one['boards'][name] = {
                'status': overall_status(source) if source else 'NOT_TESTED',
                'recorded_board': source.get('board', 'unknown') if source else 'unknown',
                'compiled_fpga_target': source.get('fpga', 'unknown') if source else 'unknown',
                'ddram': source.get('ddram_status', 'NOT_TESTED') if source else 'NOT_TESTED',
                'cpu_fabric': source.get('cpu_status', 'NOT_TESTED') if source else 'NOT_TESTED',
                'sdram1': source.get('sdram_status', 'NOT_TESTED') if source else 'NOT_TESTED',
                'sdram2': source.get('sdram2_status', 'NOT_TESTED') if source else 'NOT_TESTED',
                'sdram1_mb': source.get('sdram1_detected_mb', '') if source else '',
                'sdram2_mb': source.get('sdram2_detected_mb', '') if source else '',
                'reason': source.get('failure_description', '') if source else '',
                'faults': faults.get(name, {}).get(mhz, []),
            }
        statuses = {name: one['boards'][name]['status'] for name in names}
        if all(s in ('PASS', 'FAIL') for s in statuses.values()) and len(set(statuses.values())) > 1:
            differences.append({'freq_mhz': mhz, 'observed_results': statuses,
                                'interpretation': 'different_observed_outcome_requires_controlled_retest'})
        rows.append(one)
    return rows, differences


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='append', required=True, type=named_path,
                        metavar='BOARD=frequency.csv')
    parser.add_argument('--faults', action='append', default=[], type=named_path,
                        metavar='BOARD=faults.csv')
    parser.add_argument('--output-dir', type=Path, default=Path('comparison'))
    args = parser.parse_args(argv)
    if len(args.run) < 2:
        parser.error('At least two independent board runs are required')
    labels = [label for label, _ in args.run]
    if len(set(labels)) != len(labels):
        parser.error('Each --run label must be unique')
    if any(label not in labels for label, _ in args.faults):
        parser.error('Each --faults label must match a --run label')
    if len(set(label for label, _ in args.faults)) != len(args.faults):
        parser.error('Each --faults label must be unique')

    runs = {label: read_frequency_csv(path) for label, path in args.run}
    faults = {label: read_fault_csv(path) for label, path in args.faults}
    rows, differences = compare(runs, faults)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    with (args.output_dir / 'comparison_60_150.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['freq_mhz'] + [f'{label}_{field}' for label in labels
                                         for field in ('overall', 'ddram', 'cpu', 'sdram1',
                                                       'sdram2', 'sdram1_mb', 'sdram2_mb',
                                                       'first_fault_count')])
        for row in rows:
            writer.writerow([row['freq_mhz']] + [v for label in labels
                             for b in (row['boards'][label],)
                             for v in (b['status'], b['ddram'], b['cpu_fabric'],
                                       b['sdram1'], b['sdram2'], b['sdram1_mb'],
                                       b['sdram2_mb'], len(b['faults']))])
    report = {
        'kind': 'board_comparison', 'scope': '60..150 MHz FPGA fabric / DDRAM client',
        'runs': {label: str(path) for label, path in args.run},
        'fault_files': {label: str(path) for label, path in args.faults},
        'frequencies': rows, 'confirmed_observed_differences': differences,
        'limits': [
            'Only full reported steps can PASS; partial steps cannot be promoted to PASS.',
            'A readback mismatch does not separate faulty write, read, bus or timing.',
            'FPGA target part in CSV is compiled target, not a physical chip identification.',
            'DDRAM sweep clocks its FPGA client; the HPS DDR physical memory clock is unchanged.',
            'One source project does not imply one RBF can be safely loaded on all boards.',
            'Match bitstream, ambient temperature, PSU, cooling, SDRAM and duration before attributing cross-board differences.',
        ],
    }
    with (args.output_dir / 'comparison_60_150.json').open('w', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
        f.write('\n')
    print('Compared', ', '.join(labels), 'across', len(FREQUENCIES), 'frequencies')
    print('Fully observed differences:', len(differences))
    print('CSV:', args.output_dir / 'comparison_60_150.csv')
    print('JSON:', args.output_dir / 'comparison_60_150.json')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Capture the MiSTer DDR probe UART into raw JSONL and per-frequency CSV.

Example (Linux, with a *physically connected* FPGA UART):
    python3 log_ms2_stress.py --serial /dev/ttyUSB0 --board 'MultiSystem 2' \
        --sdram 'single 128 MB' --hps-ram 'LPDDR2 1 GB'

Probe messages (C/M/D and the new S step summary) are understood. An RBF does NOT write files
to the HPS filesystem itself; this program runs on a host with UART access.
"""
import argparse
import csv
import datetime as dt
import json
from pathlib import Path
import platform
import re
import sys

FREQUENCIES = tuple(range(60, 151, 5))
FAILURE_REASONS = {
    0: 'none', 1: 'pll_ack_timeout', 2: 'pll_unlocked_during_test',
    3: 'memory_or_cpu_error', 4: 'drain_timeout', 5: 'pll_lock_timeout',
    6: 'ddram_window_timeout', 7: 'sdram_pass_missing',
}
F = re.compile(r'\b(CLK|ERR|PASS|MBS|MIN|MED|MAX|AC|BGM|CPU_MUL_ERR|CPU_ALU_ERR|SDRAM_ERR|CAP|SP|S1_MB|S2_MB|S2_ERR|S2_SP|FAIL|REASON)\s+([0-9.]+)\b')


def parse_line(line):
    if not line or line[:1] not in ('C', 'M', 'D', 'S'):
        return None
    values = dict(F.findall(line))
    if not values:
        return {'record': line[0], 'raw': line}
    data = {'record': line[0], 'raw': line}
    for key, value in values.items():
        data[key.lower()] = float(value) if '.' in value else int(value)
    return data


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    inp = ap.add_mutually_exclusive_group()
    inp.add_argument('--serial', help='UART device; requires python3 -m pip install pyserial')
    inp.add_argument('--input', type=Path, help='previously captured UART text (default: stdin)')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--board', default='unknown (specify --board)')
    ap.add_argument('--fpga', default='Cyclone V SoC (expected, not probed)')
    ap.add_argument('--sdram', default='unknown (specify --sdram)')
    ap.add_argument('--hps-ram', default='unknown (specify --hps-ram)')
    ap.add_argument('--output-dir', type=Path, default=Path('.'))
    args = ap.parse_args(argv)
    stamp = dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    raw_path = args.output_dir / f'ms2_stress_{stamp}.jsonl'
    csv_path = args.output_dir / f'ms2_stress_{stamp}.csv'

    metadata = {
        'kind': 'metadata', 'started_utc': stamp, 'board_user_supplied': args.board,
        'fpga_expected': args.fpga, 'sdram_user_supplied': args.sdram,
        'hps_ram_user_supplied': args.hps_ram, 'capture_host': platform.platform(),
        'note': 'A PASS requires a complete S line and reported DDRAM/CPU/SDRAM results.',
        'frequency_scope': 'FPGA fabric / DDRAM client requested clock; not HPS LPDDR physical clock',
    }
    summary = {mhz: {'windows': 0, 'max_ddram_errors': 0, 'min_mbs': None,
                     'max_mbs': None, 'cpu_mul_errors': None, 'cpu_alu_errors': None,
                     'sdram_errors': None, 'sdram_passes': None,
                     'capture_choice': None, 'sdram1_mb': None, 'sdram2_mb': None,
                     'sdram2_errors': None, 'sdram2_passes': None, 'step_reported': False,
                     'step_failed': None, 'failure_reason': None}
               for mhz in FREQUENCIES}
    stream = None
    last_freq = None
    try:
        if args.serial:
            try:
                import serial
            except ImportError as exc:
                ap.error('Install pyserial or use --input/stdin: ' + str(exc))
            stream = serial.Serial(args.serial, args.baud, timeout=1)
            # A serial idle timeout is not end-of-file: poll until Ctrl-C.
            def serial_lines():
                while True:
                    b = stream.readline()
                    if b:
                        yield b.decode('utf-8', errors='replace')
            lines = serial_lines()
        elif args.input:
            stream = args.input.open(encoding='utf-8', errors='replace')
            lines = stream
        else:
            lines = sys.stdin
        with raw_path.open('x', encoding='utf-8') as raw:
            raw.write(json.dumps(metadata, ensure_ascii=False) + '\n')
            for line in lines:
                message = parse_line(line.strip())
                if not message:
                    continue
                if 'clk' in message:
                    last_freq = int(message['clk'])
                message['time_utc'] = dt.datetime.now(dt.timezone.utc).isoformat()
                message['freq_mhz'] = last_freq
                raw.write(json.dumps(message, ensure_ascii=False) + '\n')
                raw.flush()
                if message['record'] not in ('C', 'M', 'S') or last_freq not in summary:
                    continue
                s = summary[last_freq]
                if message['record'] == 'S':
                    s['step_reported'] = True
                    s['step_failed'] = message.get('fail', 1)
                    s['failure_reason'] = message.get('reason')
                    if 'sdram_err' in message:
                        s['sdram_errors'] = message['sdram_err']
                    if 'sp' in message:
                        s['sdram_passes'] = message['sp']
                    if 'cap' in message:
                        s['capture_choice'] = message['cap']
                    for field, key in [('sdram1_mb', 's1_mb'), ('sdram2_mb', 's2_mb'),
                                       ('sdram2_errors', 's2_err'), ('sdram2_passes', 's2_sp')]:
                        if key in message:
                            s[field] = message[key]
                else:
                    s['windows'] += 1
                s['max_ddram_errors'] = max(s['max_ddram_errors'], message.get('err', 0))
                if 'mbs' in message:
                    v = message['mbs']
                    s['min_mbs'] = v if s['min_mbs'] is None else min(s['min_mbs'], v)
                    s['max_mbs'] = v if s['max_mbs'] is None else max(s['max_mbs'], v)
                for field in ('cpu_mul_errors', 'cpu_alu_errors'):
                    key = 'cpu_mul_err' if field == 'cpu_mul_errors' else 'cpu_alu_err'
                    if key in message:
                        s[field] = max(s[field] or 0, message[key])
    except KeyboardInterrupt:
        pass
    finally:
        if stream is not None:
            stream.close()

    with csv_path.open('x', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['board', 'fpga', 'sdram', 'hps_ram', 'freq_mhz', 'ddram_windows',
                    'ddram_errors_max', 'min_mbs', 'max_mbs', 'cpu_mul_errors',
                    'cpu_alu_errors', 'sdram_errors', 'sdram_passes', 'capture_choice',
                    'sdram1_detected_mb', 'sdram2_detected_mb', 'sdram2_errors', 'sdram2_passes',
                    'step_reported', 'step_failed', 'failure_reason', 'failure_description',
                    'ddram_status', 'cpu_status', 'sdram_status', 'sdram2_status'])
        for mhz, s in summary.items():
            ddr = ('NOT_TESTED' if s['windows'] == 0 and not s['step_reported'] else
                   'FAIL' if s['max_ddram_errors'] else
                   'PASS' if s['step_reported'] and s['step_failed'] == 0 and s['windows'] > 0 else
                   'INCOMPLETE')
            cpu = ('NOT_TESTED' if s['cpu_mul_errors'] is None or s['cpu_alu_errors'] is None else
                   ('FAIL' if s['cpu_mul_errors'] or s['cpu_alu_errors'] else
                    'PASS' if s['step_reported'] and s['step_failed'] == 0 else 'INCOMPLETE'))
            sdram = ('NOT_TESTED' if s['sdram_errors'] is None else
                     'FAIL' if s['sdram_errors'] else
                     'PASS' if s['step_reported'] and s['step_failed'] == 0 and (s['sdram_passes'] or 0) > 0 else
                     'INCOMPLETE')
            sdram2 = ('NOT_TESTED' if s['sdram2_errors'] is None else
                      'FAIL' if s['sdram2_errors'] else
                      'NOT_PRESENT' if s['sdram2_mb'] == 0 and s['sdram2_passes'] == 0 else
                      'PASS' if s['step_reported'] and s['step_failed'] == 0 and (s['sdram2_passes'] or 0) > 0 else
                      'INCOMPLETE')
            w.writerow([args.board, args.fpga, args.sdram, args.hps_ram, mhz, s['windows'],
                        s['max_ddram_errors'], s['min_mbs'], s['max_mbs'],
                        s['cpu_mul_errors'], s['cpu_alu_errors'],
                        s['sdram_errors'], s['sdram_passes'], s['capture_choice'],
                        s['sdram1_mb'], s['sdram2_mb'], s['sdram2_errors'], s['sdram2_passes'],
                        s['step_reported'], s['step_failed'], s['failure_reason'],
                        FAILURE_REASONS.get(s['failure_reason'], 'unknown'),
                        ddr, cpu, sdram, sdram2])
    print('Raw log: ' + str(raw_path))
    print('Frequency summary: ' + str(csv_path))
    print('WARNING: Zero errors in observed windows does not establish timing closure or long-term stability.')


if __name__ == '__main__':
    main()

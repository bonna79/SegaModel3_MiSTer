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
F = re.compile(r'\b(CLK|TRY|ERR|PASS|MBS|MIN|MED|MAX|AC|BGM|CPU_MUL_ERR|CPU_ALU_ERR|SDRAM_ERR|CAP|SP|S1_MB|S2_MB|S2_ERR|S2_SP|FAIL|REASON)\s+([0-9.]+)\b')
FAULT = re.compile(
    r'^E CLK (\d{3}) TRY ([0-3]) SLOT ([012]) KIND ([1-5]) CAP ([0-7]) '
    r'ADDR ([0-9A-Fa-f]{8}) EXP ([0-9A-Fa-f]{16}) GOT ([0-9A-Fa-f]{16})$')
FAULT_KINDS = {1: 'training_readback', 2: 'geometry_probe_readback',
               3: 'address_alias_readback', 4: 'stress_data_readback',
               5: 'dq_walking_bit_readback'}


def sdram_dq_mask(xor64):
    """Map four consecutive 16-bit SDRAM transfers into 16 physical DQ lanes.

    A bad bit 1, 17, 33, or 49 all implicate DQ1; this does not distinguish
    faulty writing from faulty readback or a timing/capture problem.
    """
    return sum(1 << bit for bit in range(16)
               if any(xor64 & (1 << (bit + 16 * transfer)) for transfer in range(4)))


def detect_target_host():
    """Best-effort MiSTer *Linux host* hints, never an FPGA electrical ID.

    A USB-UART logger running on a separate PC must not identify the PC as
    the device under test. Call only with explicit --probe-target-host.
    """
    paths = ('/proc/device-tree/model', '/sys/firmware/devicetree/base/model',
             '/proc/device-tree/compatible', '/sys/class/fpga_manager/fpga0/name')
    evidence = {}
    for path in paths:
        try:
            data = Path(path).read_bytes()[:4096]
        except (OSError, PermissionError):
            continue
        evidence[path] = data.replace(b'\x00', b' | ').decode('utf-8', 'replace').strip()
    dt_text = ' '.join(v for k, v in evidence.items() if 'device-tree' in k or 'devicetree' in k).lower()
    board = 'unknown'
    for needle, label in (('multisystem 2', 'MultiSystem 2'),
                          ('superstation one', 'SuperStation One'),
                          ('de10-nano', 'DE10-Nano')):
        if needle in dt_text:
            board = label
            break
    return {'board': board, 'evidence': evidence,
            'method': 'Linux device-tree strings; unverified if generic'}


def empty_step():
    return {'windows': 0, 'max_ddram_errors': 0, 'min_mbs': None,
            'max_mbs': None, 'cpu_mul_errors': None, 'cpu_alu_errors': None,
            'sdram_errors': None, 'sdram_passes': None,
            'capture_choice': None, 'sdram1_mb': None, 'sdram2_mb': None,
            'sdram2_errors': None, 'sdram2_passes': None, 'step_reported': False,
            'step_failed': None, 'failure_reason': None}


def update_step(s, message):
    """Merge UART observations without hiding an earlier failing attempt."""
    if message['record'] == 'S':
        s['step_reported'] = True
        s['step_failed'] = max(s['step_failed'] or 0, message.get('fail', 1))
        reason = message.get('reason')
        if s['failure_reason'] in (None, 0) and reason is not None:
            s['failure_reason'] = reason
        for field, key in [('sdram_errors', 'sdram_err'),
                           ('sdram_passes', 'sp'), ('sdram2_errors', 's2_err'),
                           ('sdram2_passes', 's2_sp')]:
            if key in message:
                s[field] = max(s[field] or 0, message[key])
        if 'cap' in message:
            s['capture_choice'] = message['cap']
        for field, key in [('sdram1_mb', 's1_mb'), ('sdram2_mb', 's2_mb')]:
            if key in message:
                s[field] = message[key]
    else:
        s['windows'] += 1
    s['max_ddram_errors'] = max(s['max_ddram_errors'], message.get('err', 0))
    if 'mbs' in message:
        v = message['mbs']
        s['min_mbs'] = v if s['min_mbs'] is None else min(s['min_mbs'], v)
        s['max_mbs'] = v if s['max_mbs'] is None else max(s['max_mbs'], v)
    for field, key in [('cpu_mul_errors', 'cpu_mul_err'),
                       ('cpu_alu_errors', 'cpu_alu_err')]:
        if key in message:
            s[field] = max(s[field] or 0, message[key])


def diagnose_series(status_by_mhz, resource):
    """Infer a *hypothesis* from measured results, never a hardware verdict.

    Only PASS and FAIL are strong observations. Missing, incomplete, or
    disabled frequencies must not be interpreted as successful tests.
    """
    observations = [(mhz, status_by_mhz.get(mhz, 'NOT_TESTED')) for mhz in FREQUENCIES]
    passed = [mhz for mhz, status in observations if status == 'PASS']
    failed = [mhz for mhz, status in observations if status == 'FAIL']
    result = {
        'resource': resource,
        'first_failure_mhz': min(failed) if failed else None,
        'highest_verified_pass_mhz': max(passed) if passed else None,
        'passed_mhz': passed,
        'failed_mhz': failed,
        'cause_hint': 'INSUFFICIENT_DATA',
        'confidence': 'low',
        'action': 'Complete a full step and capture its S UART report.',
    }
    if not failed:
        if passed:
            result.update(cause_hint='NO_FAULT_OBSERVED', confidence='observed',
                          action='No defect proved absent: repeat the intended 140 MHz load for several hours.')
        elif resource == 'sdram2' and any(status == 'NOT_PRESENT' for _, status in observations):
            result.update(cause_hint='SECOND_SLOT_NOT_ENABLED_OR_NOT_PRESENT', confidence='observed',
                          action='This does not test SDRAM2; check SDRAM2_EN and physical slot when a second module is installed.')
        return result

    first = min(failed)
    lower_good = [mhz for mhz in passed if mhz < first]
    higher_good = [mhz for mhz in passed if mhz > first]
    if higher_good:
        result.update(cause_hint='NON_MONOTONIC_OR_INTERMITTENT', confidence='low',
                      action='Repeat failed and passing frequencies after a cold boot; inspect capture phase, supply and bus noise.')
    elif lower_good and first >= 90:
        confidence = 'medium' if len(lower_good) >= 2 and first - max(lower_good) <= 10 else 'low'
        result.update(cause_hint='FREQUENCY_TIMING_MARGIN_SUSPECTED', confidence=confidence,
                      action='Repeat at the last passing frequency, then at the first failing frequency; inspect TimeQuest setup/hold and SDRAM read phase.')
    elif first <= 75 and not lower_good:
        result.update(cause_hint='BASELINE_HARDWARE_OR_CONTROLLER_SUSPECTED', confidence='low',
                      action='Repeat at 60 MHz after power-cycle; reseat/check SDRAM and slot, then compare with another known-good module and controller timing.')
    else:
        result.update(cause_hint='INSUFFICIENT_BASELINE_FOR_CAUSE', confidence='low',
                      action='Verify one or more lower frequencies before attributing the failure to RAM hardware or timing.')
    if resource == 'ddram' and 'TIMING' in result['cause_hint']:
        result['action'] += ' DDRAM MHz is the FPGA client/bridge clock, not the HPS physical DDR memory clock.'
    return result


def diagnose_capacity(rows, resource, expected_mb):
    """Cross-check claimed physical capacity against the alias probe.

    A missing upper chip, timing errors and wrong geometry can look alike.
    """
    column = 'sdram1_detected_mb' if resource == 'sdram1' else 'sdram2_detected_mb'
    actual = [(int(row['freq_mhz']), int(row[column])) for row in rows
              if row['step_reported'] and row[column] not in ('', None)]
    by_attempt = [{'mhz': int(row['freq_mhz']),
                   'try': int(row.get('attempt', 0)), 'detected_mb': int(row[column])}
                  for row in rows if row['step_reported'] and row[column] not in ('', None)]
    mismatched = [(mhz, mb) for mhz, mb in actual if mb != expected_mb]
    distinct = set(mb for _, mb in actual)
    changed = len(distinct) > 1
    hint = ('INCONSISTENT_CAPACITY_BY_FREQUENCY' if changed else
            'CAPACITY_OR_CHIP_DETECTION_MISMATCH' if expected_mb is not None and mismatched else
            'NO_CAPACITY_MISMATCH_OBSERVED' if expected_mb is not None else
            'CAPACITY_REPORTED_WITHOUT_KNOWN_REFERENCE' if actual else 'INSUFFICIENT_DATA')
    return {
        'expected_mb_user_supplied': expected_mb,
        'observed_mb_by_frequency': dict(actual),
        'observed_mb_by_attempt': by_attempt,
        'mismatches': [{'mhz': mhz, 'detected_mb': mb} for mhz, mb in mismatched] if expected_mb is not None else [],
        'cause_hint': hint,
        'note': 'Size-probe mismatch is not proof of a defective chip; a read-timing or wiring problem can imitate missing RAM.',
    }


def correlate_subsystems(row):
    """Indicate which observed subsystem failed, not the physical root cause."""
    if not row['step_reported']:
        return None
    bad = [name for name in ('ddram', 'cpu', 'sdram1', 'sdram2') if row[name] == 'FAIL']
    if len(bad) >= 2:
        cause = 'MULTIPLE_SUBSYSTEMS_COMMON_CLOCK_OR_POWER_POSSIBLE'
        advice = 'Compare power rails, common PLL and CDC timing before blaming two separate memory chips.'
    elif bad == ['ddram']:
        cause = 'FPGA_DDRAM_CLIENT_OR_BRIDGE_PATH'
        advice = 'Check FPGA DDRAM client timing, bridge handshake and address mapping; HPS DDR physical clock did not change.'
    elif bad == ['cpu']:
        cause = 'FPGA_FABRIC_ARITHMETIC_PATH'
        advice = 'Inspect ALM/DSP setup/hold and multiplier routing at the failing fabric clock.'
    elif bad in (['sdram1'], ['sdram2']):
        cause = 'SDRAM_SLOT_OR_READ_CAPTURE_PATH'
        advice = 'Check detected geometry, slot contacts, SDRAM phase, command setup/hold and repeat with a known-good module.'
    elif bad:
        cause = 'MIXED_SUBSYSTEM_FAILURE'
        advice = 'Inspect the individual per-resource counters before attributing a cause.'
    elif row['step_failed']:
        cause = 'PLL_OR_PROGRESS_FAILURE_WITHOUT_REPORTED_DATA_MISMATCH'
        advice = 'Read failure_reason; a timeout or PLL unlock is not proof that RAM bits are defective.'
    else:
        return None
    return {'mhz': row['freq_mhz'], 'failing_subsystems': bad,
            'cause_hint': cause, 'confidence': 'hypothesis', 'recommended_check': advice}


def parse_line(line):
    if not line or line[:1] not in ('C', 'M', 'D', 'S', 'E'):
        return None
    if line.startswith('E '):
        match = FAULT.fullmatch(line)
        if not match:
            return {'record': 'E', 'raw': line, 'parse_error': 'malformed_or_truncated_fault'}
        mhz, attempt, slot, kind, cap, addr, expected, actual = match.groups()
        expected_i, actual_i = int(expected, 16), int(actual, 16)
        is_ddram = int(slot) == 0
        xor64 = expected_i ^ actual_i
        dq_mask = None if is_ddram else sdram_dq_mask(xor64)
        return {'record': 'E', 'raw': line, 'clk': int(mhz), 'try': int(attempt),
                'slot': int(slot), 'kind': int(kind), 'capture': int(cap),
                'addr_hex': addr.upper(), 'expected_hex': expected.upper(),
                'actual_hex': actual.upper(),
                'xor_hex': f'{xor64:016X}',
                'dq_mask_hex': (f'{dq_mask:04X}' if dq_mask is not None else None),
                'dq_bits': ([bit for bit in range(16) if dq_mask & (1 << bit)]
                            if dq_mask is not None else None),
                'mismatch': expected_i != actual_i,
                'operation': 'write_then_readback',
                'failure_phase': ('ddram_data_readback' if is_ddram else
                                  FAULT_KINDS[int(kind)]),
                'address_unit': ('DDRAM 64-bit word offset from 0x30000000' if is_ddram
                                 else 'SDRAM controller word address'),
                'root_cause': 'undetermined_write_or_read_or_timing'}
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
    ap.add_argument('--board', help='physical board, e.g. MultiSystem 2 or SuperStation One')
    ap.add_argument('--probe-target-host', action='store_true',
                    help='logger runs on the target MiSTer Linux; inspect device-tree (not the UART PC)')
    ap.add_argument('--fpga', default='5CSEBA6U23I7 (compiled target, not read from silicon)')
    ap.add_argument('--sdram', default='unknown (specify --sdram)')
    ap.add_argument('--hps-ram', default='unknown (specify --hps-ram)')
    ap.add_argument('--expected-sdram1-mb', type=int, choices=(32, 64, 128),
                    help='physical size fitted in slot 1 (optional, never auto-assumed)')
    ap.add_argument('--expected-sdram2-mb', type=int, choices=(0, 32, 64, 128),
                    help='physical size in slot 2, 0 if not installed (optional)')
    ap.add_argument('--output-dir', type=Path, default=Path('.'))
    args = ap.parse_args(argv)
    stamp = dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    raw_path = args.output_dir / f'ms2_stress_{stamp}.jsonl'
    csv_path = args.output_dir / f'ms2_stress_{stamp}.csv'
    attempts_path = args.output_dir / f'ms2_attempts_{stamp}.csv'
    faults_path = args.output_dir / f'ms2_faults_{stamp}.csv'
    diagnosis_path = args.output_dir / f'ms2_diagnosis_{stamp}.json'

    target_probe = detect_target_host() if args.probe_target_host else None
    board = args.board or (target_probe['board'] if target_probe else 'unknown')
    board_source = ('operator' if args.board else 'device_tree' if target_probe and
                    target_probe['board'] != 'unknown' else 'unknown')

    metadata = {
        'kind': 'metadata', 'started_utc': stamp, 'board': board,
        'board_source': board_source, 'board_user_supplied': args.board,
        'target_host_probe': target_probe,
        'fpga_expected': args.fpga, 'sdram_user_supplied': args.sdram,
        'hps_ram_user_supplied': args.hps_ram, 'capture_host': platform.platform(),
        'expected_sdram1_mb': args.expected_sdram1_mb,
        'expected_sdram2_mb': args.expected_sdram2_mb,
        'note': 'A PASS requires a complete S line and reported DDRAM/CPU/SDRAM results.',
        'frequency_scope': 'FPGA fabric / DDRAM client requested clock; not HPS LPDDR physical clock',
    }
    summary = {mhz: empty_step() for mhz in FREQUENCIES}
    attempts = {}  # (frequency MHz, TRY 0..3) -> independent evidence
    faults = []
    malformed_faults = 0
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
                if message['record'] == 'E':
                    if 'parse_error' in message:
                        malformed_faults += 1
                    elif message['clk'] in FREQUENCIES:
                        faults.append(message)
                    continue
                if message['record'] not in ('C', 'M', 'S') or last_freq not in summary:
                    continue
                attempt = int(message.get('try', 0))
                if attempt not in (0, 1, 2, 3):
                    continue  # raw JSONL still preserves the unexpected value
                update_step(summary[last_freq], message)
                update_step(attempts.setdefault((last_freq, attempt), empty_step()), message)
    except KeyboardInterrupt:
        pass
    finally:
        if stream is not None:
            stream.close()

    diagnosis_rows = []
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
            diagnosis_rows.append({
                'freq_mhz': mhz,
                'step_reported': s['step_reported'],
                'step_failed': s['step_failed'],
                'sdram1_detected_mb': s['sdram1_mb'],
                'sdram2_detected_mb': s['sdram2_mb'],
                'ddram': ddr, 'cpu': cpu, 'sdram1': sdram, 'sdram2': sdram2,
            })
            w.writerow([board, args.fpga, args.sdram, args.hps_ram, mhz, s['windows'],
                        s['max_ddram_errors'], s['min_mbs'], s['max_mbs'],
                        s['cpu_mul_errors'], s['cpu_alu_errors'],
                        s['sdram_errors'], s['sdram_passes'], s['capture_choice'],
                        s['sdram1_mb'], s['sdram2_mb'], s['sdram2_errors'], s['sdram2_passes'],
                        s['step_reported'], s['step_failed'], s['failure_reason'],
                        FAILURE_REASONS.get(s['failure_reason'], 'unknown'),
                        ddr, cpu, sdram, sdram2])

    # Unlike the 19-row frequency overview, this file NEVER merges the
    # baseline and the three confirmation attempts at the same MHz.
    attempt_rows = []
    with attempts_path.open('x', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['board', 'fpga', 'freq_mhz', 'try', 'result', 'step_reported',
                    'step_failed', 'reason', 'reason_description', 'ddram_windows',
                    'ddram_errors_max', 'min_mbs', 'max_mbs', 'cpu_mul_errors',
                    'cpu_alu_errors', 'sdram1_errors', 'sdram1_passes',
                    'sdram1_detected_mb', 'sdram2_errors', 'sdram2_passes',
                    'sdram2_detected_mb', 'capture_choice'])
        for (mhz, attempt), s in sorted(attempts.items()):
            status = ('INCOMPLETE' if not s['step_reported'] else
                      'FAIL' if s['step_failed'] else
                      'PASS' if s['windows'] > 0 and (s['sdram_passes'] or 0) > 0 else
                      'INCOMPLETE')
            attempt_rows.append({
                'freq_mhz': mhz, 'attempt': attempt, 'result': status,
                'step_reported': s['step_reported'],
                'sdram1_detected_mb': s['sdram1_mb'],
                'sdram2_detected_mb': s['sdram2_mb'],
                'reason': s['failure_reason'],
            })
            w.writerow([board, args.fpga, mhz, attempt, status,
                        s['step_reported'], s['step_failed'], s['failure_reason'],
                        FAILURE_REASONS.get(s['failure_reason'], 'unknown'),
                        s['windows'], s['max_ddram_errors'], s['min_mbs'],
                        s['max_mbs'], s['cpu_mul_errors'], s['cpu_alu_errors'],
                        s['sdram_errors'], s['sdram_passes'], s['sdram1_mb'],
                        s['sdram2_errors'], s['sdram2_passes'], s['sdram2_mb'],
                        s['capture_choice']])

    retry_events = []
    with faults_path.open('x', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['board', 'fpga_compiled_target', 'freq_mhz', 'try', 'slot',
                    'phase', 'capture', 'address_hex', 'address_unit',
                    'expected_hex64', 'actual_hex64', 'xor_hex64',
                    'sdram_dq_mask_hex', 'sdram_dq_bits',
                    'mismatch', 'operation', 'root_cause', 'time_utc'])
        for event in faults:
            w.writerow([board, args.fpga, event['clk'], event['try'], event['slot'],
                        event['failure_phase'], event['capture'], event['addr_hex'],
                        event['address_unit'], event['expected_hex'], event['actual_hex'],
                        event['xor_hex'], event['dq_mask_hex'],
                        ','.join(map(str, event['dq_bits'] or [])),
                        event['mismatch'], event['operation'],
                        event['root_cause'], event['time_utc']])
    for mhz in FREQUENCIES:
        retries = [row for row in attempt_rows
                   if row['freq_mhz'] == mhz and row['attempt'] > 0]
        if not retries:
            continue
        results = {row['attempt']: row['result'] for row in retries}
        outcome = ('RETESTS_INCOMPLETE' if any(i not in results or
                   results[i] == 'INCOMPLETE' for i in (1, 2, 3)) else
                   'RETEST_FAILED_STOP' if any(results[i] == 'FAIL' for i in (1, 2, 3)) else
                   'RETESTS_PASSED_CONTINUE')
        retry_events.append({'mhz': mhz, 'policy': 'three_full_retests_stop_on_any_failure',
                             'results_by_try': results, 'outcome': outcome})

    diagnosis = {
        'kind': 'diagnosis', 'generated_utc': stamp,
        'hardware': metadata,
        'evidence': 'UART only; synthetic CSV/test vectors are NOT board measurements',
        'hypotheses': {
            name: diagnose_series({row['freq_mhz']: row[name] for row in diagnosis_rows}, name)
            for name in ('ddram', 'cpu', 'sdram1', 'sdram2')
        },
        'retest_events': retry_events,
        'readback_faults': {'valid_snapshots': len(faults), 'malformed_or_truncated': malformed_faults,
                            'by_slot': {str(slot): sum(f['slot'] == slot for f in faults)
                                        for slot in (0, 1, 2)},
                            'sdram_dq_hits': {str(bit): sum(bit in (f['dq_bits'] or [])
                                                            for f in faults)
                                              for bit in range(16)},
                            'note': 'First terminal readback failure per slot and attempt; cannot prove whether write or read was electrically wrong.'},
        'capacity_checks': {
            'sdram1': diagnose_capacity(attempt_rows, 'sdram1', args.expected_sdram1_mb),
            'sdram2': diagnose_capacity(attempt_rows, 'sdram2', args.expected_sdram2_mb),
        },
        'cross_subsystem_events': [event for row in diagnosis_rows
                                   if (event := correlate_subsystems(row)) is not None],
        'interpretation_limits': [
            'A first failure at high MHz after lower passes suggests clock/phase or timing margin, not a defective RAM die.',
            'A first failure at 60 MHz suggests baseline RAM, slot, power, wiring, controller or capture configuration; none is proven individually.',
            'Missing reports and incomplete steps are never counted as PASS.',
            'A failed baseline stays recorded even if all three retests pass; this is an intermittence clue.',
            'A 128-MB module with an unreadable upper chip may look like 64 MB.',
            'DDRAM sweep MHz changes only the FPGA client/bridge clock, NOT the HPS physical DDR clock.',
            'E records contain the first readback failure per tested subsystem and attempt, not every failing beat.',
            'The compiled FPGA target is not a hardware ID; operator board names may not be independently verified.',
            'Repeat failures on cold/warm boots and a known-good module before diagnosing defective hardware.',
        ],
    }
    with diagnosis_path.open('x', encoding='utf-8') as f:
        json.dump(diagnosis, f, ensure_ascii=False, indent=2)
        f.write('\n')
    print('Raw log: ' + str(raw_path))
    print('Frequency summary: ' + str(csv_path))
    print('All frequency attempts: ' + str(attempts_path))
    print('SDRAM first-fault addresses/data: ' + str(faults_path))
    print('Cause hypotheses: ' + str(diagnosis_path))
    print('WARNING: Zero errors in observed windows does not establish timing closure or long-term stability.')


if __name__ == '__main__':
    main()

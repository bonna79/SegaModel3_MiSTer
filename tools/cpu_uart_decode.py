#!/usr/bin/env python3
"""Decode format DC (branch cpu-measure-135, macro M3_CPU_UART): the CPU's busy time and translation events, once a
second, plus a 4- and 8-entry LRU micro-TLB model (4 KiB pages) over every data access. A baseline of today's CPU in
real races for the author's CPU rebuild (wip/cpu-rebuild/func NOTES 11: BAT and real mode through the micro-TLB).

Log on the MiSTer:  stty -F /dev/ttyS1 115200 raw; cat /dev/ttyS1 > cpu.log
Then:               python3 cpu_uart_decode.py cpu.log [--hz 135000000] [--csv out.csv]

Words B0..BB (rtl/dbg/m3_cpu_uart.sv), all but B0 free-running counters (difference between reports):
  B0 {DC, FIFO overflow seen, game, report}   B1 {3D frames ended, vblanks}   B2 instructions retired
  B3 idle clocks (last retirement in the game's frame-wait loops)   B4 DMA wait clocks (the game's DMA polls)
  B5 DTLB misses   B6 ITLB misses   B7 today's data micro-TLB misses   B8 data accesses
  B9 4-entry LRU model misses   BA 8-entry LRU model misses   BB data memory wait clocks
"""
import argparse, re, sys

ap = argparse.ArgumentParser()
ap.add_argument('log')
ap.add_argument('--hz', type=float, default=135e6)
ap.add_argument('--csv')
a = ap.parse_args()
HZ = a.hz
NW = 12

reps, cur = [], None
for ln in open(a.log, errors='replace'):
    m = re.match(r'\s*B([0-9A-F])\s+([0-9A-F]{8})\s*$', ln)
    if not m:
        continue
    i, v = int(m.group(1), 16), int(m.group(2), 16)
    if i == 0:
        if cur is not None and len(cur) == NW:
            reps.append(cur)
        cur = {0: v} if (v >> 24) == 0xDC else None
    elif cur is not None and i == len(cur):
        cur[i] = v
if cur is not None and len(cur) == NW:
    reps.append(cur)

d32 = lambda p, q, k: (q[k] - p[k]) % (1 << 32)
d16 = lambda x, y: (y - x) % (1 << 16)
GAME = {0: 'other', 1: 'Daytona 2', 2: 'Sega Rally 2'}

rows, ovf = [], False
for p, q in zip(reps, reps[1:]):
    if (q[0] & 0xFFFF) != ((p[0] & 0xFFFF) + 1) & 0xFFFF:
        continue                                    # a report lost in between: skip the pair
    ovf |= bool((q[0] >> 18) & 1)
    fps = d16(p[1] >> 16, q[1] >> 16); vbl = d16(p[1] & 0xFFFF, q[1] & 0xFFFF)
    clk = HZ                                        # a report a second (REPORT_CYCLES = CLK_HZ)
    busy = clk - d32(p, q, 3)
    f = max(fps, 1)
    acc = d32(p, q, 8)
    rows.append(dict(
        t=q[0] & 0xFFFF, game=(q[0] >> 16) & 3, fps=fps, vbl=vbl, mips=d32(p, q, 2) / 1e6,
        busy=100 * busy / clk,
        bpf=(busy / f) / (clk / vbl) if vbl else 0.0,   # busy per 3D frame, in vblanks
        dmaw=100 * d32(p, q, 4) / clk,
        dtlb=d32(p, q, 5) / f, itlb=d32(p, q, 6) / f, utlb=d32(p, q, 7) / f,
        acc=acc / f, m4=d32(p, q, 9) / f, m8=d32(p, q, 10) / f,
        m4r=100 * d32(p, q, 9) / acc if acc else 0.0, m8r=100 * d32(p, q, 10) / acc if acc else 0.0,
        dmw=100 * d32(p, q, 11) / clk))

print('  s fps vbl  MIPS busy% busy/fr dmaW%  dmw%  | per 3D frame: DTLB  ITLB  uTLBnow  dataAcc   LRU4  LRU8 | miss% LRU4 LRU8')
for r in rows:
    print(f"{r['t']:3d} {r['fps']:3d} {r['vbl']:3d} {r['mips']:5.1f} {r['busy']:5.1f}  {r['bpf']:5.3f} {r['dmaw']:5.2f} {r['dmw']:5.1f}  |"
          f"       {r['dtlb']:6.0f} {r['itlb']:5.0f} {r['utlb']:7.0f} {r['acc']:9.0f} {r['m4']:6.0f} {r['m8']:5.0f} |      {r['m4r']:5.2f} {r['m8r']:5.2f}")
if rows:
    n = len(rows)
    av = lambda k: sum(r[k] for r in rows) / n
    print(f"\n{GAME.get(rows[-1]['game'], '?')}, mean over {n} s: {av('fps'):.1f} fps, CPU busy {av('busy'):.1f}% "
          f"({av('bpf'):.3f} vblank per 3D frame), DMA wait {av('dmaw'):.2f}%, data memory wait {av('dmw'):.1f}%; per 3D frame: "
          f"DTLB misses {av('dtlb'):.0f}, ITLB {av('itlb'):.0f}, today's micro-TLB misses {av('utlb'):.0f}, data accesses {av('acc'):.0f}, "
          f"model misses LRU4 {av('m4'):.0f} ({av('m4r'):.2f}%), LRU8 {av('m8'):.0f} ({av('m8r'):.2f}%)")
    if ovf:
        print("WARNING: the model's FIFO overflowed at least once (model counts slightly low)")
if a.csv and rows:
    with open(a.csv, 'w') as fo:
        ks = list(rows[0])
        fo.write(','.join(ks) + '\n')
        for r in rows:
            fo.write(','.join(f'{r[k]:.4f}' if isinstance(r[k], float) else str(r[k]) for k in ks) + '\n')
print(f"{len(reps)} reports, {len(rows)} seconds decoded", file=sys.stderr)

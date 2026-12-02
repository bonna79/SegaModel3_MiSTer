#!/usr/bin/env python3
"""Decode format DB (branch dma-measure-135, macro M3_DMA_UART): the Real3D DMA's cost, once a second.

Log on the MiSTer:  stty -F /dev/ttyS1 115200 raw; cat /dev/ttyS1 > dma.log
Then:               python3 dma_uart_decode.py dma.log [--hz 135000000] [--csv out.csv]

Words B0..BB (m3_system g_dma_uart), all but B0 free-running counters (difference between reports):
  B0 {DB, game, report}  game 1 Daytona 2 / Step 2.x, 2 Sega Rally 2, 0 other
  B1 {3D frames ended, vblanks}       B2 instructions retired
  B3 move engine busy clocks          B4 busy with no word for the host port (source side: bus, snoop, reads)
  B5 a word waiting for the host port (Real3D side)    B6 engine bus request waiting for its acknowledge
  B7 words to the host port           B8 {moves, long moves >= 3000 clocks}    B9 clocks inside long moves
  BA CPU bus request waiting while the engine is busy
  BB DMA wait: clocks with the CPU's last retirement in the game's Real3D DMA poll windows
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
        cur = {0: v} if (v >> 24) == 0xDB else None
    elif cur is not None and i == len(cur):
        cur[i] = v
if cur is not None and len(cur) == NW:
    reps.append(cur)

d32 = lambda p, q, k: (q[k] - p[k]) % (1 << 32)
d16 = lambda x, y: (y - x) % (1 << 16)
GAME = {0: 'other', 1: 'Daytona 2 / Step 2.x', 2: 'Sega Rally 2'}

rows = []
for p, q in zip(reps, reps[1:]):
    if (q[0] & 0xFFFF) != ((p[0] & 0xFFFF) + 1) & 0xFFFF:
        continue                                    # a report lost in between: skip the pair
    busy = d32(p, q, 3); words = d32(p, q, 7)
    rows.append(dict(
        t=q[0] & 0xFFFF, game=(q[0] >> 16) & 3,
        fps=d16(p[1] >> 16, q[1] >> 16), vbl=d16(p[1] & 0xFFFF, q[1] & 0xFFFF),
        mips=d32(p, q, 2) / 1e6,
        busy=100 * busy / HZ, src=100 * d32(p, q, 4) / HZ, r3d=100 * d32(p, q, 5) / HZ,
        gnt=100 * d32(p, q, 6) / HZ, cpuw=100 * d32(p, q, 10) / HZ, dmaw=100 * d32(p, q, 11) / HZ,
        words=words, cpw=busy / words if words else 0.0,
        moves=d16(p[8] >> 16, q[8] >> 16), lng=d16(p[8] & 0xFFFF, q[8] & 0xFFFF),
        lpct=100 * d32(p, q, 9) / busy if busy else 0.0))

print('  s fps vbl  MIPS  dmaWait%  busy%  src%  r3d%  gnt%  cpuW%   words clk/w  moves long long%')
for r in rows:
    print(f"{r['t']:3d} {r['fps']:3d} {r['vbl']:3d} {r['mips']:5.1f}  {r['dmaw']:7.2f}  {r['busy']:5.2f} {r['src']:5.2f} {r['r3d']:5.2f}"
          f" {r['gnt']:5.2f} {r['cpuw']:5.2f}  {r['words']:6d} {r['cpw']:5.1f}  {r['moves']:5d} {r['lng']:4d} {r['lpct']:5.1f}")
if rows:
    n = len(rows)
    av = lambda k: sum(r[k] for r in rows) / n
    tw = sum(r['words'] for r in rows)
    print(f"\n{GAME.get(rows[-1]['game'], '?')}, mean over {n} s: {av('fps'):.1f} fps, DMA wait (game windows) {av('dmaw'):.2f}% of time, "
          f"engine busy {av('busy'):.2f}% (source side {av('src'):.2f}, Real3D side {av('r3d'):.2f}, bus grant wait {av('gnt'):.2f}), "
          f"CPU bus wait during moves {av('cpuw'):.2f}%, {av('words'):.0f} words/s, "
          f"{sum(r['busy'] for r in rows) * HZ / 100 / max(1, tw):.1f} clk/word, {av('moves'):.0f} moves/s ({av('lng'):.0f} long)")
if a.csv and rows:
    with open(a.csv, 'w') as f:
        ks = list(rows[0])
        f.write(','.join(ks) + '\n')
        for r in rows:
            f.write(','.join(f'{r[k]:.4f}' if isinstance(r[k], float) else str(r[k]) for k in ks) + '\n')
print(f"{len(reps)} reports, {len(rows)} seconds decoded", file=sys.stderr)

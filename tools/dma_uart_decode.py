#!/usr/bin/env python3
"""Decode format DA (branch dma-measure-135, macro M3_DMA_UART): the Real3D DMA's cost, once a second.

Log on the MiSTer:  stty -F /dev/ttyS1 115200 raw; cat /dev/ttyS1 > dma.log
Then:               python3 dma_uart_decode.py dma.log [--hz 135000000] [--csv out.csv]

Words B0..BF (m3_system g_dma_uart):
  B0 {DA, 00, report}       B1 Real3D {drops, draws, longest swap wait /256 clk}
  B2 instructions retired   B3 engine busy clocks       B4 busy, no word for the host port (source side)
  B5 word waiting for the host port (Real3D side)       B6 engine bus request waiting for acknowledge
  B7 words to the host port B8 {moves, long moves >= 3000 clk}   B9 clocks inside long moves
  BA frame busy {min, max} /256 clk   BB bins {<0.9, 0.9-1.0, 1.0-1.1, 1.1-1.25}
  BC {1.25-1.5, >=1.5, game, frames}  BD CPU bus request waiting while the engine is busy
  BE longest frame {DMA wait, rest} /256 clk          BF DMA wait summed over the second /256 clk
B2-B9 and BD are free-running counters: the per-second figure is the difference between reports (mod 2^32).
"""
import argparse, re, sys

ap = argparse.ArgumentParser()
ap.add_argument('log')
ap.add_argument('--hz', type=float, default=135e6)
ap.add_argument('--csv')
a = ap.parse_args()
HZ = a.hz
VBL = 656 * 424 / 16e6 * HZ          # clocks in a vblank (m3_frame_busy's P)

reps, cur = [], {}
for ln in open(a.log, errors='replace'):
    m = re.match(r'\s*B([0-9A-F])\s+([0-9A-F]{8})\s*$', ln)
    if not m:
        continue
    i, v = int(m.group(1), 16), int(m.group(2), 16)
    if i == 0:
        if len(cur) == 16:
            reps.append(cur)
        cur = {} if (v >> 24) == 0xDA else None
        if cur is None:
            continue
    if cur is not None:
        cur[i] = v
if cur and len(cur) == 16:
    reps.append(cur)

def d(x, y, k, bits=32):
    return (y[k] - x[k]) % (1 << bits)

rows = []
for p, q in zip(reps, reps[1:]):
    if (q[0] & 0xFFFF) != ((p[0] & 0xFFFF) + 1) & 0xFFFF:
        continue                                   # a report was lost: skip the pair
    busy = d(p, q, 3); src = d(p, q, 4); r3d = d(p, q, 5); gnt = d(p, q, 6); words = d(p, q, 7)
    moves = ((q[8] >> 16) - (p[8] >> 16)) & 0xFFFF; lng = ((q[8] & 0xFFFF) - (p[8] & 0xFFFF)) & 0xFFFF
    lclk = d(p, q, 9); cpuw = d(p, q, 13); ins = d(p, q, 2)
    bins = [(q[11] >> 24) & 255, (q[11] >> 16) & 255, (q[11] >> 8) & 255, q[11] & 255,
            (q[12] >> 24) & 255, (q[12] >> 16) & 255]
    frames = q[12] & 255; game = (q[12] >> 8) & 3
    fmax = (q[10] & 0xFFFF) * 256 / VBL; fmin = (q[10] >> 16) * 256 / VBL if (q[10] >> 16) != 0xFFFF else 0
    dmaw = q[15] * 256
    rows.append(dict(t=q[0] & 0xFFFF, frames=frames, game=game,
                     busy=100 * busy / HZ, src=100 * src / HZ, r3d=100 * r3d / HZ, gnt=100 * gnt / HZ,
                     cpuw=100 * cpuw / HZ, dmaw=100 * dmaw / HZ, words=words,
                     cpw=busy / words if words else 0, moves=moves, lng=lng,
                     lpct=100 * lclk / busy if busy else 0, mips=ins / 1e6,
                     fmin=fmin, fmax=fmax, lw=(q[14] >> 16) * 256 / VBL, lr=(q[14] & 0xFFFF) * 256 / VBL,
                     b=bins, draws=(q[1] >> 16) & 255, drops=(q[1] >> 24) & 255))

hdr = ('  s  fr  busy%  src%  r3d%  gnt%  cpuW%  dmaW%  words  clk/w  moves long long%  MIPS  '
       'frame min/max vbl  longest {dma, rest}  bins <.9 .9-1 1-1.1 1.1-1.25 1.25-1.5 >1.5  draws drops')
print(hdr)
for r in rows:
    print(f"{r['t']:3d} {r['frames']:3d} {r['busy']:6.2f} {r['src']:5.2f} {r['r3d']:5.2f} {r['gnt']:5.2f} {r['cpuw']:6.2f}"
          f" {r['dmaw']:6.2f} {r['words']:6d} {r['cpw']:6.1f} {r['moves']:6d} {r['lng']:4d} {r['lpct']:5.1f} {r['mips']:5.1f}"
          f"   {r['fmin']:.2f}/{r['fmax']:.2f}      {r['lw']:.3f} {r['lr']:.3f}        "
          + ' '.join(f'{x:3d}' for x in r['b']) + f"   {r['draws']:3d} {r['drops']:3d}")
if rows:
    n = len(rows)
    av = lambda k: sum(r[k] for r in rows) / n
    print(f"\nmean over {n} s: busy {av('busy'):.2f}%  source side {av('src'):.2f}%  Real3D side {av('r3d'):.2f}%  "
          f"bus grant wait {av('gnt'):.2f}%  CPU bus wait in moves {av('cpuw'):.2f}%  DMA wait (game windows) {av('dmaw'):.2f}%  "
          f"{av('words'):.0f} words/s  {sum(r['busy'] for r in rows) * HZ / 100 / max(1, sum(r['words'] for r in rows)):.1f} clk/word")
if a.csv:
    with open(a.csv, 'w') as f:
        ks = [k for k in rows[0] if k != 'b'] if rows else []
        f.write(','.join(ks + ['b09', 'b10', 'b11', 'b125', 'b15', 'bgt15']) + '\n')
        for r in rows:
            f.write(','.join(f'{r[k]:.4f}' if isinstance(r[k], float) else str(r[k]) for k in ks)
                    + ',' + ','.join(str(x) for x in r['b']) + '\n')
print(f"\n{len(reps)} reports, {len(rows)} seconds decoded", file=sys.stderr)

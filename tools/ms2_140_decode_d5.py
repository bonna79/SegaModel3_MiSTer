#!/usr/bin/env python3
"""Decode the 140 MHz MultiSystem 2 diagnostic overlay's row-5 columns 1-3.

Usage: python3 tools/ms2_140_decode.py 140000FE 00023506 14010002
       python3 tools/ms2_140_decode_d5.py --uart log.txt   (UART reports, format D5)

UART format D5 (branch test-sega-model3-140mhz): every 100 ms the core sends 10 lines
"B0 xxxxxxxx" .. "B9 xxxxxxxx":
  B0 1400 + boot gates byte + loader byte   B1 SDRAM calibration
  B2 bytes loaded; after a fatal exception: its DAR
  B3 last retired PC                        B4 instructions retired
  B5 frames ended (wraps) | sample number   B6 fatal exception: vector/0x100 | DSISR[0:7] | SRR1[0:15]
  B7 fatal exception SRR0 (D5D5D5D5 = none yet)
  B8 interrupt state | interrupt enable | bits now: 15 Real3D-DMA busy, 14 DMA irq, 13 host word valid,
     12 host word taken, 11 DMA bus req, 10 DMA bus ack, 9 DMA reg req, 8 DMA reg ack, 7 DDRAM busy,
     6 DDRAM write, 5 DDRAM read, 4 geometry busy, 3 raster busy, 2 CPU ext_int, 1 vblank, 0 always 1
  B9 host-port words taken (wraps) | DDRAM write beats accepted (wraps)
A fatal exception = the first entry, after game code ran, into a boot ROM vector FFF00x00
(MSR[IP]=1): Daytona 2's ROM then saves the registers at RAM 0x780000 and loops forever.
"""

import argparse


BOOT = (
    "memory reset released",
    "SDRAM controller ready",
    "SDRAM calibration finished",
    "SDRAM usable",
    "HPS DDRAM ready",
    "DDRAM bridge enabled",
    "ROMs loaded",
    "loader busy",
)
CONTROL = (
    "reserved",
    "download active",
    "word strobe",
    "download back-pressure",
    "loader overflow",
    "system held in reset",
    "second SDRAM OK (or not used)",
    "reset request",
)
CAL_FLAGS = (
    "no passing window",
    "narrow window",
    "all phases pass",
    "window clamped",
    "window outside allowed band",
    "final verification failed",
)


def read_hex(value: str) -> int:
    result = int(value, 16)
    if not 0 <= result <= 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("value must fit in 32 bits")
    return result


def decode(boot: int, cal: int, control: int) -> str:
    if boot >> 8 != 0x140000 or control >> 8 != 0x140100:
        raise ValueError("wrong diagnostic markers: use the branch's row-5 columns 1 and 3")
    if cal >> 25:
        raise ValueError("calibration word has nonzero reserved bits")

    lines = ["Boot gates (140000XX):"]
    lines.extend(
        f"  bit {7 - i} {name}: {'yes' if boot & (1 << (7 - i)) else 'no'}"
        for i, name in enumerate(BOOT)
    )
    flags = (cal >> 19) & 0x3F
    lines.append("SDRAM calibration:")
    lines.append(f"  width: {(cal >> 12) & 0x7F} steps")
    lines.append(f"  last passing phase: {(cal >> 6) & 0x3F}")
    lines.append(f"  selected capture phase: {cal & 0x3F}")
    lines.append("  flags: " + (
        ", ".join(name for bit, name in enumerate(CAL_FLAGS) if flags & (1 << bit))
        or "none"
    ))
    lines.append("Loader and reset (140100XX):")
    lines.extend(
        f"  bit {7 - i} {name}: {'yes' if control & (1 << (7 - i)) else 'no'}"
        for i, name in enumerate(CONTROL)
    )
    return "\n".join(lines)


def uart(path: str) -> None:
    """Format D5: 10 lines B0..B9 every 100 ms (see the module docstring)."""
    import re
    words, reports = {}, []
    for line in open(path, errors="replace"):
        m = re.search(r"\bB([0-9]) ([0-9A-F]{8})\b", line)
        if not m:
            continue
        idx = int(m.group(1))
        if idx == 0:
            words = {}
        words[idx] = int(m.group(2), 16)
        if idx == 9 and len(words) == 10:
            reports.append(words)
    VEC = {2: "machine check", 3: "DSI (data access)", 4: "ISI (instruction access)", 5: "external",
           6: "alignment", 7: "program", 8: "FP unavailable", 9: "decrementer", 0xC: "system call",
           0xD: "trace", 0x10: "ITLB miss", 0x11: "DTLB load miss", 0x12: "DTLB store miss",
           0x13: "instruction breakpoint", 0x14: "system management"}
    print("sample  gates  last_pc   insn/100ms  frames  irq_st irq_en  bits(15..0)       host_words ddr_wr")
    prev = None
    for w in reports:
        seq = w[5] & 0xFFFF
        if prev:
            insn = (w[4] - prev[4]) & 0xFFFFFFFF
            fr = ((w[5] >> 16) - (prev[5] >> 16)) & 0xFFFF
            hw = ((w[9] >> 16) - (prev[9] >> 16)) & 0xFFFF
            dw = ((w[9] & 0xFFFF) - (prev[9] & 0xFFFF)) & 0xFFFF
            print(f"{seq:6d}  {(w[0] >> 8) & 0xFF:02X}     {w[3]:08X} {insn:10d}  {fr:5d}   {w[8] >> 24:02X}     {(w[8] >> 16) & 0xFF:02X}"
                  f"     {w[8] & 0xFFFF:016b}  {hw:6d}    {dw:6d}")
        prev = w
    print(f"{len(reports)} reports")
    fatal = [w for w in reports if (w[6] >> 24) & 0x1F]
    if fatal:
        w = fatal[0]
        vec = (w[6] >> 24) & 0x1F
        print(f"FATAL EXCEPTION from sample {w[5] & 0xFFFF}: vector {vec:X}00 = {VEC.get(vec, '?')}")
        print(f"  SRR0 {w[7]:08X}   SRR1[0:15] {w[6] & 0xFFFF:04X}   DSISR[0:7] {(w[6] >> 16) & 0xFF:02X}"
              f"   DAR {fatal[-1][2]:08X} (latest sample)")
    elif reports:
        print("no fatal exception seen")


def main() -> None:
    import sys
    if len(sys.argv) == 3 and sys.argv[1] == "--uart":
        uart(sys.argv[2])
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("boot", type=read_hex, help="row 5, column 1")
    parser.add_argument("calibration", type=read_hex, help="row 5, column 2")
    parser.add_argument("control", type=read_hex, help="row 5, column 3")
    args = parser.parse_args()
    try:
        print(decode(args.boot, args.calibration, args.control))
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

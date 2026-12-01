#!/usr/bin/env python3
"""Decode the 140 MHz MultiSystem 2 diagnostic overlay's row-5 columns 1-3.

Usage: python3 tools/ms2_140_decode.py 140000FE 00023506 14010002
       python3 tools/ms2_140_decode.py --uart log.txt   (UART reports, format D3)

UART format D3 (branch test-sega-model3-140mhz): every 100 ms the core sends 16 lines
"B0 xxxxxxxx" .. "BF xxxxxxxx" (older builds: 14 lines, B0..BD):
  B0 1400 + boot gates byte + loader byte   B1 SDRAM calibration      B2 bytes loaded
  B3 last retired PC                        B4 instructions retired   B5 D3 + sample number
  B6 geometry starts | frame starts         B7 frame ends | renders done
  B8 SDRAM req cycles | ack cycles          B9 DDRAM read commands | write beats
  BA DDRAM read beats asked | returned (the difference = beats still outstanding)
  BB status bits                            BC last SRR0              BD last DDRAM read address
  BE fatal exception: vector/0x100 (0 = none yet) | DSISR bits 0-7 | SRR1 bits 0-15
  BF fatal exception SRR0 (B2 becomes its DAR once the boot ROM handler has read it)
A fatal exception = the first entry, after game code ran, into a boot ROM vector FFF00x00
(MSR[IP]=1): Daytona 2's ROM then saves the registers at RAM 0x780000 and loops forever.
16-bit fields wrap; differences are taken modulo 65536.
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
    import re
    words, reports = {}, []
    for line in open(path, errors="replace"):
        m = re.search(r"\bB([0-9A-F]) ([0-9A-F]{8})\b", line)
        if not m:
            continue
        idx = int(m.group(1), 16)
        if idx == 0:
            words = {}
        words[idx] = int(m.group(2), 16)
        if idx == 13 and len(words) == 14:
            reports.append(words)        # BE / BF (newer builds) land in the same dict right after
    prev = None
    print("sample   last_pc   insn/100ms frames(start/end) geo  render ddr_rd/100ms ddr_out ddr_busy last_ddr_rd")
    for w in reports:
        seq = w[5] & 0xFFFFFF
        out = ((w[10] >> 16) - (w[10] & 0xFFFF)) & 0xFFFF
        if prev:
            d = lambda a, b, m=0xFFFF: (a - b) & m
            insn = d(w[4], prev[4], 0xFFFFFFFF)
            fs, fe = d(w[6] & 0xFFFF, prev[6] & 0xFFFF), d(w[7] >> 16, prev[7] >> 16)
            geo, ren = d(w[6] >> 16, prev[6] >> 16), d(w[7] & 0xFFFF, prev[7] & 0xFFFF)
            rd = d(w[9] >> 16, prev[9] >> 16)
            print(f"{seq:6d}  {w[3]:08X} {insn:10d}   {fs:3d}/{fe:3d}        {geo:4d} {ren:5d}   {rd:6d}     {out:5d}   {(w[11] >> 11) & 1}     {w[13]:08X}")
        prev = w
    print(f"{len(reports)} reports")
    VEC = {2: "machine check", 3: "DSI (data access)", 4: "ISI (instruction access)", 5: "external",
           6: "alignment", 7: "program", 8: "FP unavailable", 9: "decrementer", 0xC: "system call",
           0xD: "trace", 0x10: "ITLB miss", 0x11: "DTLB load miss", 0x12: "DTLB store miss",
           0x13: "instruction breakpoint", 0x14: "system management"}
    fatal = [w for w in reports if 14 in w and (w[14] >> 24)]
    if fatal:
        w = fatal[0]
        vec = w[14] >> 24
        print(f"FATAL EXCEPTION from sample {w[5] & 0xFFFFFF}: vector {vec:X}00 = {VEC.get(vec, '?')}")
        print(f"  SRR0 {w[15]:08X}   SRR1[0:15] {w[14] & 0xFFFF:04X}   DSISR[0:7] {(w[14] >> 16) & 0xFF:02X}"
              f"   DAR {fatal[-1][2]:08X} (valid if not the loaded byte count)")
    elif reports and 14 in reports[-1]:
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

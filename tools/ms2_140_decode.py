#!/usr/bin/env python3
"""Decode the 140 MHz MultiSystem 2 diagnostic overlay's row-5 columns 1-3.

Usage: python3 tools/ms2_140_decode.py 140000FE 00023506 14010002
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
    if cal >> 30:
        raise ValueError("calibration word has nonzero top reserved bits")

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
    if (cal >> 25) & 0x1F:
        depth = ((cal >> 25) & 0x03)
        lines.append(f"  Auto 140 training: {'active' if (cal >> 29) & 1 else 'inactive'}")
        lines.append(f"  trained read depth: {('CL+2', 'CL+1', 'CL+3', 'invalid')[depth]}")
        lines.append(f"  training successful: {'yes' if (cal >> 28) & 1 else 'no'}")
        lines.append(f"  training failed: {'yes' if (cal >> 27) & 1 else 'no'}")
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


def main() -> None:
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

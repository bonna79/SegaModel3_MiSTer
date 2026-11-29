"""Fail CI if the 150-MHz stress clock misses multicorner FPGA timing.

The RBF may be generated even with negative slack; the Quartus exit status
alone is not timing sign-off. External SDRAM pin timing remains uncharacterized
and requires a separate board-specific verification.
"""
import argparse
from pathlib import Path
import sys


METRICS = ("setup", "hold", "recovery", "removal", "minimum_pulse_width")


def stress_clock_slacks(report: str) -> dict[str, float | None]:
    marker = "; Multicorner Timing Analysis Summary"
    if marker not in report:
        raise ValueError("Quartus multicorner timing summary missing")
    section = report.split(marker, 1)[1].split("Design-wide TNS", 1)[0]
    rows = []
    for line in section.splitlines():
        if "sweep_pll" not in line or "divclk" not in line:
            continue
        if not line.strip().startswith(";") or not line.rstrip().endswith(";"):
            raise ValueError("Malformed stress PLL timing summary row")
        fields = [field.strip() for field in line.strip().split(";")[1:-1]]
        if len(fields) != 6:
            raise ValueError("Unexpected stress PLL timing summary columns")
        rows.append(fields)
    if len(rows) != 1:
        raise ValueError(f"Expected one stress PLL multicorner row, found {len(rows)}")
    result = {}
    for metric, value in zip(METRICS, rows[0][1:]):
        if value == "N/A":
            result[metric] = None
        else:
            try:
                result[metric] = float(value)
            except ValueError as exc:
                raise ValueError(f"Invalid {metric} slack: {value!r}") from exc
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", help="Quartus .sta.rpt, or - for stdin")
    args = parser.parse_args(argv)
    report = sys.stdin.read() if args.report == "-" else Path(args.report).read_text()
    try:
        slacks = stress_clock_slacks(report)
    except ValueError as exc:
        print(f"MS2 TIMING BLOCKED: {exc}", file=sys.stderr)
        return 1
    print("Stress PLL multicorner FPGA timing (ns): " + ", ".join(
        f"{name}={value:+.3f}" if value is not None else f"{name}=N/A"
        for name, value in slacks.items()
    ))
    failures = [name for name, value in slacks.items()
                if value is not None and value < 0]
    failures += [name for name in ("setup", "hold") if slacks[name] is None]
    if failures:
        print("MS2 TIMING BLOCKED: " + ", ".join(failures)
              + "; compiled RBF is NOT qualified for 150 MHz", file=sys.stderr)
        return 1
    print("MS2 FPGA timing gate PASS; SDRAM external pin timing and board tests remain REQUIRED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

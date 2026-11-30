"""Fail CI if the 150-MHz stress or any other clock misses FPGA timing.

The RBF may be generated even with negative slack; the Quartus exit status
alone is not timing sign-off. External SDRAM pin timing remains uncharacterized
and requires a separate board-specific verification.
"""
import argparse
from pathlib import Path
import sys


METRICS = ("setup", "hold", "recovery", "removal", "minimum_pulse_width")


def _multicorner_rows(report: str) -> list[list[str]]:
    marker = "; Multicorner Timing Analysis Summary"
    if marker not in report:
        raise ValueError("Quartus multicorner timing summary missing")
    section = report.split(marker, 1)[1].split("Design-wide TNS", 1)[0]
    rows = []
    for line in section.splitlines():
        if not line.strip().startswith(";") or not line.rstrip().endswith(";"):
            continue
        fields = [field.strip() for field in line.strip().split(";")[1:-1]]
        if len(fields) == 6:
            rows.append(fields)
    return rows


def _parse_slacks(fields: list[str]) -> dict[str, float | None]:
    result = {}
    for metric, value in zip(METRICS, fields[1:]):
        if value == "N/A":
            result[metric] = None
        else:
            try:
                result[metric] = float(value)
            except ValueError as exc:
                raise ValueError(f"Invalid {metric} slack: {value!r}") from exc
    return result


def stress_clock_slacks(report: str) -> dict[str, float | None]:
    rows = [r for r in _multicorner_rows(report) if "sweep_pll" in r[0] and "divclk" in r[0]]
    if len(rows) != 1:
        raise ValueError(f"Expected one stress PLL multicorner row, found {len(rows)}")
    return _parse_slacks(rows[0])


def design_wide_slacks(report: str) -> dict[str, float | None]:
    rows = [r for r in _multicorner_rows(report) if r[0] == "Worst-case Slack"]
    if len(rows) != 1:
        raise ValueError(f"Expected one design-wide multicorner row, found {len(rows)}")
    return _parse_slacks(rows[0])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", help="Quartus .sta.rpt, or - for stdin")
    args = parser.parse_args(argv)
    report = sys.stdin.read() if args.report == "-" else Path(args.report).read_text()
    try:
        slacks = stress_clock_slacks(report)
        overall = design_wide_slacks(report)
    except ValueError as exc:
        print(f"MS2 TIMING BLOCKED: {exc}", file=sys.stderr)
        return 1
    print("Stress PLL multicorner FPGA timing (ns): " + ", ".join(
        f"{name}={value:+.3f}" if value is not None else f"{name}=N/A"
        for name, value in slacks.items()
    ))
    print("Design-wide multicorner FPGA timing (ns): " + ", ".join(
        f"{name}={value:+.3f}" if value is not None else f"{name}=N/A"
        for name, value in overall.items()
    ))
    failures = [name for name, value in slacks.items()
                if value is not None and value < 0]
    failures += [name for name in ("setup", "hold") if slacks[name] is None]
    failures += ["design_" + name for name, value in overall.items()
                 if value is not None and value < 0]
    failures += ["design_" + name for name in ("setup", "hold")
                 if overall[name] is None]
    if failures:
        print("MS2 TIMING BLOCKED: " + ", ".join(failures)
              + "; compiled RBF is NOT qualified for 150 MHz", file=sys.stderr)
        return 1
    print("MS2 all-clock FPGA timing gate PASS; SDRAM external pin timing and board tests remain REQUIRED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

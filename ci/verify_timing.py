#!/usr/bin/env python3
"""Fail Quartus CI unless every reported timing clock/corner has positive slack.

This is deliberately a hard gate: quartus_sh can return success and emit an RBF
even when TimeQuest reports setup/hold violations. No exceptions or waivers.
"""

import json
import re
import sys
from collections import defaultdict
from pathlib import Path


TYPE = re.compile(
    r"^Type\s*:\s*(Slow|Fast)\s+1100mV\s+(100C|-40C)\s+Model\s+"
    r"(Setup|Hold|Recovery|Removal|Minimum Pulse Width)\s+'([^']+)'$"
)
SLACK = re.compile(r"^Slack\s*:\s*([-+]?\d+(?:\.\d+)?)$")
CORNERS = {(speed, temp) for speed in ("Slow", "Fast") for temp in ("100C", "-40C")}
CHECKS = {"Setup", "Hold", "Recovery", "Removal", "Minimum Pulse Width"}


def check(report: str) -> dict:
    pending = None
    records = []
    invalid = []
    for line_no, raw in enumerate(report.splitlines(), 1):
        line = raw.strip()
        if line.startswith("Type ") or line.startswith("Type:"):
            if pending is not None:
                invalid.append(f"line {line_no}: no Slack value after prior Type")
            match = TYPE.match(line)
            if match is None:
                invalid.append(f"line {line_no}: unrecognized Type: {line}")
                pending = None
            else:
                pending = match.groups()
        elif line.startswith("Slack ") or line.startswith("Slack:"):
            match = SLACK.match(line)
            if pending is None or match is None:
                invalid.append(f"line {line_no}: slack not paired with a recognized Type: {line}")
                pending = None
            else:
                speed, temp, kind, clock = pending
                records.append({"speed": speed, "temperature": temp, "kind": kind,
                                "clock": clock, "slack_ns": float(match.group(1))})
                pending = None
    if pending is not None:
        invalid.append("end of report: no Slack value after last Type")

    seen = {(r["speed"], r["temperature"], r["kind"]) for r in records}
    missing = [f"{s} {t} {k}" for s, t in sorted(CORNERS)
               for k in sorted(CHECKS) if (s, t, k) not in seen]
    violations = [r for r in records if r["slack_ns"] <= 0]
    worst = defaultdict(dict)
    for r in records:
        corner = f"{r['speed']} {r['temperature']}"
        k = r["kind"]
        worst[corner][k] = min(worst[corner].get(k, r["slack_ns"]), r["slack_ns"])
    return {"pass": bool(records) and not (invalid or missing or violations),
            "records": len(records), "worst_ns": dict(worst),
            "violations": sorted(violations, key=lambda r: r["slack_ns"]),
            "missing": missing, "invalid": invalid}


def main() -> int:
    if len(sys.argv) != 3:
        print("usage: verify_timing.py Model3.sta.summary closure.json", file=sys.stderr)
        return 2
    src, dst = map(Path, sys.argv[1:])
    if not src.is_file():
        result = {"pass": False, "error": f"missing TimeQuest summary: {src}"}
    else:
        result = check(src.read_text(errors="replace"))
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    for corner, kinds in result.get("worst_ns", {}).items():
        print(corner + ": " + ", ".join(f"{k} {v:+.3f} ns" for k, v in sorted(kinds.items())))
    for entry in result.get("violations", [])[:25]:
        print(f"TIMING FAIL: {entry['speed']} {entry['temperature']} {entry['kind']} "
              f"{entry['slack_ns']:+.3f} ns at {entry['clock']}")
    for why in result.get("missing", []) + result.get("invalid", []):
        print(f"TIMING REPORT INVALID: {why}")
    print("TIMING CLOSED AT ALL CORNERS" if result["pass"] else "TIMING IS NOT CLOSED")
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())

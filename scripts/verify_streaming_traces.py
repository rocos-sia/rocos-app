#!/usr/bin/env python3
"""Audit completed, normally stopping MuJoCo traces with a separate Ruckig calculation."""

import argparse
import json
import subprocess
import sys
from pathlib import Path


def verify(root, binary):
    rows = []
    for file in sorted(root.rglob("*.bin")):
        if not file.name.startswith(("cycles-", "internal-")) or not file.stat().st_size:
            continue
        case = file.parent
        if not (case / "exit.json").exists() or "protocol" in case.name:
            # Protocol injection tests may have failed/rolled-back starts with no writer.
            continue
        if (case / "protocol.json").exists() or case.name == "M11":
            continue
        jerk = 150 if file.name.startswith("internal-") or file.stem == "cycles-0" else 10000
        scale = 1.0
        if case.name.startswith("M09-"):
            scale = float(case.name.split("-")[1])
        command = [str(binary), str(file), str(jerk), str(scale)]
        result = subprocess.run(command, capture_output=True, text=True, timeout=300)
        row = dict(
            file=str(file.relative_to(root)),
            exit=result.returncode,
            jerk=jerk,
            scale=scale,
            message=(result.stdout + result.stderr).strip(),
        )
        rows.append(row)
        if result.returncode:
            print(row, file=sys.stderr)
    (root / "reference-audit.json").write_text(json.dumps(rows, indent=2))
    print(root, len(rows), "traces,", sum(r["exit"] != 0 for r in rows), "failed")
    return bool(rows) and all(not row["exit"] for row in rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=Path("build/release/bin/streaming_replay"))
    parser.add_argument("roots", type=Path, nargs="+")
    args = parser.parse_args()
    sys.exit(0 if all([verify(root, args.binary) for root in args.roots]) else 1)

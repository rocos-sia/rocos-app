#!/usr/bin/env python3
"""Compare successful left/right submissions in finished normal pair runs, including D16."""

import argparse
import contextlib
import csv
import json
from pathlib import Path

from streaming_soak_metrics import cycles


def compare(sent, left, right, require_final):
    # A normal stop can cancel the last target before either arm takes it.
    # A unilateral submission always deserves separate attention.
    neither = sent - (left | right)
    mismatch = left ^ right
    unknown = (left | right) - sent
    tail_only = neither == {max(sent)}
    return dict(
        sent=len(sent),
        complete=len(left & right & sent),
        left_only=sorted(left - right),
        right_only=sorted(right - left),
        neither=sorted(neither),
        unlogged=sorted(unknown),
        ok=not (mismatch or unknown or (neither and (require_final or not tail_only))),
    )


def audit(root, require_final=False):
    reports = []
    phases = sorted(root.glob("phase-*")) or [root]
    sides = ("left", "right")
    with contextlib.ExitStack() as stack:
        files = {}
        for phase in phases:
            states = json.loads((phase / "status.json").read_text())
            applied = {}
            for side in sides:
                state = states[side]
                if side not in files:
                    path = root / f"cycles-{state['arm']}.bin"
                    files[side] = stack.enter_context(path.open("rb"))
                # D16 concatenates independent then paired sessions in each file.
                _, stamps = cycles(files[side], state)
                applied[side] = set(stamps)
                assert max(stamps, default=0) == state["applied"]
            if all("group_id" not in states[s] for s in sides):
                continue
            group = states["left"]["group_id"]
            assert group and all(states[s]["group_id"] == states[s]["session"] == group for s in sides)
            sent = [set(), set()]
            with (phase / "send.csv").open() as stream:
                for row in csv.reader(stream):
                    arm, session, seq = map(int, row[:3])
                    assert arm in (0, 1) and session == group and seq == len(sent[arm]) + 1
                    sent[arm].add(seq)
            assert sent[0] and sent[0] == sent[1]
            result = compare(sent[0], applied["left"], applied["right"], require_final)
            reports.append(dict(path=str(phase), group=group, **result))
        assert all(not f.read(1) for f in files.values()), "extra unaccounted cycles"
    if not reports:
        raise ValueError(f"{root} has no paired session")
    return reports


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", type=Path, nargs="+", help="D06, D07 or D16 case directories")
    parser.add_argument("--require-final", action="store_true", help="also fail on bilateral tail cancellation")
    args = parser.parse_args()
    if not __debug__:
        parser.error("cycle verification requires assertions")
    ok = True
    for case in args.cases:
        for result in audit(case, args.require_final):
            print(json.dumps(result))
            ok &= result["ok"]
    raise SystemExit(0 if ok else 1)

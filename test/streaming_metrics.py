#!/usr/bin/env python3
"""Recompute controller and two-reader metrics from a streaming_mujoco.py directory."""

import csv
import json
import struct
import sys
from pathlib import Path

import numpy as np

HEADER = struct.Struct(">4sBBH16QBBiBBB")


def trace(path):
    with path.open("rb") as f:
        while data := f.read(HEADER.size):
            (
                magic,
                version,
                kind,
                size,
                instance,
                session,
                _,
                _,
                cycle,
                received,
                planned,
                applied,
                source,
                stamp,
                submitted,
                rejected,
                covered,
                replans,
                plan_ns,
                sampled,
                phase,
                reason,
                error,
                flags,
                dof,
                dq,
            ) = HEADER.unpack(data)
            assert (magic, version, kind, dof) == (b"RCS4", 1, 4, 7) and size == HEADER.size + 56 * (8 + dq)
            q = struct.unpack(">" + str((8 + dq) * 7) + "d", f.read(size - HEADER.size))
            if not dq:
                q = q[:7] + (0.0,) * 7 + q[7:]
            yield (
                cycle,
                stamp,
                received,
                planned,
                applied,
                phase,
                reason,
                flags & 1,
                flags >> 1,
                dof,
                dq,
                source,
                submitted,
                *q[14:35],
                *q[:14],
                *q[35:],
                plan_ns,
                sampled,
                instance,
                session,
            )


def percentile(x):
    return (
        dict(zip(("p50", "p95", "p99", "p999", "max"), np.percentile(x, [50, 95, 99, 99.9, 100]).tolist()))
        if len(x)
        else {}
    )


def report(root):
    status = json.loads((root / "status.json").read_text())
    send = list(csv.reader((root / "send.csv").open()))
    sides = [s for s, v in status.items() if "session" in v]
    result = {}
    matches = []
    normal = True
    for i, side in enumerate(sides):
        st = status[side]
        tx = [x for x in send if int(x[0]) == i]
        assert tx and all(int(x[1]) == st["session"] for x in tx)
        t = np.asarray([int(x[4]) for x in tx])
        start = t[0]
        stop = min(start + 60000000000, t[-1] + 1)
        dt = np.diff(t) / 1e6

        def portion(a, b):
            return float(np.mean((a <= dt) & (dt <= b)))

        window_s = (stop - start) / 1e9
        rows = []
        for row in trace(root / f"cycles-{st['arm']}.bin"):
            assert row[-2:] == (st["instance"], st["session"])
            rows.append(row[:-2])
        a = np.asarray(rows)
        del rows
        assert len(a) == st["cycle"] and np.all(np.diff(a[:, 0]) == 1)
        assert np.isfinite(a).all() and np.all(a[:, 7:9] == 1)
        assert np.all(a[:, 48:55] == a[:, 69:76])
        changes = np.flatnonzero(np.diff(a[:, 4], prepend=0) > 0)
        applied = {int(a[k, 4]): int(a[k, 12]) for k in changes}
        matches.append(applied)
        assert all(int(x[2]) == j + 1 for j, x in enumerate(tx))
        for k in changes:
            sent = tx[int(a[k, 4]) - 1]
            assert int(sent[6]) == a[k, 10] and np.array_equal(
                np.asarray(sent[7:], dtype=float), a[k, 34:48]
            )
        delta = a[:, 13:20] - a[:, 48:55]
        active = (a[:, 1] >= start) & (a[:, 1] < stop)
        new = np.diff(a[:, 3], prepend=0) > 0
        out = dict(
            cycles=len(a),
            duration=window_s,
            sent=len(tx),
            applied=len(applied),
            adoption=len(applied) / len(tx),
            rejected=st["rejected"],
            covered=st["covered"],
            reason=st["reason"],
            trace_drops=st["trace_drops"],
            intervals=[portion(9, 12), portion(48, 52), portion(15, 45), portion(9, 52)],
            interval_outliers_ms=dt[(dt < 9) | (dt > 52)].tolist(),
            submission_ms=percentile((a[changes, 12] - a[changes, 77]) / 1e6),
            new_target_us=percentile(a[new, 76] / 1000),
            sample_us=percentile(a[~new, 76] / 1000),
            planner_over_1ms=int(sum(a[:, 76] > 1000000)),
            ref_to_submit_us=percentile((a[:, 12] - a[:, 1]) / 1000),
            source_delta_us=percentile(np.diff(a[:, 11])),
            period_us=percentile(np.diff(a[:, 1]) / 1000),
            actual_span=np.ptp(a[active, 13:20], axis=0).tolist(),
            target_span=np.ptp(a[active, 34:41], axis=0).tolist(),
            ref_span=np.ptp(a[active, 48:55], axis=0).tolist(),
            tracking_rms=np.sqrt(np.mean(delta[active] ** 2, axis=0)).tolist(),
            tracking_p95=np.percentile(abs(delta[active]), 95, axis=0).tolist(),
            tracking_max=abs(delta[active]).max(axis=0).tolist(),
        )
        shared = []

        def continuous(x):
            return all(np.any((x >= j) & (x < j + 1e9)) for j in range(start, stop - 999999999, 1000000000))

        for label in ("model", "observer"):
            raw = list(csv.reader((root / f"{label}-{side}.csv").open()))
            assert all(int(r[1]) == st["instance"] and int(r[2]) == st["session"] for r in raw)
            b = np.asarray(raw, dtype=float)
            b = b[(b[:, 0] >= start) & (b[:, 0] < stop)]
            idx = b[:, 3].astype(int) - 1
            assert len(b) and np.all(np.diff(idx) > 0)
            assert np.array_equal(b[:, 5:], a[idx, 1:76])
            age = (b[:, 0] - b[:, 5]) / 1e6
            gap = np.diff(b[:, 0]) / 1e6
            shared.append(set(idx))
            out[label] = dict(
                count=len(idx),
                age_ms=percentile(age),
                gap_ms=percentile(gap),
                skipped=int(sum(np.diff(b[:, 4]) - 1)),
                every_second=continuous(b[:, 0]),
            )
            normal &= (
                len(idx) >= 14250
                and np.percentile(age, 99) <= 20
                and gap.max() < 100
                and continuous(b[:, 0])
            )
        out["common"] = len(shared[0] & shared[1]) / min(map(len, shared))
        p = out["intervals"]
        if not (len(sides) > 1 and "group_id" not in st):
            normal &= p[0] >= 0.05 and p[1] >= 0.05 and p[2] >= 0.20 and p[3] >= 0.99
        normal &= (
            continuous(t)
            and continuous(a[changes, 12])
            and out["common"] >= 0.9
            and window_s >= 60
            and out["adoption"] >= 0.99
            and out["actual_span"][5] >= 0.5 * out["target_span"][5] > 0
            and out["ref_span"][5] > 0
            and not st["trace_drops"]
        )
        result[side] = out
    if len(matches) == 2 and "group_id" in status["left"]:
        common = matches[0].keys() & matches[1].keys()
        pairs = [(s, matches[0][s], matches[1][s]) for s in sorted(common)]
        with (root / "pairs.csv").open("w") as f:
            csv.writer(f).writerows(pairs)
        skew = [abs(x - y) / 1e6 for _, x, y in pairs]
        result["pair"] = dict(
            complete=len(pairs), incomplete=len(tx) - len(pairs), skew_ms=percentile(skew),
            left_only=sorted(matches[0].keys() - common), right_only=sorted(matches[1].keys() - common),
        )
        normal &= matches[0].keys() == matches[1].keys()
        normal &= len(pairs) >= 0.99 * len(tx) and np.percentile(skew, 99) <= 2
        if (root / "pair-finish.json").exists():
            normal &= len(pairs) == len(tx)
    result["normal_window_checks"] = bool(normal)
    (root / "metrics.json").write_text(json.dumps(result, indent=2))
    print(
        root.name,
        normal if window_s >= 60 else "short run, 60 s checks skipped",
        [(s, result[s]["sent"], result[s]["applied"], result[s]["observer"]["count"]) for s in sides],
    )


if __name__ == "__main__":
    for path in sys.argv[1:]:
        report(Path(path))

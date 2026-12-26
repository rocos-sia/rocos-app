#!/usr/bin/env python3
"""Analyse an internal profile or reader-pressure case. Run after the fixture exits."""

import argparse
import json
from pathlib import Path

import numpy as np
from streaming_metrics import percentile, trace


def errors(delta):
    return dict(
        rms=np.sqrt(np.mean(delta**2, axis=0)).tolist(),
        p95=np.percentile(abs(delta), 95, axis=0).tolist(),
        peak=abs(delta).max(axis=0).tolist(),
    )


def phase_fit(t, values, omega):
    # Fit sin, cos and DC on the real monotonic sample times, including jitter.
    matrix = np.column_stack((np.sin(omega * t), np.cos(omega * t), np.ones_like(t)))
    u, v, _ = np.linalg.lstsq(matrix, values, rcond=None)[0]
    return u + 1j * v


def compare(t, target, ref, actual, hz):
    omega = 2 * np.pi * hz
    x, y, z = [phase_fit(t, v, omega) for v in (target, ref, actual)]

    def relative(a, b):
        return [
            dict(gain=float(abs(v / u)), lag_ms=float(-1000 * np.angle(v / u) / omega))
            if abs(u) > 1e-7
            else None
            for u, v in zip(a, b)
        ]

    return dict(
        target_to_ref=relative(x, y),
        ref_to_feedback=relative(y, z),
        target_to_feedback=relative(x, z),
        feedback_error=errors(ref - actual),
        planning_error=errors(target - ref),
    )


def analyze(root, kind, file=None):
    if file is None:
        file = root / "internal-2.bin"
    # Drop the two uint64 identifiers before converting the remaining fields.
    a = np.fromiter((r[:-2] for r in trace(file)), dtype=np.dtype((np.float64, 78)))
    assert len(a) > 0 and np.all(np.diff(a[:, 0]) == 1)
    assert np.all(a[:, 7:9] == 1) and np.isfinite(a).all() and a[-1, 5] == 5
    first = np.flatnonzero(a[:, 4])[0]
    t = (a[:, 1] - a[first, 77]) / 1e9
    q, goal, ref, velocity, accel = (a[:, k : k + 7] for k in (13, 34, 48, 55, 62))
    mask = (t >= 0) & (a[:, 5] < 4)
    new = np.diff(a[:, 3], prepend=0) > 0
    out = dict(
        cycles=len(a),
        applied=int(sum(np.diff(a[:, 4], prepend=0) > 0)),
        actual_span=np.ptp(q, axis=0).tolist(),
        velocity_peak=abs(velocity).max(axis=0).tolist(),
        accel_peak=abs(accel).max(axis=0).tolist(),
        jerk_peak=(abs(np.diff(accel, axis=0)).max(axis=0) * 1000).tolist(),
        following=errors((q - ref)[mask]),
        target_to_ref=errors((goal - ref)[mask]),
        new_us=percentile(a[new, 76] / 1000),
        sample_us=percentile(a[~new, 76] / 1000),
        stages=[],
    )
    if kind == "steps":
        # A full 0.5 s interval after 0.5 s of settled reference at each goal.
        for k in range(29):
            at = np.flatnonzero(
                (t >= k * 2) & (t < (k + 1) * 2) & (a[:, 5] == 2) & (a[:, 77] >= a[first, 77] + k * 2e9)
            )
            if not at.size:
                raise ValueError(f"no settled plateau in stage {k}")
            start = t[at[0]]
            section = (t >= start + 0.5) & (t < start + 1) & (t < (k + 1) * 2)
            assert section.sum() > 300 and np.all(a[section, 5] == 2)
            out["stages"].append(dict(stage=k, settled_at=start, following=errors((q - ref)[section])))
    if kind in ("rates", "sweep"):
        begin = 0.0
        for n in range(10):
            hz = 0.25 if kind == "rates" else [0.25, 0.5, 1.0, 1.5, 2.0][n % 5]
            duration = 20 if kind == "rates" else 10 / hz
            section = (t >= begin) & (t < begin + duration)
            assert section.sum() > duration * 500
            stats = compare(t[section], goal[section], ref[section], q[section], hz)
            out["stages"].append(
                dict(
                    hz=hz,
                    start=begin,
                    duration=duration,
                    has_dq=n >= 5,
                    input_hz=[10, 20, 50, 100, 120][n % 5] if kind == "rates" else 100,
                    **stats,
                )
            )
            begin += duration
    if kind == "readers":
        times = json.loads((root / "reader-load.json").read_text())
        for count, (start, c0), (stop, c1) in zip((1, 2, 4), times, times[1:]):
            sel = (a[:, 1] >= start) & (a[:, 1] < stop)
            assert sel.sum() > 500
            out["stages"].append(
                dict(
                    readers=count,
                    app_cpu_percent=(c1 - c0) * 1e11 / (stop - start),
                    new_us=percentile(a[sel & new, 76] / 1000),
                    sample_us=percentile(a[sel & ~new, 76] / 1000),
                    ref_submit_us=percentile((a[sel, 12] - a[sel, 1]) / 1000),
                    plan_over_ms=int(sum(a[sel, 76] > 1000000)),
                )
            )
    if kind == "peak":
        assert (
            min(out["velocity_peak"]) >= 2.4
            and min(out["accel_peak"]) >= 8
            and min(out["jerk_peak"]) >= 120
        )
    (root / (file.stem + "-analysis.json")).write_text(json.dumps(out, indent=2))
    print(root, len(a), out["applied"], "max_error", max(out["following"]["peak"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", type=Path)
    parser.add_argument("kind", choices=["steps", "rates", "sweep", "peak", "readers", "other"])
    args = parser.parse_args()
    if args.kind == "readers":
        for file in sorted(args.case.glob("cycles-*.bin")):
            if file.stat().st_size:
                analyze(args.case, args.kind, file)
    else:
        analyze(args.case, args.kind)

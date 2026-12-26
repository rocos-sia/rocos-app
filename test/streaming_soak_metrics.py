#!/usr/bin/env python3
"""Bounded-memory audit of both long-run sessions, including both readers."""

import argparse
import csv
import json
import re
from array import array
from pathlib import Path

import numpy as np
from streaming_metrics import HEADER, percentile


def observations(path, state, start, stop):
    ages = array("d")
    cycles = set()
    last = sequence = skipped = 0
    gap = 0
    with path.open() as f:
        for line in f:
            arrival, instance, session, cycle, seq, stamp = map(int, line.split(",", 6)[:6])
            if not start <= arrival <= stop:
                continue
            assert instance == state["instance"] and session == state["session"]
            assert seq > sequence and cycle not in cycles and arrival > last and arrival >= stamp
            cycles.add(cycle)
            ages.append((arrival - stamp) / 1e6)
            if last:
                skipped += seq - sequence - 1
                gap = max(gap, arrival - last)
            last, sequence = arrival, seq
    return dict(
        count=len(ages),
        hz=len(ages) * 1e9 / (stop - start),
        age_ms=percentile(ages),
        skipped=skipped,
        max_gap_ms=gap / 1e6,
    ), cycles


def process_stats(path):
    results = {}
    with path.open() as f:
        for row in csv.reader(f):
            stamp, name, rss, threads, fds = row[:5]
            results.setdefault(name, []).append([int(stamp), int(rss), int(threads), int(fds)])
    stats = {}
    for name, data in results.items():
        a = np.asarray(data)
        # Ignore launch transients. Compare the first and last thirty seconds after warmup.
        t = (a[:, 0] - a[0, 0]) / 1e9
        stable = a[(t >= 30) & (t < t[-1] - 2)]
        stats[name] = dict(
            rss_first_kib=float(np.median(a[(t >= 30) & (t < 60), 1])),
            rss_last_kib=float(np.median(a[(t > t[-1] - 32) & (t < t[-1] - 2), 1])),
            peak_kib=int(a[:, 1].max()),
            threads=[int(stable[:, 2].min()), int(stable[:, 2].max())],
            fds=[int(stable[:, 3].min()), int(stable[:, 3].max())],
        )
    return stats


def cycles(f, state):
    applied = {}
    previous, over, longest, count = 0, 0, 0, 0
    intervals = array("d")
    samples = array("d")
    updates = array("d")
    previous_plan = 0
    for k in range(1, state["cycle"] + 1):
        data = f.read(HEADER.size)
        (
            magic,
            version,
            kind,
            size,
            instance,
            session,
            _,
            _,
            tick,
            received,
            planned,
            used,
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
        assert (magic, version, kind, tick, instance, session) == (
            b"RCS4",
            1,
            4,
            k,
            state["instance"],
            state["session"],
        )
        assert size == HEADER.size + 56 * (8 + dq) and flags == 3 and not error and dof == 7
        assert used <= planned <= received and phase != 6
        payload = f.read(size - HEADER.size)
        assert len(payload) == size - HEADER.size and payload[-224:-168] == payload[-56:]
        if previous:
            intervals.append((stamp - previous) / 1000)
        previous = stamp
        if used and used not in applied:
            applied[used] = submitted
        (updates if planned != previous_plan else samples).append(plan_ns / 1000)
        previous_plan = planned
        if plan_ns > 1000000:
            over += 1
            count += 1
            longest = max(longest, count)
        else:
            count = 0
    assert phase == 5 and reason == state["reason"]
    if "active" in state:
        assert not state["active"] and state["state"] == "STOPPED" and state["trace_drops"] == 0
    return dict(
        cycles=k,
        applied=len(applied),
        rejected=rejected,
        covered=covered,
        trace_drops=state.get("trace_drops"),
        reason=state["reason"],
        new_target_us=percentile(updates),
        sample_us=percentile(samples),
        period_us=percentile(intervals),
        planner_over_1ms=over,
        longest_planner_over_1ms=longest,
    ), applied


def audit(root):
    import contextlib

    if (root / "runner.log").is_file():
        assert all(code == 0 for code in json.loads((root / "exit.json").read_text()).values())
        match = re.search(
            r"session (\d+) cycles (\d+) sent (\d+) applied (\d+) reason (\d+)",
            (root / "runner.log").read_text(),
        )
        session, count, sent, last, reason = map(int, match.groups())
        assert reason == 1
        with (root / f"internal-{session}.bin").open("rb") as f:
            out, applied = cycles(f, dict(instance=0, session=session, cycle=count, reason=reason))
            assert not f.read(1) and max(applied) == last
        out.update(sent=sent, adoption=len(applied) / sent)
        (root / "soak.json").write_text(json.dumps(out, indent=2))
        return

    with contextlib.ExitStack() as stack:
        files = {}
        results = []
        for phase in sorted(root.glob("phase-*")):
            states = json.loads((phase / "status.json").read_text())
            send = {}
            with (phase / "send.csv").open() as f:
                for row in csv.reader(f):
                    i, session, seq, sampled, stamp = map(int, row[:5])
                    side = list(states)[i]
                    assert states[side]["session"] == session
                    times = send.setdefault(side, [])
                    assert seq == len(times) + 1
                    times.append(stamp)
            out = {"processes": process_stats(phase / "process.csv")}
            matches = {}
            for side, state in states.items():
                if side not in files:
                    files[side] = stack.enter_context((root / f"cycles-{state['arm']}.bin").open("rb"))
                arm, matches[side] = cycles(files[side], state)
                times = send[side]
                arm.update(
                    sent=len(times),
                    adoption=arm["applied"] / len(times),
                    duration_s=(times[-1] - times[0]) / 1e9,
                    max_send_gap_ms=float(np.diff(times).max() / 1e6),
                )
                common = []
                for role in ["model", "observer"]:
                    arm[role], ids = observations(phase / f"{role}-{side}.csv", state, times[0], times[-1])
                    common.append(ids)
                arm["common"] = len(common[0] & common[1]) / min(map(len, common))
                out[side] = arm
            if "left" in states and "group_id" in states["left"]:
                both = matches["left"].keys() & matches["right"].keys()
                skew = [abs(matches["left"][k] - matches["right"][k]) / 1e6 for k in both]
                out["pair"] = dict(
                    complete=len(both), incomplete=len(send["left"]) - len(both), skew_ms=percentile(skew),
                    left_only=sorted(matches["left"].keys() - both),
                    right_only=sorted(matches["right"].keys() - both),
                )
                assert matches["left"].keys() == matches["right"].keys()
                if (root / "pair-finish.json").exists():
                    assert len(both) == len(send["left"]) == len(send["right"])
            results.append(out)
            print(phase, "analysed", flush=True)
        assert len(results) == 2 and all(not f.read(1) for f in files.values())
        assert all(x["state"] == "IDLE" for x in json.loads((root / "idle.json").read_text()).values())
        assert all(code == 0 for code in json.loads((root / "exit.json").read_text()).values())
        (root / "soak.json").write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    audit(parser.parse_args().root)

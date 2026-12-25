#!/usr/bin/env python3
"""Opt-in simulation only. Run each fixture with a fresh HOME, port and bus ID."""

import argparse
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def launch(root, simulator, binaries, clients, seed, cases, runner_build=None):
    root = root.resolve()
    root.mkdir(parents=True, exist_ok=False)
    simulator = simulator.resolve()
    binaries = binaries.resolve()
    clients = clients.resolve()
    internal = (runner_build.resolve() / "bin") if runner_build else binaries
    files = [
        simulator,
        binaries / "rocosAppMain",
        binaries.parent / "lib/librobot.so",
    ]
    if any("--internal" not in command for _, _, command in cases):
        files.extend(clients / f"librocos_streaming_{x}" for x in ("model", "observer"))
    if any("--internal" in command for _, _, command in cases):
        files.extend([internal / "streaming_mujoco_runner", internal.parent / "lib/librobot.so"])
    if any("stale" in command for _, _, command in cases):
        files.append(clients / "librocos_streaming_stale_probe")
    manifest = {
        "seed": seed,
        "files": {str(p): sha(p) for p in files},
        "base": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "dirty": bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT)),
    }
    (root / "manifest.json").write_text(json.dumps(manifest, indent=2))
    results = []
    for name, seconds, command in cases:
        print(f"Running {name} ({seconds}s command window)", flush=True)
        case = root / name
        cmd = [
            sys.executable,
            ROOT / "test/streaming_mujoco.py",
            "--sim-bin",
            simulator,
            "--bin",
            internal if "--internal" in command else binaries,
            "--clients",
            clients,
            "--seconds",
            str(seconds),
            "--seed",
            str(seed),
            "--output",
            case,
            *command,
        ]
        start = time.monotonic()
        with (root / (name + ".log")).open("w") as f:
            rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT).returncode
            if not rc and "--internal" not in command and "--fault" not in command:
                rc = subprocess.run(
                    [sys.executable, ROOT / "test/streaming_metrics.py", case],
                    stdout=f,
                    stderr=subprocess.STDOUT,
                ).returncode
                if (
                    not rc
                    and seconds >= 61
                    and not json.loads((case / "metrics.json").read_text())["normal_window_checks"]
                ):
                    rc = 1
            if not rc and "soak" in command:
                rc = subprocess.run(
                    [sys.executable, ROOT / "test/streaming_soak_metrics.py", case],
                    stdout=f,
                    stderr=subprocess.STDOUT,
                ).returncode
            if not rc and ("--internal" in command or "readers" in command):
                profile = command[command.index("--internal") + 1] if "--internal" in command else "readers"
                if profile not in ("soak", "loss"):
                    mode = profile if profile in ("steps", "rates", "sweep", "peak", "readers") else "other"
                    rc = subprocess.run(
                        [sys.executable, ROOT / "test/streaming_analysis.py", case, mode],
                        stdout=f,
                        stderr=subprocess.STDOUT,
                    ).returncode
        results.append(
            dict(
                name=name,
                exit=rc,
                elapsed_s=round(time.monotonic() - start, 2),
                command=list(map(str, cmd)),
            )
        )
        (root / "cases.json").write_text(json.dumps(results, indent=2))
        (root / "summary.md").write_text(
            "# Simulation results\n\n| Case | Exit | Elapsed s |\n|---|---|---|\n"
            + "".join(f"| {r['name']} | {r['exit']} | {r['elapsed_s']} |\n" for r in results)
        )
    return int(any(r["exit"] for r in results))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim-bin", type=Path, required=True)
    parser.add_argument("--app-build", type=Path, default=ROOT / "build/release")
    parser.add_argument("--runner-build", type=Path, default=ROOT / "build/release")
    parser.add_argument("--clients", type=Path, default=ROOT / "build/external")
    parser.add_argument("--suite", choices=["internal", "external", "acceptance", "smoke"], required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cases", nargs="+", help="Run only these case names from the selected suite")
    args = parser.parse_args()
    cases = []
    if args.suite in ("internal", "acceptance"):
        for name, profile, seconds in [
            ("M01", "initial", 5),
            ("M02", "steps", 59),
            ("M03", "rates", 201),
            ("M04", "jitter", 120),
            ("M05", "reverse", 10),
            ("M06", "terminal", 3),
            ("M07", "gap", 2),
            ("M07-threshold", "boundaries", 2),
            ("M08", "lifecycle", 2),
            ("M11", "loss", 8),
            ("M12", "sweep", 164),
            ("M13", "peak", 28),
            ("M14a", "replay", 2),
            ("M14b", "replay", 2),
        ]:
            cases.append((name, seconds, ["--internal", profile]))
        for scale in (0.25, 0.5, 0.8, 1):
            cases.append((f"M09-{scale}", 10, ["--internal", "reverse", "--scale", str(scale)]))
        if args.suite == "acceptance":
            cases.append(("M10", 1800, ["--internal", "soak"]))
    if args.suite in ("external", "acceptance"):
        for name, mode in [("E01", "q"), ("E02", "dq"), ("E03", "mixed")]:
            cases.append((name, 61, ["--mode", mode]))
        cases.extend(
            [
                ("E05", 3, ["--fault", "pause"]),
                ("E06", 3, ["--fault", "crash"]),
                ("E04", 10, ["--fault", "readers"]),
                ("E09", 4, ["--fault", "stale"]),
                ("E10", 5, ["--fault", "restart"]),
                ("E11", 61, ["--fault", "readers"]),
                ("protocol", 4, ["--fault", "protocol"]),
            ]
        )
        if args.suite == "acceptance":
            cases.append(("E12", 1800, ["--fault", "soak"]))
    if args.suite == "smoke":
        cases.append(("smoke", 5, ["--mode", "mixed"]))
    if args.cases:
        unknown = set(args.cases) - {case[0] for case in cases}
        if unknown:
            parser.error(f"unknown cases: {sorted(unknown)}")
        cases = [case for case in cases if case[0] in args.cases]
    sys.exit(
        launch(
            args.output,
            args.sim_bin,
            args.app_build / "bin",
            args.clients,
            args.seed,
            cases,
            runner_build=args.runner_build,
        )
    )

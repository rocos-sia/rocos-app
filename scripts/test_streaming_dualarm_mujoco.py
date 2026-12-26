#!/usr/bin/env python3
"""Shared-world acceptance with an installed dual application and v4 controller."""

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


def launch(root, simulator, binaries, clients, seed, cases, model):
    root = root.resolve()
    root.mkdir(parents=True, exist_ok=False)
    simulator = simulator.resolve()
    binaries = binaries.resolve()
    clients = clients.resolve()
    binary = binaries / "rocosDualArmMain"
    deps = subprocess.check_output(["ldd", binary], text=True)
    library = next(
        Path(line.split()[2]).resolve()
        for line in deps.splitlines()
        if line.strip().startswith("librobot.so.4 => ")
    )
    files = [simulator, binary, library]
    files.extend(clients / f"librocos_streaming_{x}" for x in ("model", "observer"))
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
            binaries,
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
        if model:
            cmd += ["--model-root", model.resolve()]
        start = time.monotonic()
        with (root / (name + ".log")).open("w") as f:
            rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT).returncode
            if not rc:
                actual = json.loads((case / "loaded-controller.json").read_text())["path"]
                assert Path(actual) == library, (actual, library)
            if not rc and "--fault" not in command:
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
            if not rc and "readers" in command:
                rc = subprocess.run(
                    [sys.executable, ROOT / "test/streaming_analysis.py", case, "readers"],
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
    parser.add_argument("--app-prefix", type=Path, required=True)
    parser.add_argument("--sim-bin", type=Path, required=True)
    parser.add_argument("--model-root", type=Path, required=True)
    parser.add_argument("--profiles", default="legacy,shoulder-v1")
    parser.add_argument("--suite", choices=["acceptance", "external", "smoke"], required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cases", nargs="+", help="Run only these case names from the selected suite")
    args = parser.parse_args()
    cases = []
    for profile in args.profiles.split(","):
        if profile not in ("legacy", "shoulder-v1"):
            parser.error("expected legacy or shoulder-v1")
        opts = ["--shoulder"] if profile == "shoulder-v1" else []
        runs = [
            ("D03", "left", "q", 5),
            ("D04", "right", "dq", 5),
            ("D05", "both", "mixed", 61),
            ("D06", "pair", "q", 61),
            ("D07", "pair", "mixed", 61),
        ]
        if args.suite == "smoke":
            runs = [("smoke", "pair", "mixed", 5)]
        for name, arm, mode, seconds in runs:
            cases.append((profile + "-" + name, seconds, ["--arm", arm, "--mode", mode, *opts]))
            if name in ("D03", "D04"):
                cases.append(
                    (
                        profile + "-" + name + "-hold",
                        seconds,
                        ["--arm", arm, "--mode", mode, "--hold-peer", *opts],
                    )
                )
        if args.suite != "smoke":
            for fault in ["protocol", "pause", "crash", "stale", "restart", "readers", "reject-final"]:
                cases.append(
                    (
                        profile + "-" + fault,
                        61 if fault == "readers" else 5,
                        ["--arm", "pair", "--fault", fault, *opts],
                    )
                )
        if args.suite == "acceptance" and profile == "legacy":
            cases.append(("D16", 1800, ["--arm", "pair", "--fault", "soak"]))
    if args.cases:
        unknown = set(args.cases) - {case[0] for case in cases}
        if unknown:
            parser.error(f"unknown cases: {sorted(unknown)}")
        cases = [case for case in cases if case[0] in args.cases]
    sys.exit(
        launch(
            args.output,
            args.sim_bin,
            args.app_prefix / "bin",
            args.app_prefix / "bin",
            args.seed,
            cases,
            args.model_root,
        )
    )

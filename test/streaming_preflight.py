#!/usr/bin/env python3
"""Offline rejection checks. No master, App listener, robot or controller is started."""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path


def check(args):
    binary = args.prefix.resolve() / "bin" / ("rocosDualArmMain")
    out = args.output.resolve() / ("dual")
    fixture = Path(__file__).with_name("streaming_mujoco.py")
    env = dict(os.environ, HOME=str(out))
    subprocess.run(
        [
            sys.executable,
            fixture,
            "--arm",
            "pair",
            "--check",
            "--output",
            out,
            "--bin",
            binary.parent,
            "--model-root",
            args.model_root,
        ],
        env=env,
        check=True,
        timeout=30,
    )
    cfg = "--config=" + str(out / "app.json")
    results = {}

    def invalid(name, command):
        r = subprocess.run(command, cwd=out, env=env, timeout=10, text=True, capture_output=True)
        lines = (r.stdout + r.stderr).splitlines()
        (out / (name + ".log")).write_text("\n".join(lines))
        assert r.returncode > 0 and lines, (name, lines)
        results[name] = dict(exit=r.returncode, message=lines[-1])

    def mutate(name, changes):
        originals = {}
        try:
            for relative, keys, value in changes:
                file = out / relative
                originals.setdefault(file, file.read_bytes())
                data = json.loads(file.read_text())
                node = data
                for key in keys[:-1]:
                    node = node[key]
                node[keys[-1]] = value
                file.write_text(json.dumps(data))
            invalid(name, [binary, cfg, "--check_config"])
        finally:
            for path, contents in originals.items():
                path.write_bytes(contents)

    side = "right"
    user = side + "/user.json"
    master = side + "/master.json"
    for field, value in [
        ("state_hz", 1001),
        ("command_port", 1),
        ("max_readers", 1),
        ("following_error", [0.08] * 6),
        ("start_velocity", 0),
        ("jerk_scale", 1.01),
        ("bind_address", "0.0.0.0"),
    ]:
        mutate(field, [(user, ["robot", "streaming", field], value)])
    eni = Path(__file__).resolve().parents[1] / "config/robots/talon/eni7.xml"
    mutate(
        "non-simulated",
        [
            (user, ["robot", "master_type"], "ecm"),
            (master, ["master", "cpuidx"], 0),
            (master, ["master", "eni"], str(eni)),
        ],
    )
    assert "requires MuJoCo" in results["non-simulated"]["message"], results["non-simulated"]
    mutate("inconsistent-id", [(master, ["master", "id"], 1)])
    left = json.loads((out / "left/master.json").read_text())["master"]["id"]
    mutate("duplicate-id", [(master, ["master", "id"], left), (user, ["robot", "ecat_id"], left)])
    mutate("period", [(master, ["master", "cycle"], 2000)])
    mutate(
        "same-port",
        [
            (side + "/user.json", ["robot", "streaming", "command_port"], 34567)
            for side in ("left", "right")
        ],
    )
    mutate("missing-workcell", [("app.json", ["workcell", "urdf"], "missing.urdf")])
    mutate(
        "wrong-side",
        [
            (
                "right/app.json",
                ["robot_config"],
                json.loads((out / "left/app.json").read_text())["robot_config"],
            )
        ],
    )
    (out / "results.json").write_text(json.dumps(results, indent=2))
    print(out, len(results), "invalid configurations rejected")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, required=True)
    parser.add_argument("--model-root", type=Path, required=True)
    parser.add_argument("--runner", type=Path, default=Path("build/release/bin/streaming_mujoco_runner"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not __debug__:
        parser.error("requires safety assertions")
    check(args)

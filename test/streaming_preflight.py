#!/usr/bin/env python3
"""Offline configuration and rejection checks. No master, App listener, robot or controller is started."""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path


def check(args):
    binary = args.prefix.resolve() / "bin" / ("rocosAppMain")
    out = args.output.resolve() / ("single")
    fixture = Path(__file__).with_name("streaming_mujoco.py")
    env = dict(os.environ, HOME=str(out))
    subprocess.run(
        [
            sys.executable,
            fixture,
            "--arm",
            "single",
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

    def run_case(name, command, *, valid=False):
        r = subprocess.run(command, cwd=out, env=env, timeout=10, text=True, capture_output=True)
        lines = (r.stdout + r.stderr).splitlines()
        (out / (name + ".log")).write_text("\n".join(lines))
        assert lines and (r.returncode == 0 if valid else r.returncode > 0), (name, lines)
        results[name] = dict(exit=r.returncode, message=lines[0] if valid else lines[-1])

    def mutate(name, changes, *, valid=False):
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
            run_case(name, [binary, cfg, "--check_config"], valid=valid)
        finally:
            for path, contents in originals.items():
                path.write_bytes(contents)

    side = "single"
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
    # Only parse configuration. Never open a bus or start a hardware controller.
    ecm = [
        (user, ["robot", "master_type"], "ecm"),
        (master, ["master", "cpuidx"], 0),
        (master, ["master", "eni"], str(eni)),
    ]
    mutate("ecm-streaming", ecm, valid=True)
    mutate("ecm-invalid-following", ecm + [(user, ["robot", "streaming", "following_error"], [0.0] * 7)])
    assert "invalid following_error" in results["ecm-invalid-following"]["message"]
    # The HTTP listener is configurable independently of loopback-only Streaming UDP.
    mutate("ecm-http-wildcard", ecm + [("app.json", ["http_host"], "0.0.0.0")], valid=True)
    mutate("ecm-http-address", ecm + [("app.json", ["http_host"], "192.0.2.10")], valid=True)
    run_case("http-cli-override", [binary, cfg, "--http_host=192.0.2.10", "--check_config"], valid=True)
    mutate("ecm-udp-nonlocal", ecm + [(user, ["robot", "streaming", "bind_address"], "192.0.2.10")])
    assert "bind_address" in results["ecm-udp-nonlocal"]["message"]
    mutate("inconsistent-id", [(master, ["master", "id"], 1)])
    bus = json.loads((out / master).read_text())["master"]["id"]
    runner = args.runner.resolve()
    for name, b in [("wrong-id", bus + 1), ("no-simulator", bus)]:
        run_case(name, [runner, out / "app.json", str(b), str(os.getpid()), "initial", "1", "42"])
    path = out / master
    data = json.loads(path.read_text())
    data["master"]["cycle"] = 2000
    path.write_text(json.dumps(data))
    run_case("wrong-period", [runner, out / "app.json", str(bus), str(os.getpid()), "initial", "1", "42"])
    (out / "results.json").write_text(json.dumps(results, indent=2))
    accepted = sum(case["exit"] == 0 for case in results.values())
    print(out, accepted, "valid configurations accepted,", len(results) - accepted, "invalid cases rejected")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, required=True)
    parser.add_argument("--model-root", type=Path, default=Path("config/robots/talon"))
    parser.add_argument("--runner", type=Path, default=Path("build/release/bin/streaming_mujoco_runner"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not __debug__:
        parser.error("requires safety assertions")
    check(args)

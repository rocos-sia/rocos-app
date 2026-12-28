#!/usr/bin/env python3
"""Owned loopback simulation only. No existing App, master or device is used."""

import argparse
import json
import os
import secrets
import socket
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def write(path, data):
    path.write_text(json.dumps(data, indent=2))
    return str(path)


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_ready(process, check, seconds=10):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if process.poll() is not None:
            raise RuntimeError(f"process {process.pid} exited {process.returncode}")
        try:
            if check():
                return
        except urllib.error.URLError:
            pass
        time.sleep(0.025)
    raise TimeoutError(f"process {process.pid} not ready")


def run(args):
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    sim_root = args.mujoco.resolve()
    model = (args.model_root or sim_root / "config/dualarm").resolve()
    binary = args.bin.resolve() / ("rocosDualArmMain")
    sim = (args.sim_bin or sim_root / "build/headless/bin/rocos_mujoco_sim").resolve()
    clients = args.clients.resolve()
    sides = ["left", "right"]
    active = sides if args.arm in ("pair", "both") else [args.arm]
    suffix = "_shoulder" if args.shoulder else ""
    base = 100000000 + secrets.randbelow(800000000)
    buses = list(range(base, base + len(sides)))
    for bus in buses:
        if list(Path("/dev/shm").glob(f"*_{bus}*")):
            raise RuntimeError("master id in use")
    port, diag = free_port(), free_port()
    while diag == port:
        diag = free_port()
    common = dict(
        schema_version=1,
        http_host="127.0.0.1",
        http_port=port,
        http_control_ttl_seconds=3,
        diagnostics=dict(host="127.0.0.1", port=diag),
        logging=dict(directory=str(out / "logs")),
    )
    stream = dict(
        enabled=True,
        bind_address="127.0.0.1",
        first_command_timeout_ms=1000,
        command_timeout_ms=250,
        state_hz=250,
        max_readers=4,
        command_port=0,
        start_error=0.035,
        start_velocity=0.03,
        following_error=[0.08] * 7,
        velocity_scale=args.scale,
        acceleration_scale=args.scale,
        jerk_scale=args.scale,
    )
    scene = model / f"mjcf/scene{suffix}.xml"
    simulation = dict(
        model=str(scene),
        cycle_time_us=1000,
        visualize=False,
        duration_sec=int(args.seconds) + (26 if args.fault == "protocol" else 15),
    )
    simulation["masters"] = []
    common["workcell"] = dict(urdf=str(model / f"urdf/dualarm{suffix}.urdf"), asset_root=str(model))
    common["arms"] = {}
    for side, bus in zip(sides, buses):
        folder = out / side
        folder.mkdir()
        name = f"dualarm_{side}" + ("_shoulder_v1" if suffix else "")
        robot = model / (f"app/robot_{side}{suffix}.yaml")
        hw = model / (f"hardware_{side}.yaml")
        device = dict(
            schema_version=1, id="stream_" + side, expected_robot=dict(name=name, package_version="1.0.0")
        )
        override = dict(
            master_type="mujoco",
            ecat_id=bus,
            streaming=stream,
            master_config=write(folder / "master.json", {"master": dict(id=bus, cycle=1000, state="op")}),
        )
        child = dict(
            schema_version=1,
            robot_config=str(robot),
            device_config=write(folder / "device.json", device),
            tool_library=str(folder / "tools"),
            scripts=str(ROOT / "config/scripts"),
            web_root=str(ROOT / "web"),
            user_config=write(folder / "user.json", {"robot": override}),
        )
        master = dict(ecat_id=bus, hardware_config=str(hw))
        simulation["masters"].append(master)
        common["arms"][side] = dict(config=write(folder / "app.json", child))
    cfg = write(out / "app.json", common)
    simcfg = write(out / "simulator.json", simulation)
    env = dict(os.environ, HOME=str(out), ROCOS_STREAM_TRACE_DIR=str(out))
    procs = {}

    def start(name, cmd):
        with (out / (name + ".log")).open("w") as f:
            p = subprocess.Popen(list(map(str, cmd)), cwd=out, env=env, stdout=f, stderr=subprocess.STDOUT)
        procs[name] = p
        write(out / "processes.json", {k: dict(pid=v.pid, argv=v.args) for k, v in procs.items()})
        return p

    def call(side, action, body=None, headers=None):
        prefix = "/api/arms/" + side + "/" if side else "/api/"
        r = urllib.request.Request(
            f"http://127.0.0.1:{port}{prefix}{action}",
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json", **(headers or {})},
        )
        with OPENER.open(r, timeout=4) as response:
            result = json.load(response)
        if not result["success"]:
            raise RuntimeError(action + " " + result["message"])
        return result.get("data")

    def switch(side, action):
        identity = "fixture-" + side
        auth = call(side, "control/acquire", dict(client_id=identity, client_name="simulation"))
        h = {"X-Rocos-Control-Token": auth["token"], "X-Rocos-Client-Id": identity}
        try:
            call(side, "robot/" + action, {}, h)
        finally:
            call(side, "control/release", {}, h)

    with (out / "config.log").open("w") as f:
        subprocess.run(
            [binary, "--config=" + cfg, "--check_config"],
            env=env,
            cwd=out,
            check=True,
            timeout=20,
            stdout=f,
            stderr=subprocess.STDOUT,
        )
    if args.check:
        return
    try:
        launched = time.monotonic()
        simulator = start("simulator", [sim, "--config", simcfg])
        wait_ready(simulator, lambda: all(Path(f"/dev/shm/ecm_v2_{b}").exists() for b in buses))
        assert Path(f"/proc/{simulator.pid}/exe").resolve() == sim
        maps = Path(f"/proc/{simulator.pid}/maps").read_text().splitlines()
        for bus in buses:
            assert any(line.endswith(f"/dev/shm/ecm_v2_{bus}") for line in maps)

        def launch_app(verify_restart=None):
            app = start("app", [binary, "--config=" + cfg])
            wait_ready(app, lambda: call(sides[0], "robot/streaming/status"))
            # Ensure this listener belongs to our child before issuing any control request.
            with socket.create_connection(("127.0.0.1", port)):
                table = Path("/proc/net/tcp").read_text().splitlines()[1:]
                inodes = {
                    row.split()[9]
                    for row in table
                    if row.split()[1] == f"0100007F:{port:04X}" and row.split()[3] == "0A"
                }
                assert any(
                    os.readlink(fd) in {f"socket:[{i}]" for i in inodes}
                    for fd in Path(f"/proc/{app.pid}/fd").iterdir()
                    if fd.exists()
                )
            assert simulator.poll() is None
            assert Path(f"/proc/{app.pid}/exe").resolve() == binary
            for i, s in enumerate(sides):
                assert call(s, "robot/streaming/status")["master_id"] == buses[i]
                names = [j["name"] for j in call(s, "robot/state")["joint_states"]]
                assert names == [f"{s.title()}_Joint{n}" for n in range(1, 8)]
            assert Path(f"/proc/{app.pid}/exe").resolve() == binary
            app_maps = Path(f"/proc/{app.pid}/maps").read_text().splitlines()
            libraries = {Path(line.split()[-1]).resolve() for line in app_maps if "/librobot.so" in line}
            assert len(libraries) == 1, libraries
            write(out / "loaded-controller.json", {"path": str(next(iter(libraries)))})
            for bus in buses:
                assert any(line.endswith(f"/dev/shm/ecm_v2_{bus}") for line in app_maps)
            if verify_restart:
                verify_restart(out)
            discovery = call("", "arms")
            assert discovery["pair_api_prefix"] == "/api/arms/pair"
            assert discovery["capabilities"]["pair_state"] and discovery["capabilities"]["streaming"]["paired"]
            assert discovery["capabilities"]["streaming"]["hardware"] is False
            assert discovery["controller_version"].startswith("4.")
            combined = call("pair", "robot/state")
            info = call("pair", "robot/info")
            assert combined["instance_id"] == info["instance_id"] == discovery["instance_id"]
            for s in sides:
                assert combined[s]["robot_state"] == "IDLE"
                assert [j["name"] for j in combined[s]["joint_states"]] == [
                    j["name"] for j in info[s]["joint_infos"]
                ]
                assert info[s]["controller"]["app_version"].startswith("4.")
            inactive = call("pair", "robot/streaming/status")
            assert not inactive["same_group"] and not inactive["stopped"]
            assert not inactive["last_pair_applied"] and inactive["session"] == 0
            before = {s: call(s, "robot/state")["timestamp"] for s in sides}
            time.sleep(2)
            for s in sides:
                assert call(s, "robot/state")["timestamp"] > before[s]
                assert call(s, "robot/streaming/status")["state"] == "IDLE"
            assert simulator.poll() is None
            for s in sides if args.hold_peer else active:
                state = call(s, "robot/streaming/status")
                assert state["state"] == "IDLE" and not state["active"]
                switch(s, "enable")
            time.sleep(0.55)
            return app

        app = launch_app()
        if args.fault == "restart":
            from streaming_readers import prepare_restart

            verify = prepare_restart(call, sides, switch)
            app.terminate()
            assert app.wait(timeout=8) == 0
            previous = out / "before-restart"
            previous.mkdir()
            for file in [out / "app.log", out / "processes.json", *out.glob("cycles-*.bin")]:
                file.rename(previous / file.name)
            app = launch_app(verify)
        if args.fault == "protocol":
            from streaming_protocol import check_protocol

            assert active == sides
            check_protocol(out, sides, call)
            app.terminate()
            assert app.wait(timeout=8) == 0
            return
        phases = (["both", "pair"]) if args.fault == "soak" else [args.arm]
        if args.fault == "crash":
            phases = [args.arm, args.arm]
        stationary = {s: [] for s in set(sides) - set(active)}

        def check_stationary():
            for side, values in stationary.items():
                state = call(side, "robot/state")
                assert state["robot_state"] == ("STOPPED" if args.hold_peer else "IDLE")
                assert bool(state["is_enabled"]) == args.hold_peer
                q = [j["position"] for j in state["joint_states"]]
                if values:
                    assert max(abs(a - b) for a, b in zip(q, values[0][1])) <= 0.001
                values.append((time.monotonic_ns(), q))

        check_stationary()
        for phase, arm in enumerate(phases):
            duration = args.seconds / len(phases)
            final = phase == len(phases) - 1

            def subscribe():
                child = start(
                    "observer", [clients / "librocos_streaming_observer", port, arm, duration + 7]
                )
                wait_ready(child, lambda: "subscribed" in (out / "observer.log").read_text())
                return child

            if args.fault != "readers":
                observer = subscribe()
            fault = "normal" if args.fault == "crash" and final else args.fault
            if fault == "stale":
                model_client = start("model", [clients / "librocos_streaming_stale_probe", port, arm])
            else:
                model_client = start(
                    "model",
                    [
                        clients / "librocos_streaming_model",
                        port,
                        arm,
                        duration,
                        args.mode,
                        args.seed,
                        fault,
                    ],
                )
            deadline = time.monotonic() + duration + 8
            if args.fault == "readers":
                from streaming_readers import pressure

                assert duration >= 7

                def cpu_point():
                    stat = Path(f"/proc/{app.pid}/stat").read_text().rsplit(")", 1)[1].split()
                    return [
                        time.monotonic_ns(),
                        (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK"),
                    ]

                time.sleep(0.6)
                window = (duration - 4) / 3
                samples = [cpu_point()]
                time.sleep(window)
                assert all(call(side, "robot/streaming/status")["readers"] == 1 for side in active)
                samples.append(cpu_point())
                observer = subscribe()
                time.sleep(window)
                samples.append(cpu_point())
                pressure(call, active, out, window)
                samples.append(cpu_point())
                write(out / "reader-load.json", samples)
                (out / "observer.stop").touch()
                assert observer.wait(timeout=3) == 0
                for side in active:
                    (out / f"observer-{side}.csv").rename(out / f"first-observer-{side}.csv")
                (out / "observer.stop").unlink()
                (out / "observer.log").rename(out / "first-observer.log")
                time.sleep(0.6)
                observer = start("observer", [clients / "librocos_streaming_observer", port, arm, 6])
                wait_ready(observer, lambda: "subscribed" in (out / "observer.log").read_text())
                for side in active:
                    assert call(side, "robot/streaming/status")["active"]
            with (out / "process.csv").open("w") as samples:
                while model_client.poll() is None:
                    assert time.monotonic() < deadline and app.poll() is None and simulator.poll() is None
                    check_stationary()
                    for name, p in procs.items():
                        try:
                            fields = dict(
                                row.split(":", 1)
                                for row in Path(f"/proc/{p.pid}/status").read_text().splitlines()
                            )
                            print(
                                time.monotonic_ns(),
                                name,
                                fields["VmRSS"].split()[0],
                                int(fields["Threads"]),
                                len(list(Path(f"/proc/{p.pid}/fd").iterdir())),
                                sep=",",
                                file=samples,
                            )
                        except (KeyError, OSError):
                            pass
                    try:
                        model_client.wait(timeout=0.5)
                    except subprocess.TimeoutExpired:
                        pass
            rc = model_client.returncode
            if fault == "crash":
                time.sleep(3.25)
            time.sleep(0.15)
            status = {s: call(s, "robot/streaming/status") for s in sides}
            write(out / "status.json", status)
            if args.fault == "crash" and final:
                old = json.loads((out / "phase-0/status.json").read_text())
                assert all(old[s]["session"] != status[s]["session"] for s in active)
            if rc:
                raise RuntimeError((out / "model.log").read_text()[-500:])
            if fault == "reject-final":
                assert arm == "pair"
                pair = call("pair", "robot/streaming/status")
                assert pair["stopped"] and all(pair[s]["rejected"] for s in sides)
                assert "final_applied=0 stopped=1 normal_stop_confirmed=0" in (out / "model.log").read_text()
            if arm == "pair" and fault in ("normal", "soak", "readers"):
                pair = call("pair", "robot/streaming/status")
                with (out / "send.csv").open() as sent:
                    last = 0
                    for row in sent:
                        last = int(row.split(",", 3)[2])
                    assert last
                assert pair["same_group"] and pair["stopped"] and pair["last_pair_applied"]
                assert pair["normal_stop_confirmed"]
                assert pair["session"] == status["left"]["session"] == status["right"]["session"]
                assert pair["complete_seq"] == pair["pair_seq"] == last
                assert all(pair[s]["applied"] == last and pair[s]["error"] == 0 for s in sides)
                write(out / "pair-finish.json", pair)
            for s in active:
                st = status[s]
                assert (
                    st["state"] == "STOPPED"
                    and not st["active"]
                    and st["applied"]
                    and st["trace_drops"] == 0
                ), st
                assert st["reason"] == (3 if fault in ("pause", "crash") else 1) or (
                    arm == "pair" and st["reason"] == 5
                ), st
                if final:
                    switch(s, "disable")
            for s in set(sides) - set(active):
                assert (
                    status[s]["state"] == ("STOPPED" if args.hold_peer else "IDLE")
                    and not status[s]["active"]
                )
                assert "session" not in status[s]
                if args.hold_peer:
                    switch(s, "disable")
                write(out / "stationary.json", stationary)
            (out / "observer.stop").touch()
            assert observer.wait(timeout=4) == 0
            if args.fault == "stale":
                assert "stale age_ns=" in (out / "model.log").read_text()
                for side in active:
                    rows = (out / f"observer-{side}.csv").read_text().splitlines()
                    assert len(rows) > 200 and int(rows[-1].split(",")[9]) == 5
            if args.fault == "readers":
                for side in active:
                    first = (out / f"first-observer-{side}.csv").read_text().splitlines()
                    last = (out / f"observer-{side}.csv").read_text().splitlines()
                    assert len(last) > 100 and len(first) > 100
                    assert first[-1].split(",")[1:3] == last[0].split(",")[1:3]
                    assert int(first[-1].split(",")[3]) + 200 < int(last[0].split(",")[3])
            if len(phases) > 1:
                archive = out / f"phase-{phase}"
                archive.mkdir()
                for filename in [
                    "status.json",
                    "model.log",
                    "observer.log",
                    "process.csv",
                    "send.csv",
                    "observer.stop",
                    "processes.json",
                ] + [f"{name}-{side}.csv" for name in ("observer", "model") for side in active]:
                    (out / filename).rename(archive / filename)
                if not final:
                    time.sleep(0.5)
        idle = {s: call(s, "robot/streaming/status") for s in sides}
        write(out / "idle.json", idle)
        assert all(x["state"] == "IDLE" for x in idle.values())
        app.terminate()
        assert app.wait(timeout=8) == 0
    finally:
        for name in ("model", "observer", "runner", "app", "simulator"):
            if name not in procs:
                continue
            p = procs[name]
            if p.poll() is None and name != "simulator":
                p.terminate()
            try:
                p.wait(
                    timeout=(
                        max(6, simulation["duration_sec"] * 1.5 + 12 - (time.monotonic() - launched))
                        if name == "simulator"
                        else 8
                    )
                )
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        write(out / "exit.json", {k: v.returncode for k, v in procs.items()})
        if "simulator" in procs and procs["simulator"].returncode != 0:
            raise RuntimeError("simulator failed")
        assert not any(Path(f"/dev/shm/ecm_v2_{b}").exists() for b in buses)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    if not __debug__:
        raise RuntimeError("Do not disable fixture safety assertions")
    parser.add_argument("--mujoco", type=Path, default=ROOT.parent / "rocos-mujoco-v3")
    parser.add_argument("--sim-bin", type=Path)
    parser.add_argument("--model-root", type=Path)
    parser.add_argument("--scale", type=float, default=1)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--bin", type=Path, default=ROOT / "build/release/bin")
    parser.add_argument("--clients", type=Path, default=ROOT / "build/client")
    parser.add_argument("--arm", choices=["left", "right", "both", "pair"], required=True)
    parser.add_argument("--mode", choices=["q", "dq", "mixed"], default="mixed")
    parser.add_argument(
        "--fault",
        choices=["normal", "pause", "crash", "protocol", "readers", "stale", "restart", "soak", "reject-final"],
        default="normal",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--seconds", type=float, default=61)
    parser.add_argument("--hold-peer", action="store_true")
    parser.add_argument("--shoulder", action="store_true")
    parser.add_argument("--check", action="store_true")
    run(parser.parse_args())

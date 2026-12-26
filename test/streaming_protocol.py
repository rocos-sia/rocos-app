"""Negative-path tests for a private running simulation started by streaming_mujoco.py."""

import concurrent.futures
import contextlib
import json
import socket
import struct
import time


def check_protocol(out, sides, call):
    checks = []
    route = "pair"
    credentials = {}
    identity = "v4-fixture"
    path = "robot/streaming/"

    def acquire(side):
        data = call(side, "control/acquire", dict(client_id=identity, client_name="fixture"))
        credentials[side] = {"X-Rocos-Control-Token": data["token"], "X-Rocos-Client-Id": identity}

    def write(side, action, body, headers=None):
        if headers is None:
            if side == "pair":
                headers = dict(credentials["left"])
                headers["X-Rocos-Right-Token"] = credentials["right"]["X-Rocos-Control-Token"]
            else:
                headers = credentials[side]
        return call(side, action, body, headers)

    def rejected(side, action, body, headers=None):
        try:
            write(side, action, body, headers)
        except RuntimeError as error:
            assert str(error).startswith(action)
            return
        raise AssertionError("unexpected acceptance " + action)

    def state(side):
        data = call(side, path + "status")
        assert {"token", "key", "writer"}.isdisjoint(data)
        assert data["state"] != "ERROR_STATE"
        return data

    def wait(side, test, timeout=2):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            current = state(side)
            if test(current):
                return current
            time.sleep(0.005)
        raise AssertionError((side, current))

    def stopped(side):
        return wait(side, lambda s: s["state"] == "STOPPED" and not s["active"])

    def packet(info, seq, q, sample=None, broken=False):
        t = struct.pack(">QQQQ", *info["key"], seq, sample or time.monotonic_ns())
        block = struct.pack(">BB7d", 7, 0, *q)
        t += block
        if info["paired"]:
            t += struct.pack(">BB7d", 7, 0, *([float("nan")] * 7 if broken else q))
        return (
            struct.pack(
                ">4sBBHQQ",
                b"RCS4",
                1,
                2 if info["paired"] else 1,
                len(t) + 24,
                info["instance"],
                info["session"],
            )
            + t
        )

    with contextlib.ExitStack() as stack:

        def udp():
            s = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            s.bind(("127.0.0.1", 0))
            return s

        sock, wrong = udp(), udp()
        endpoint = {"port": sock.getsockname()[1]}

        def send(info, data, source=sock):
            source.sendto(data, ("127.0.0.1", info["port"]))

        def release(side):
            write(side, "control/release", {})
            del credentials[side]

        try:
            for side in sides:
                acquire(side)
            rejected(route, path + "start", endpoint, {})
            for side in sides:
                rejected(
                    side,
                    "control/acquire",
                    dict(client_id="competing-reader", client_name="unprivileged"),
                    {},
                )
            checks.append("second writer denied without taking the original lease")
            independent = write("left", path + "start", endpoint)
            rejected(route, path + "stop", {"session": independent["session"]})
            assert state("left")["active"] and not call(route, path + "status")["same_group"]
            write("left", path + "stop", {"session": independent["session"]})
            stopped("left")
            checks.append("pair stop cannot cancel an independent left session")
            rejected("left", path + "start", endpoint, credentials["right"])
            rejected("pair", path + "start", endpoint, credentials["left"])
            # Keep the right side in RCI. Left must be rolled back without a target.
            write("right", "robot/rci/enable", {})
            rejected(route, path + "start", endpoint)
            stopped("left")
            assert state("right")["state"] == "RCI"
            left = write("left", path + "start", endpoint)
            rejected("left", "robot/rci/enable", {})
            write("left", path + "stop", {"session": left["session"]})
            stopped("left")
            write("right", "robot/rci/disable", {})
            stopped("right")
            write("left", "robot/rci/enable", {})
            rejected(route, path + "start", endpoint)
            assert state("left")["state"] == "RCI" and not state("right")["active"]
            write("left", "robot/rci/disable", {})
            stopped("left")
            checks.append("cross-arm credentials, either arm busy, rollback, RCI exclusion")
            info = write(route, path + "start", dict(endpoint, request_id="probe"))
            rejected(sides[0], "robot/rci/enable", {})
            repeat = write(route, path + "start", dict(endpoint, request_id="probe"))
            assert info == repeat and info["version"] == 1 and info["limits"]["dof"] == 7
            rejected(route, path + "start", endpoint)
            rejected(route, path + "stop", {"session": info["session"]}, {})
            for side in sides:
                wait(side, lambda x: x["active"] and x["cycle"] > 0)
            q = state(sides[0])["q_ref"]
            whole = call(route, path + "status")
            assert whole["same_group"] and whole["sample_delta_ns"] >= 0
            assert all(whole[s]["group_id"] == info["session"] for s in sides)
            frame = packet(info, 1, q)
            send(info, frame, wrong)
            for index in (0, 4, 8, 16, 24, 56, 57):
                broken = bytearray(frame)
                broken[index] ^= 0x80
                send(info, broken)
            partial = bytearray(frame[:-58])
            struct.pack_into(">H", partial, 6, len(partial))
            send(info, partial)
            checks.append("bad magic, version, instance, session, key, dimension or flags rejected")
            send(info, frame[:-1])
            send(info, frame + b"0")
            send(info, packet(info, 1, q, time.monotonic_ns() - 500000000))
            send(info, packet(info, 1, q, time.monotonic_ns() + 500000000))
            send(info, packet(info, 1, [float("nan")] * 7))
            send(info, packet(info, 1, [100] * 7))
            send(info, packet(info, 1, q, broken=True))
            time.sleep(0.04)
            assert all(state(s)["received"] == 0 for s in sides)
            checks.append("wrong port, malformed frame, stale/future time, NaN, limits and missing side")
            frame = packet(info, 1, q)
            send(info, frame)
            for s in sides:
                wait(s, lambda x: x["applied"] == 1)
            current = call(route, path + "status")
            assert current["session"] == info["session"] and current["same_group"]
            assert current["complete_seq"] == current["pair_seq"] == 1
            assert current["last_pair_applied"] and not current["stopped"]
            sample = struct.unpack_from(">Q", frame, 48)[0]
            for _ in range(15):
                send(info, frame)
                send(info, packet(info, 2, q, sample - 1))
                time.sleep(0.02)
            ended = [stopped(s) for s in sides]
            assert all(x["reason"] in (3, 5) and x["applied"] == 1 for x in ended)
            assert ended[0]["rejected"] >= 6
            expired = call(route, path + "status")
            assert expired["stopped"] and not expired["normal_stop_confirmed"]
            checks.append("timeout terminated both arms without normal stop confirmation")
            clean = write(route, path + "start", endpoint)
            send(clean, packet(clean, 1, q))
            for s in sides:
                wait(s, lambda x: x["applied"] == 1)
            response = write(route, path + "stop", {"session": clean["session"]})
            assert response["session"] == clean["session"] and response["last_pair_applied"]
            for s in sides:
                stopped(s)
            result = call(route, path + "status")
            assert result["normal_stop_confirmed"] and result["session"] == clean["session"]
            assert result["complete_seq"] == result["pair_seq"] == 1
            checks.append("explicit pair stop and terminal status confirmed")
            fresh = write(route, path + "start", endpoint)
            assert fresh["session"] != info["session"]
            send(fresh, frame)
            rejected(route, path + "stop", {"session": info["session"]})
            time.sleep(0.04)
            assert all(state(s)["received"] == 0 for s in sides)
            release(sides[-1])
            assert all(stopped(s)["reason"] in (4, 5) for s in sides)
            checks.append("new session isolation, release and linked stop")
            acquire(sides[-1])
            for failed, healthy in [("left", "right"), ("right", "left")]:
                for action in ("expire", "stop", "disable"):
                    for s in sides:
                        write(s, "control/heartbeat", {})
                    a = write(failed, path + "start", endpoint)
                    b = write(healthy, path + "start", endpoint)
                    send(a, packet(a, 1, q))
                    send(b, packet(b, 1, q))
                    wait(failed, lambda x: x["applied"] == 1)

                    # The other arm's disable may block its HTTP state query for hundreds
                    # of milliseconds. Never couple that query to the healthy writer.
                    def keep_sending():
                        for k in range(2, 92):
                            send(b, packet(b, k, q))
                            time.sleep(0.02)

                    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
                        sending = pool.submit(keep_sending)
                        if action == "stop":
                            write(failed, path + "stop", {"session": a["session"]})
                        elif action == "disable":
                            write(failed, "robot/disable", {})
                        wait(failed, lambda x: not x["active"])
                        observed = time.monotonic()
                        sending.result(timeout=3)
                        assert time.monotonic() - observed > 1
                    if action == "disable":
                        wait(failed, lambda x: x["state"] == "IDLE")
                    else:
                        assert stopped(failed)["reason"] == (3 if action == "expire" else 1)
                    assert state(healthy)["applied"] >= 89 and state(healthy)["active"], state(healthy)
                    write(healthy, path + "stop", {"session": b["session"]})
                    stopped(healthy)
                    if action == "disable":
                        write(failed, "robot/enable", {})
                        stopped(failed)
                    checks.append(f"{failed} {action}, {healthy} continued >1s")
            # Keep sending fresh goals and reading status, but do not renew either control lease.
            for s in sides:
                write(s, "control/heartbeat", {})
            info = write(route, path + "start", endpoint)
            start = time.monotonic()
            for seq in range(1, 190):
                send(info, packet(info, seq, q))
                time.sleep(0.02)
                if not state(sides[0])["active"]:
                    break
            expired = [stopped(s) for s in sides]
            assert 2.8 < time.monotonic() - start < 3.85
            assert all(s["applied"] > 100 and s["reason"] in (4, 5) for s in expired)
            assert any(s["reason"] == 4 for s in expired)
            rejected(route, path + "start", endpoint)
            checks.append("lease expired despite fresh UDP and status GET, old credentials rejected")
            for s in sides:
                acquire(s)
            info = write(route, path + "start", endpoint)
            for k in range(1, 6):
                pose = q.copy()
                pose[5] += 0.008
                send(info, packet(info, k, pose))
                time.sleep(0.015)
            assert all(state(s)["applied"] == 5 for s in sides)
            write(sides[0], "robot/disable", {})
            wait(sides[0], lambda x: x["state"] == "IDLE")
            assert stopped(sides[1])["reason"] == 5
            write(sides[1], "robot/disable", {})
            wait(sides[1], lambda x: x["state"] == "IDLE")
            checks.append("disable during tracking, no automatic restart")
            (out / "protocol.json").write_text(json.dumps(checks, indent=2))
        finally:
            for s in list(credentials):
                with contextlib.suppress(Exception):
                    release(s)

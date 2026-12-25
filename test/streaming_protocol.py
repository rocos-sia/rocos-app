"""Negative-path tests for a private running simulation started by streaming_mujoco.py."""

import contextlib
import json
import socket
import struct
import time


def check_protocol(out, sides, call):
    checks = []
    route = sides[0]
    credentials = {}
    identity = "v4-fixture"
    path = "robot/streaming/"

    def acquire(side):
        data = call(side, "control/acquire", dict(client_id=identity, client_name="fixture"))
        credentials[side] = {"X-Rocos-Control-Token": data["token"], "X-Rocos-Client-Id": identity}

    def write(side, action, body, headers=None):
        if headers is None:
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
        assert not info["paired"]
        return (
            struct.pack(
                ">4sBBHQQ",
                b"RCS4",
                1,
                1,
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
            write(route, "robot/rci/enable", {})
            rejected(route, path + "start", endpoint)
            write(route, "robot/rci/disable", {})
            stopped(route)
            checks.append("RCI active excludes Streaming, normal close releases ownership")
            info = write(route, path + "start", dict(endpoint, request_id="probe"))
            rejected(sides[0], "robot/rci/enable", {})
            repeat = write(route, path + "start", dict(endpoint, request_id="probe"))
            assert info == repeat and info["version"] == 1 and info["limits"]["dof"] == 7
            rejected(route, path + "start", endpoint)
            rejected(route, path + "stop", {"session": info["session"]}, {})
            for side in sides:
                wait(side, lambda x: x["active"] and x["cycle"] > 0)
            q = state(sides[0])["q_ref"]
            frame = packet(info, 1, q)
            send(info, frame, wrong)
            for index in (0, 4, 8, 16, 24, 56, 57):
                broken = bytearray(frame)
                broken[index] ^= 0x80
                send(info, broken)
            checks.append("bad magic, version, instance, session, key, dimension or flags rejected")
            send(info, frame[:-1])
            send(info, frame + b"0")
            send(info, packet(info, 1, q, time.monotonic_ns() - 500000000))
            send(info, packet(info, 1, q, time.monotonic_ns() + 500000000))
            send(info, packet(info, 1, [float("nan")] * 7))
            send(info, packet(info, 1, [100] * 7))
            time.sleep(0.04)
            assert all(state(s)["received"] == 0 for s in sides)
            checks.append("wrong port, malformed frame, stale/future time, NaN and limits")
            frame = packet(info, 1, q)
            send(info, frame)
            for s in sides:
                wait(s, lambda x: x["applied"] == 1)
            sample = struct.unpack_from(">Q", frame, 48)[0]
            for _ in range(15):
                send(info, frame)
                send(info, packet(info, 2, q, sample - 1))
                time.sleep(0.02)
            ended = [stopped(s) for s in sides]
            assert all(x["reason"] in (3, 5) and x["applied"] == 1 for x in ended)
            assert ended[0]["rejected"] >= 6
            checks.append("replay did not renew command timeout")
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
            checks.append("disable during tracking, no automatic restart")
            (out / "protocol.json").write_text(json.dumps(checks, indent=2))
        finally:
            for s in list(credentials):
                with contextlib.suppress(Exception):
                    release(s)

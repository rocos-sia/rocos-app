"""Read-only probes for the loopback fixture. They never obtain a control token."""

import json
import socket
import struct
import time


class Subscription:
    def __init__(self, call, side):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("127.0.0.1", 0))
            self.info = call(side, "robot/streaming/subscribe", {"port": self.sock.getsockname()[1]})
            assert "key" not in self.info and "token" not in self.info
            self.sock.connect(("127.0.0.1", self.info["port"]))
            self.sock.settimeout(0.5)
            self.confirm()
        except BaseException:
            self.sock.close()
            raise

    def confirm(self, kind=3):
        self.sock.send(
            struct.pack(">4sBBHQQ", b"RCS4", 1, kind, 24, self.info["instance"], self.info["reader"])
        )

    def latest(self):
        packet = self.sock.recv(1200)
        self.sock.setblocking(False)
        try:
            while True:
                packet = self.sock.recv(1200)
        except BlockingIOError:
            pass
        finally:
            self.sock.settimeout(0.5)
        magic, version, kind, size, instance, session, reader, seq, cycle = struct.unpack_from(
            ">4sBBH5Q", packet
        )
        assert (magic, version, kind, size) == (b"RCS4", 1, 4, len(packet))
        assert instance == self.info["instance"] and reader == self.info["reader"]
        return dict(instance=instance, session=session, cycle=cycle, seq=seq)

    def close(self):
        try:
            self.confirm(5)
        finally:
            self.sock.close()


def pressure(call, sides, out, seconds):
    """Two normal readers are already running. Add a 1 Hz and a non-draining subscriber."""
    status = "robot/streaming/status"
    readers = {}
    results = {}
    try:
        for s in sides:
            state = call(s, status)
            assert state["active"] and state["readers"] == 2
            readers[s] = []
            for _ in range(2):
                readers[s].append(Subscription(call, s))
            try:
                extra = Subscription(call, s)
            except RuntimeError as e:
                assert "subscribe" in str(e)
            else:
                extra.close()
                raise AssertionError("reader limit bypassed")
            results[s] = dict(
                initial=readers[s][0].latest(),
                queries=0,
                applied=state["applied"],
                over_limit_rejected=True,
                samples=[],
            )
        end = time.monotonic() + seconds
        read_at = time.monotonic() + 1
        refresh = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            for s in sides:
                state = call(s, status)
                assert state["readers"] == 4 and state["active"] and state["reason"] == 0
                results[s]["queries"] += 1
                if now >= refresh:
                    for r in readers[s]:
                        r.confirm()
                if now >= read_at:
                    # A slow reader can lose kernel-buffered UDP frames. Fetch a fresh one after draining.
                    r = readers[s][0]
                    r.latest()
                    sample = r.latest()
                    assert sample["session"] == results[s]["initial"]["session"]
                    assert sample["cycle"] >= state["cycle"] - 30
                    results[s]["samples"].append(sample)
            if now >= refresh:
                refresh = now + 0.5
            if now >= read_at:
                read_at = now + 1
            time.sleep(0.01)
        for s in sides:
            assert results[s]["samples"] and call(s, status)["applied"] > results[s]["applied"]
    finally:
        for group in readers.values():
            for r in group:
                r.close()
    (out / "pressure.json").write_text(json.dumps(results, indent=2))


def prepare_restart(call, sides, switch):
    """Hold an old command socket and reader open across a controlled App restart."""
    side = sides[0]
    observer = Subscription(call, side)
    writer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    writer.bind(("127.0.0.1", 0))
    identity = "restart-test"
    auth = call(side, "control/acquire", dict(client_id=identity, client_name="fixture"))
    headers = {"X-Rocos-Control-Token": auth["token"], "X-Rocos-Client-Id": identity}
    path = "robot/streaming/"
    info = call(side, path + "start", {"port": writer.getsockname()[1]}, headers)
    first = observer.latest()
    assert first["session"] == info["session"]
    q = call(side, path + "status")["q_ref"]

    def frame(seq):
        body = struct.pack(">4QBB7d", *info["key"], seq, time.monotonic_ns(), 7, 0, *q)
        return (
            struct.pack(">4sBBHQQ", b"RCS4", 1, 1, len(body) + 24, info["instance"], info["session"]) + body
        )

    writer.sendto(frame(1), ("127.0.0.1", info["port"]))
    time.sleep(0.05)
    assert call(side, path + "status")["applied"] == 1
    call(side, path + "stop", {"session": info["session"]}, headers)
    time.sleep(0.15)
    assert call(side, path + "status")["state"] == "STOPPED"
    call(side, "control/release", {}, headers)
    for s in sides:
        switch(s, "disable")
    for _ in range(100):
        if all(call(s, path + "status")["state"] == "IDLE" for s in sides):
            break
        time.sleep(0.02)
    else:
        raise AssertionError("unable to return to idle")

    def verify(out):
        current = call(side, path + "status")
        assert current["instance"] != first["instance"]
        assert current["state"] == "IDLE" and not current["active"]
        # The old identifier is now invalid, even with the same source socket and a fresh timestamp.
        observer.sock.close()
        new = Subscription(call, side)
        try:
            assert new.info["instance"] == current["instance"]
            writer.sendto(frame(2), ("127.0.0.1", new.info["port"]))
            try:
                call(side, path + "start", {"port": writer.getsockname()[1]}, headers)
            except RuntimeError:
                pass
            else:
                raise AssertionError("old control token survived restart")
            time.sleep(0.1)
            after = call(side, path + "status")
            assert after["state"] == "IDLE" and not after["active"] and "session" not in after
            (out / "restart.json").write_text(json.dumps(dict(before=first, after=after), indent=2))
        finally:
            new.close()
            writer.close()

    return verify

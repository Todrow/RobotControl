"""End-to-end TCP tests against the real server with its explicit room simulator.

python tests/test_server.py build-verified/robot.exe
No motors, serial ports, display, camera or external network are used.
"""
import argparse
import contextlib
import math
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import threading
import time


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def connect(port):
    deadline = time.monotonic() + 10
    while True:
        try:
            s = socket.create_connection(("127.0.0.1", port), timeout=1)
            s.settimeout(2)
            return s
        except OSError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(.05)


def exact(s, size):
    data = bytearray()
    while len(data) < size:
        part = s.recv(size-len(data))
        if not part:
            raise RuntimeError("server closed a frame")
        data.extend(part)
    return data


def read_map(s):
    kind, size = struct.unpack("<HI", exact(s, 6))
    assert kind == 1 and 66 <= size <= 2200000
    payload = exact(s, size)
    x, y, theta, score, resolution, cells, runs, mode, goal, gx, gy, path = struct.unpack_from("<fffffHIBBffH", payload)
    assert all(map(math.isfinite, (x, y, theta, score)))
    assert size == 66 + runs * 3 + path * 8
    assert resolution > 0 and 0 < cells <= 2048
    decoded = sum(struct.unpack_from("<BH", payload, 66+i*3)[1] for i in range(runs))
    assert decoded == cells*cells
    return x, y, theta, score, mode, struct.unpack_from("<7f", payload, 38)


class Commands:
    def __init__(self, port, wanted=(0, 0.)):
        self.socket = connect(port)
        self.wanted = wanted
        self.running = True
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def run(self):
        try:
            while self.running:
                direction, speed = self.wanted
                self.socket.sendall(struct.pack("<B3xfff", direction, speed, 0., 0.))
                time.sleep(.02)
        except OSError:
            pass

    def silence(self):
        self.running = False
        self.thread.join()

    def close(self):
        self.silence()
        self.socket.close()


def until_map(s, predicate, seconds=15):
    deadline = time.monotonic()+seconds
    latest = None
    while time.monotonic() < deadline:
        latest = read_map(s)
        if predicate(latest):
            return latest
    raise AssertionError("map condition timed out: %r" % (latest,))


def main(executable):
    with tempfile.TemporaryDirectory(prefix="robot-e2e-") as temp:
        root = Path(temp)
        cp, tp, mp = free_port(), free_port(), free_port()
        with (root/"server.txt").open("wb") as output:
            process = subprocess.Popen([str(Path(executable).resolve()), "--lidar-source", "sim",
                "--simulate-light", "--video-source", "none", "--command-port", str(cp),
                "--telemetry-port", str(tp), "--map-port", str(mp), "--log-dir", str(root/"logs")],
                stdout=output, stderr=subprocess.STDOUT,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            command = None
            try:
                command = Commands(cp)
                with contextlib.closing(connect(mp)) as maps:
                    first = until_map(maps, lambda m: m[3] > .5 and m[5][3] > 0)
                    maps.sendall(struct.pack("<HIH", 7, 2, 200))
                    until_map(maps, lambda m: math.isclose(m[5][3], 2 * first[5][3], rel_tol=.001))
                    maps.sendall(struct.pack("<HIH", 7, 2, 100))
                    # A read-only/STOP-only session is not a driving session.
                    # Losing it must never initiate autonomous return motion.
                    command.close()
                    command = None
                    for _ in range(3):
                        assert read_map(maps)[4] == 0
                    command = Commands(cp)
                    command.wanted = (1, .5)
                    travelled = until_map(maps, lambda m: m[0] > .20)
                    command.wanted = (0, 0.)
                    print("Manual commands move the mapped robot: x=%.3f" % travelled[0])
                    # The link test button stops sending commands without closing TCP.
                    command.silence()
                    until_map(maps, lambda m: m[4] == 3)
                    returned = until_map(maps, lambda m: m[4] == 0 and m[0] < .12, 20)
                    command.close()
                    print("Lost command link returns along recorded route: x=%.3f" % returned[0])
                    command = Commands(cp)
                    until_map(maps, lambda m: m[4] == 0)
                    maps.sendall(struct.pack("<HI", 5, 0))
                    for _ in range(3):
                        read_map(maps)
                    # A map request can span multiple TCP polls. Use a custom distance.
                    request = struct.pack("<HIH", 6, 2, 60)
                    maps.sendall(request[:3])
                    time.sleep(.10)
                    maps.sendall(request[3:])
                    until_map(maps, lambda m: m[4] == 1)
                    farthest = returned[0]
                    deadline = time.monotonic()+60
                    while time.monotonic() < deadline:
                        m = read_map(maps)
                        farthest = max(farthest, m[0])
                        if m[4] == 0:
                            break
                    else:
                        raise AssertionError("inspection failed to return: %r" % (m,))
                    assert .51 < farthest-returned[0] < .76, (farthest, returned)
                    assert math.hypot(m[0]-returned[0], m[1]-returned[1]) < .15, m
                    print("Inspection drives out, measures, turns and returns: max x=%.3f, end=(%.3f, %.3f)" % (farthest, m[0], m[1]))
                    # Drive, interrupt a return, then explicitly disconnect after driving again.
                    command.wanted = (1, .5)
                    until_map(maps, lambda m: math.hypot(m[0]-returned[0], m[1]-returned[1]) > .45)
                    command.close()
                    until_map(maps, lambda m: m[4] == 3)
                    command = Commands(cp, (1, .5))  # key held across reconnect
                    stopped = until_map(maps, lambda m: m[4] == 0)
                    for _ in range(3):
                        stable = read_map(maps)
                        assert stable[4] == 0 and math.dist(stopped[:2], stable[:2]) < .10
                    command.wanted = (0, 0.)
                    read_map(maps)
                    command.wanted = (2, .5)
                    until_map(maps, lambda m: math.dist(m[:2], stopped[:2]) > .20)
                    command.silence()
                    command.socket.sendall(struct.pack("<B3xfff", 255, 0., 0., 0.))
                    assert exact(command.socket, 1) == bytes([255])
                    command.close()
                    command = None
                    stopped = read_map(maps)
                    for _ in range(4):
                        stable = read_map(maps)
                        assert stable[4] == 0 and math.dist(stopped[:2], stable[:2]) < .10
                    # NaN goal must be rejected before float-to-grid conversion.
                    maps.sendall(struct.pack("<HIff", 3, 8, float("nan"), 0.))
                    try:
                        for _ in range(5):
                            read_map(maps)
                    except (OSError, RuntimeError):
                        pass
                    else:
                        raise AssertionError("NaN goal connection was not closed")
                    assert process.poll() is None, "malformed goal crashed the server"
                time.sleep(.3)
                data = b"".join(p.read_bytes() for p in (root/"logs").glob("*.log"))
                assert b"sample mode=" in data and b"sonar_mm=-1" in data, data[-1000:]
                assert b"measurement id=1 " in data and b"measurement id=2 " in data, data[-1000:]
                startup_log = (root/"server.txt").read_text(encoding="utf-8", errors="replace").split("[cmd] FORWARD", 1)[0]
                assert "requesting recorded-route return" not in startup_log, startup_log
                print("Persistent black-box samples and stationary measurement recorded")
            except Exception:
                output.flush()
                print((root/"server.txt").read_text(encoding="utf-8", errors="replace"))
                raise
            finally:
                if command:
                    command.close()
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot")
    main(parser.parse_args().robot)

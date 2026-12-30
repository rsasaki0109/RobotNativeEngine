"""Run your own estimator or navigation against RNE's browser simulators.

The page (web/lidar_sim or web/vio_sim) connects here over a WebSocket, sends
each scan or image with its IMU samples, and waits for the pose. It never sends the ground truth.
The protocol is in web/bridge/README.md. Python 3.9 or later; no dependencies
(numpy only for the `*_array()` helpers).

    import rne_bridge

    class MyEstimator:
        def __init__(self, start):      # one per run; start: the "start" message
            ...
        def frame(self, frame):         # a Frame: every scan or image, in order
            return [x, y, z, qx, qy, qz, qw]   # or None: no pose yet

    rne_bridge.serve(MyEstimator, name="my estimator")

In web/robot_sim the same class drives the robot: its frame() gets the scan, the
odometry, the map and the goal, and returns (speed, turn rate). With
`tasks = ("pick", "place", "fetch")` it gets those jobs instead, with the hand
camera and the joints, and moves the arm.

In web/legged_sim it is a gait or a navigation. A gait walks the robot: its frame() gets the joints, the IMU, the feet's
forces and the heights of the ground around them, and returns a dict with the motors' commands. `rate_hz = 250` asks for that
many frames a second. With `tasks = ("goto",)` it navigates: its frame() gets the LiDAR's points, the
odometry and the goal every 0.1 s, and returns (forward, left, turn rate) for the built-in gait. With
`tasks = ("goto", "fetch")` it also gets the hand camera and the arm, and fetches things.

Run as a script it answers every frame with the identity: a check of the connection.
"""

import argparse
import base64
import hashlib
import json
import socketserver
import struct
import sys
import traceback
from urllib.parse import urlsplit

PROTOCOL = "rne-estimator"
VERSION = 1
MAGIC = b"RNEF"
HEADER = struct.Struct("<4sHHIIqII")  # magic, version, kind, seq, width, stamp, IMU, points or pixels
IMU = struct.Struct("<q6d")
POINT_STEP = 26
KIND_LIDAR_IMU = 1
KIND_CAMERA_IMU = 2
KIND_ROBOT = 3
ROBOT_KEYS = {"command", "drive_to", "arm", "hand", "gripper", "status", "reason", "note", "path", "pose",
              "pitch", "closing", "grip_force_n", "q", "dq", "kp", "kd", "tau", "velocity"}
MAX_MESSAGE = 64 * 1024 * 1024
# Any web page can try to connect to a local port, so only these pages may.
PAGES_ORIGIN = "https://rsasaki0109.github.io"
LOCAL_HOSTS = ("localhost", "127.0.0.1", "::1")


class Frame:
    """One scan (`kind` 1) or grey image (`kind` 2) and the IMU samples since the last, or what a
    robot knows just after a scan (`kind` 3: `info` and `array()`)."""

    def __init__(self, data):
        if len(data) < HEADER.size:
            raise ValueError("short frame")
        magic, version, self.kind, self.seq, self.width, self.stamp_ns, n_imu, count = HEADER.unpack_from(data)
        if magic != MAGIC or version != VERSION or self.kind not in (KIND_LIDAR_IMU, KIND_CAMERA_IMU, KIND_ROBOT):
            raise ValueError(f"unknown frame: {magic!r} version {version} kind {self.kind}")
        points_at = HEADER.size + n_imu * IMU.size
        image = self.kind == KIND_CAMERA_IMU
        if len(data) != points_at + count * (POINT_STEP if self.kind == KIND_LIDAR_IMU else 1) or (image and count % (self.width or count + 1)):
            raise ValueError(f"frame of {len(data)} bytes does not match its header")
        self._data = data
        self._points_at = points_at
        self.imu_count = n_imu
        self.point_count = count if self.kind == KIND_LIDAR_IMU else 0
        self.height = count // self.width if image else 0
        # Kind 3: the JSON part, a dict, and where each of its arrays starts.
        self.info, self._arrays = {}, {}
        if self.kind == KIND_ROBOT:
            self.info = json.loads(data[points_at:points_at + self.width])
            at = points_at + self.width
            for a in self.info.get("arrays", ()):
                self._arrays[a["name"]] = (a["dtype"], a["shape"], at)
                n = int(a["dtype"][2:])
                for size in a["shape"]:
                    n *= size
                at += n
            if at != len(data):
                raise ValueError("the arrays do not fill the frame")

    @property
    def imu(self):
        """[(stamp_ns, ax, ay, az, gx, gy, gz)], acceleration in the start message's unit
        (g in lidar_sim, m/s^2 in vio_sim), angular velocity in rad/s."""
        return list(IMU.iter_unpack(memoryview(self._data)[HEADER.size:self._points_at]))

    @property
    def end_ns(self):
        """The last IMU sample's stamp: the end of a scan; just past an image's stamp."""
        return IMU.unpack_from(self._data, self._points_at - IMU.size)[0]

    @property
    def points(self):
        """The raw 26-byte point records (livox_ros_driver2's PointCloud2 layout)."""
        return memoryview(self._data)[self._points_at:self._points_at + self.point_count * POINT_STEP]

    @property
    def image(self):
        """The image's grey bytes, row by row (`width` by `height`)."""
        return memoryview(self._data)[self._points_at:self._points_at + self.width * self.height]

    def imu_array(self):
        """(stamps in ns as int64 [n], acceleration [n, 3], angular velocity in rad/s [n, 3])."""
        import numpy as np

        a = np.frombuffer(self._data, np.dtype([("t", "<i8"), ("a", "<f8", 3), ("g", "<f8", 3)]),
                          self.imu_count, HEADER.size)
        return a["t"], a["a"], a["g"]

    def points_array(self):
        """A numpy structured array: x y z intensity tag line timestamp (absolute ns, float64)."""
        import numpy as np

        return np.frombuffer(self._data, np.dtype([
            ("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
            ("tag", "u1"), ("line", "u1"), ("timestamp", "<f8")]), self.point_count, self._points_at)

    def array(self, name):
        """A robot frame's numpy array `name` (`scan`, `depth`, `map`), or None when it has none."""
        import numpy as np

        if name not in self._arrays:
            return None
        dtype, shape, at = self._arrays[name]
        n = 1
        for size in shape:
            n *= size
        return np.frombuffer(self._data, dtype, n, at).reshape(shape)

    def image_array(self):
        """The grey image as uint8 [height, width]."""
        import numpy as np

        return np.frombuffer(self.image, np.uint8).reshape(self.height, self.width)


class Closed(Exception):
    pass


class WebSocket:
    """The server's side of RFC 6455, as much as a browser needs."""

    def __init__(self, rfile, wfile):
        self.rfile = rfile
        self.wfile = wfile

    def _read(self, n):
        data = self.rfile.read(n)
        if len(data) != n:
            raise Closed
        return data

    def _send(self, opcode, payload):
        n = len(payload)
        head = bytes([0x80 | opcode])
        if n < 126:
            head += bytes([n])
        elif n < 65536:
            head += struct.pack(">BH", 126, n)
        else:
            head += struct.pack(">BQ", 127, n)
        self.wfile.write(head + payload)
        self.wfile.flush()

    def send_json(self, value):
        self._send(1, json.dumps(value, allow_nan=False).encode())

    def close(self, code=1000, reason=""):
        try:
            self._send(8, struct.pack(">H", code) + reason.encode()[:120])
        except OSError:
            pass

    def receive(self):
        """The next message: str or bytes. Raises Closed at the end."""
        parts, kind, total = [], None, 0
        while True:
            b0, b1 = self._read(2)
            opcode, n = b0 & 15, b1 & 127
            if n == 126:
                n = struct.unpack(">H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read(8))[0]
            total += n
            if not b1 & 128 or total > MAX_MESSAGE:
                raise Closed  # a client must mask, and nothing here is that large
            mask = self._read(4)
            data = self._read(n)
            if n:
                key = int.from_bytes((mask * (n // 4 + 1))[:n], "little")
                data = (int.from_bytes(data, "little") ^ key).to_bytes(n, "little")
            if opcode == 8:
                self.close()
                raise Closed
            if opcode == 9:
                self._send(10, data)
            elif opcode in (0, 1, 2):
                if opcode:
                    parts, kind = [], opcode
                parts.append(data)
                if b0 & 128:
                    whole = b"".join(parts)
                    return whole.decode() if kind == 1 else whole


def origin_allowed(origin, allowed):
    """Whether a page of `origin` may connect; a client that is not a page sends none."""
    if origin is None or origin in allowed:
        return True
    return urlsplit(origin).hostname in LOCAL_HOSTS


def answer(result, frame):
    """The reply to `frame`: `result` is None, a pose, or (stamp_ns, pose). To a robot's frame it is
    None (stand still), (speed, turn rate) or (forward, left, turn rate), or a dict with any of ROBOT_KEYS."""
    if frame.kind == KIND_ROBOT:
        if not isinstance(result, dict):
            result = {"command": result}
        unknown = set(result) - ROBOT_KEYS
        if unknown:
            raise ValueError(f"unknown keys in the answer: {sorted(unknown)}")
        reply = {"type": "result", "seq": frame.seq}
        for key, value in result.items():
            if key == "path" and value is not None:
                value = [[float(v) for v in p] for p in value]
            elif value is not None and not isinstance(value, str):
                value = [float(v) for v in value] if hasattr(value, "__len__") else float(value)
            reply[key] = value
        return reply
    reply = {"type": "result", "seq": frame.seq, "pose": None}
    if result is None:
        return reply
    if len(result) == 2:
        reply["stamp_ns"], result = int(result[0]), result[1]
    reply["pose"] = [float(v) for v in result]
    if len(reply["pose"]) != 7:
        raise ValueError("a pose is x y z qx qy qz qw")
    return reply


def _session(ws, factory, name):
    start = json.loads(ws.receive())
    if start.get("type") != "start" or start.get("protocol") != PROTOCOL or start.get("version") != VERSION:
        raise ValueError(f"expected a {PROTOCOL} version {VERSION} start message")
    estimator = factory(start)
    ready = {"type": "ready", "protocol": PROTOCOL, "version": VERSION, "name": name}
    if getattr(estimator, "tasks", None):
        ready["tasks"] = list(estimator.tasks)
    if getattr(estimator, "rate_hz", None):
        ready["rate_hz"] = estimator.rate_hz
    if getattr(estimator, "gets_up", False):
        ready["gets_up"] = True
    ws.send_json(ready)
    frames = 0
    try:
        while True:
            message = ws.receive()
            if isinstance(message, bytes):
                frame = Frame(message)
                ws.send_json(answer(estimator.frame(frame), frame))
                frames += 1
            elif json.loads(message).get("type") == "end":
                return
    finally:
        print(f"run ended after {frames} frames", flush=True)


def make_server(factory, name="estimator", host="127.0.0.1", port=8765, origins=()):
    """The server, not started yet; port 0 picks a free one (`server.server_address`)."""
    allowed = {PAGES_ORIGIN, *origins}

    class Handler(socketserver.StreamRequestHandler):
        disable_nagle_algorithm = True

        def refuse(self, status, why):
            print(f"refused a connection: {why}", flush=True)
            self.wfile.write(f"HTTP/1.1 {status}\r\nConnection: close\r\nContent-Length: 0\r\n\r\n".encode())

        def handle(self):
            request = self.rfile.readline(8192)
            headers = {}
            for _ in range(100):
                line = self.rfile.readline(8192).decode("latin-1").strip()
                if not line:
                    break
                key, _, value = line.partition(":")
                headers[key.lower()] = value.strip()
            key = headers.get("sec-websocket-key")
            if not request.startswith(b"GET ") or headers.get("upgrade", "").lower() != "websocket" or not key:
                return self.refuse("400 Bad Request", "not a WebSocket")
            if not origin_allowed(headers.get("origin"), allowed):
                return self.refuse("403 Forbidden", f"origin {headers['origin']!r} (allow it with --origin)")
            accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
            self.wfile.write(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                             b"Connection: Upgrade\r\nSec-WebSocket-Accept: " + accept + b"\r\n\r\n")
            ws = WebSocket(self.rfile, self.wfile)
            try:
                _session(ws, factory, name)
                ws.close()
            except (Closed, ConnectionError):
                pass
            except Exception as err:  # the estimator's own: tell the page, keep serving
                traceback.print_exc()
                try:
                    ws.send_json({"type": "error", "message": f"{type(err).__name__}: {err}"})
                except (OSError, ValueError):
                    pass
                ws.close(1011, "estimator error")

    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    return Server((host, port), Handler)


def serve(factory, name="estimator", host="127.0.0.1", port=8765, origins=()):
    """Serves until interrupted: one `factory(start)` per run."""
    with make_server(factory, name, host, port, origins) as server:
        print(f"{name}: waiting for the simulator on ws://{host}:{server.server_address[1]}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


def main(factory, name, description):
    """`serve` with the usual command-line options."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--host", default="127.0.0.1", help="address to listen on (default: this machine only)")
    parser.add_argument("--port", type=int, default=8765, help="0 picks a free port")
    parser.add_argument("--origin", action="append", default=[],
                        help="another page origin that may connect, such as https://you.github.io")
    args = parser.parse_args()
    serve(factory, name, args.host, args.port, args.origin)


class Identity:
    """Answers every frame with the start pose, or standing still."""

    def __init__(self, start):
        print(f"run started: {start['sim']}", flush=True)

    def frame(self, frame):
        return None if frame.kind == KIND_ROBOT else [0, 0, 0, 0, 0, 0, 1]


if __name__ == "__main__":
    sys.exit(main(Identity, "identity", "Answers every frame with the identity pose."))

"""Public Python API for simulator and benchmark integration."""

from dataclasses import dataclass
import json
import math
import socket
import struct
import time
from typing import Sequence

import numpy as np

from .protocol import ACK, CONTROL_PORT, PORT, STATE_PACKET, decode_cmd, read_exact


def vector(values, length, label):
    array = np.asarray(values, dtype=float)
    if array.shape != (length,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{label} must contain {length} finite values")
    return array


@dataclass(frozen=True)
class JointState:
    positions: Sequence[float]
    velocities: Sequence[float]
    accelerations: Sequence[float]
    efforts: Sequence[float]

    def arrays(self):
        return tuple(vector(values, 16, name) for name, values in (
            ("positions", self.positions), ("velocities", self.velocities),
            ("accelerations", self.accelerations), ("efforts", self.efforts),
        ))


@dataclass(frozen=True)
class MotorCommand:
    sequence: int
    positions: np.ndarray
    velocities: np.ndarray
    feedforward: np.ndarray
    kp: np.ndarray
    kd: np.ndarray

    def effort(self, positions, velocities, limits):
        """Evaluate the controller PD/feedforward command in N·m."""
        q = vector(positions, 16, "positions")
        dq = vector(velocities, 16, "velocities")
        bounds = np.asarray(limits, dtype=float)
        if bounds.shape != (16, 2) or not np.all(np.isfinite(bounds)):
            raise ValueError("limits must contain 16 finite [minimum, maximum] pairs")
        if np.any(bounds[:, 0] > bounds[:, 1]):
            raise ValueError("effort limits must be ordered")
        tau = self.feedforward + self.kp * (self.positions - q) + self.kd * (self.velocities - dq)
        return np.clip(tau, bounds[:, 0], bounds[:, 1])


@dataclass(frozen=True)
class MotorFeedback:
    command: MotorCommand | None
    receive_count: int
    pose_count: int
    left_ee_xyz: tuple[float, float, float]
    right_ee_xyz: tuple[float, float, float]
    reply_ms: float


class MotorBridge:
    """One persistent state/command connection to a running isolated VM."""

    def __init__(self, host="127.0.0.1", port=PORT, timeout=1):
        self.socket = socket.create_connection((host, port), timeout=timeout)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.socket.settimeout(timeout)
        self.sequence = 0
        self.last_rx = 0
        self.last_progress = time.monotonic()
        self.active = False

    def exchange(self, state: JointState):
        arrays = state.arrays()
        self.sequence += 1
        stamp = time.monotonic_ns()
        self.socket.sendall(STATE_PACKET.pack(b"STS1", self.sequence, stamp, *np.concatenate(arrays)))
        response = read_exact(self.socket, ACK.size + 2)
        magic, echo, timestamp, rx, npose, *pose = ACK.unpack_from(response)
        length = struct.unpack_from("<H", response, ACK.size)[0]
        if (magic, echo, timestamp) != (b"CMD2", self.sequence, stamp) or length > 8192:
            raise ValueError("invalid controller reply")
        payload = read_exact(self.socket, length)
        delay = (time.monotonic_ns() - stamp) * 1e-6
        command = None
        if payload:
            cmdseq, fields = decode_cmd(payload)
            a = np.asarray(fields, dtype=float)
            if not np.all(np.isfinite(a)) or np.any(a[3:] < 0):
                raise ValueError("invalid controller actuator command")
            if rx != self.last_rx:
                self.last_rx = rx
                self.last_progress = time.monotonic()
            if time.monotonic() - self.last_progress > 0.25 or delay > 250:
                raise RuntimeError("stale controller stream")
            command = MotorCommand(cmdseq, *a)
            self.active = True
        elif self.active:
            raise RuntimeError("controller command disappeared")
        if not all(math.isfinite(value) for value in pose):
            raise ValueError("invalid controller FK feedback")
        return MotorFeedback(command, rx, npose, tuple(pose[:3]), tuple(pose[3:]), delay)

    def close(self):
        try:
            self.socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class ControllerClient:
    """Submit MoveJ goals while the simulator streams motor feedback independently."""

    def __init__(self, host="127.0.0.1", port=CONTROL_PORT):
        self.host = host
        self.port = port

    def _call(self, message, timeout=15):
        with socket.create_connection((self.host, self.port), timeout=timeout) as connection:
            connection.sendall(json.dumps(message).encode("utf-8") + b"\n")
            with connection.makefile("rb") as stream:
                raw = stream.readline(16385)
        if not raw or len(raw) > 16384 or not raw.endswith(b"\n"):
            raise RuntimeError("invalid control-service reply")
        response = json.loads(raw)
        if not isinstance(response, dict) or response.get("ok") is not True:
            raise RuntimeError(response.get("error", "control service failed") if isinstance(response, dict) else "invalid response")
        return response

    def status(self):
        return self._call({"op": "status"}, timeout=2)

    def wait_ready(self, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                response = self.status()
                if response["ready"]:
                    return response
            except (OSError, RuntimeError):
                pass
            time.sleep(0.1)
        raise TimeoutError("controller did not become ready")

    def move_j(self, positions, duration=2.0):
        """Submit 14 arm angles in radians. Return after service acceptance."""
        q = vector(positions, 14, "positions")
        duration = float(duration)
        if not math.isfinite(duration) or not 0 < duration <= 60:
            raise ValueError("duration must be in (0, 60] seconds")
        return self._call({"op": "move_j", "positions": q.tolist(), "duration": duration})["result"]

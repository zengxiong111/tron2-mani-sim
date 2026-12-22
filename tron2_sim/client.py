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
from .motion import cartesian_poses, cartesian_waypoint, joint_positions, joint_waypoint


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
class JointSample:
    count: int
    host_rx_ns: int
    state: JointState


@dataclass(frozen=True)
class EESample:
    count: int
    host_rx_ns: int
    poses: tuple


class ControlRejected(RuntimeError):
    """The guest returned an explicit negative service response."""


class ControllerFault(RuntimeError):
    """The motor stream stopped or violated the negotiated protocol."""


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

    def __init__(self, host="127.0.0.1", port=PORT, timeout=1, *, pool_timeout=None):
        self.socket = socket.create_connection((host, port), timeout=timeout)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.session = None
        if pool_timeout is not None:
            try:
                self.socket.settimeout(pool_timeout)
                self.socket.sendall(b"RUN1")
                if read_exact(self.socket, 4) != b"RDY1":
                    raise RuntimeError("invalid pool handshake")
                self.session = read_exact(self.socket, 16).hex()
                self.socket.settimeout(timeout)
            except BaseException:
                self.close()
                raise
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
                cause = "reply_timeout" if delay > 250 else "command_stalled"
                raise ControllerFault(f"stale controller stream: {cause}, rx={rx}, reply_ms={delay:.2f}")
            command = MotorCommand(cmdseq, *a)
            self.active = True
        elif self.active:
            raise ControllerFault("controller command disappeared")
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


def exchange_control(connection, stream, message, session=None):
    if session is not None:
        message = {**message, "session": session}
    connection.sendall(json.dumps(message).encode("utf-8") + b"\n")
    raw = stream.readline(16385)
    if not raw or len(raw) > 16384 or not raw.endswith(b"\n"):
        raise RuntimeError("invalid control-service reply")
    response = json.loads(raw)
    if not isinstance(response, dict) or type(response.get("ok")) is not bool:
        raise ControllerFault("invalid control-service response")
    if not response["ok"]:
        raise ControlRejected(response.get("error", "control service failed"))
    return response


class ServoStream:
    """Persistent connection for low-overhead official Arm ServoJ/ServoP publication."""

    def __init__(self, host, port, timeout=2, *, session=None):
        self.session = session
        self.socket = socket.create_connection((host, port), timeout=timeout)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.stream = self.socket.makefile("rb")

    def servo_j(self, positions, target_group=2):
        q = joint_positions(positions, target_group)
        return exchange_control(self.socket, self.stream, {
            "op": "servo_j", "positions": q, "target_group": target_group,
        }, self.session)["published"]

    def servo_p(self, poses, target_group=2):
        poses = cartesian_poses(poses, target_group)
        return exchange_control(self.socket, self.stream, {
            "op": "servo_p", "poses": poses, "target_group": target_group,
        }, self.session)["published"]

    def close(self):
        self.stream.close()
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class ControllerClient:
    """Official V2.8.7 Arm Move and Servo client, independent of the simulator."""

    def __init__(self, host="127.0.0.1", port=CONTROL_PORT, *, session=None):
        self.host = host
        self.port = port
        self.session = session

    def _call(self, message, timeout=100):
        with socket.create_connection((self.host, self.port), timeout=timeout) as connection:
            with connection.makefile("rb") as stream:
                return exchange_control(connection, stream, message, self.session)

    def status(self):
        return self._call({"op": "status"}, timeout=2)

    def wait_ready(self, timeout=30, *, servo=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                response = self.status()
                if response["ready"] and (not servo or response.get("servo_ready")):
                    return response
            except (OSError, RuntimeError):
                pass
            time.sleep(0.1)
        raise TimeoutError("controller did not become ready")

    def move_j(self, positions, duration=2.0, target_group=2):
        """Submit 7 or 14 arm angles in radians; return after service acceptance."""
        waypoint = joint_waypoint(positions, duration, target_group)
        return self._call({
            "op": "move_j", "positions": waypoint["joint_positions"],
            "duration": waypoint["execution_duration"], "target_group": target_group,
        })["result"]

    def move_p(self, poses, duration=2.0, target_group=2):
        """Plan to a Cartesian endpoint, using xyz+qwqxqyqz for each arm."""
        waypoint = cartesian_waypoint(poses, target_group, duration)
        return self._call({
            "op": "move_p", "poses": waypoint["poses"], "duration": waypoint["execution_duration"],
            "target_group": target_group,
        })["result"]

    def move_l(self, poses, duration=None, target_group=2, *, speed=0.0, acceleration=0.0):
        """Request a Cartesian linear motion. Select one timing parameter."""
        if duration is None:
            duration = 0.0 if speed or acceleration else 2.0
        waypoint = cartesian_waypoint(poses, target_group, duration, speed, acceleration)
        return self.move_l_waypoints([waypoint])

    def move_l_waypoints(self, waypoints):
        """Submit the official multi-waypoint MoveL format with blending radii."""
        waypoints = list(waypoints)
        if not 1 <= len(waypoints) <= 64:
            raise ValueError("MoveL requires between 1 and 64 waypoints")
        if any(not isinstance(wp, dict) for wp in waypoints):
            raise ValueError("MoveL waypoints must be mappings")
        normalized = [cartesian_waypoint(
            wp.get("poses"), wp.get("target_group", 2), wp.get("execution_duration", 0),
            wp.get("execution_speed", 0), wp.get("execution_acc", 0), wp.get("blending_radius", 0),
        ) for wp in waypoints]
        return self._call({"op": "move_l", "waypoints": normalized})["result"]

    def servo_stream(self, timeout=2):
        """Open a persistent ServoJ/ServoP connection; keep feedback running separately."""
        return ServoStream(self.host, self.port, timeout, session=self.session)

    def servo_j(self, positions, target_group=2):
        """Publish one arm joint target. The firmware owns filtering and arbitration."""
        with self.servo_stream() as stream:
            return stream.servo_j(positions, target_group)

    def servo_p(self, poses, target_group=2):
        """Publish one Cartesian target in xyz+qwqxqyqz format."""
        with self.servo_stream() as stream:
            return stream.servo_p(poses, target_group)

    def get_ee_sample(self):
        """Return base_Link FK with its own counter and local receipt time."""
        response = self._call({"op": "get_ee_pose"}, timeout=2)
        stamp = time.monotonic_ns()
        if len(response["poses"]) != 2:
            raise ControllerFault("expected two controller end-effector poses")
        poses = tuple(tuple(cartesian_poses(pose, group)) for group, pose in enumerate(response["poses"]))
        return EESample(int(response.get("count", 0)), stamp, poses)

    def get_joint_sample(self):
        """Return the last simulator measurement echoed by the guest."""
        response = self._call({"op": "get_joint_state"}, timeout=2)
        stamp = time.monotonic_ns()
        state = JointState(*(tuple(response[k]) for k in ("positions", "velocities", "accelerations", "efforts")))
        state.arrays()
        return JointSample(int(response.get("count", 0)), stamp, state)

    def get_ee_pose(self):
        """Return measured controller FK, shape (2,7), in the base_Link frame."""
        return np.asarray(self.get_ee_sample().poses)

    def get_joint_state(self):
        """Return the most recent 16-channel simulator joint feedback."""
        state = self.get_joint_sample().state
        return JointState(*(list(v) for v in (state.positions, state.velocities, state.accelerations, state.efforts)))

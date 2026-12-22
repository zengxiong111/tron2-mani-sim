"""Measured, per-episode feedback and action completion for both host modes."""

from dataclasses import asdict, dataclass, field
import math
from numbers import Real
import time

import numpy as np

from .motion import arm_indices, cartesian_poses, joint_positions


def _json_value(value):
    """Convert NumPy diagnostics and represent missing measurements as null."""
    if isinstance(value, np.ndarray):
        return _json_value(value.tolist())
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, dict):
        return {key: _json_value(v) for key, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_value(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


@dataclass(frozen=True)
class FeedbackSnapshot:
    """Joint measurements in protocol order and optional flat left/right FK.

    host_rx_ns is a host monotonic timestamp. fk_age_ms is the age of the
    cached FK at that instant. Its sequence counter is independent of joints.
    """

    episode_id: int
    step_id: int
    sim_time_s: float
    host_rx_ns: int
    q: tuple
    dq: tuple
    effort: tuple
    joint_seq: int
    ee_pose: tuple | None
    fk_seq: int
    fk_age_ms: float | None
    command_seq: int
    reference_q: tuple | None = None

    def __post_init__(self):
        # Never expose mutable views into simulator or controller buffers.
        for name in ("q", "dq", "effort", "ee_pose", "reference_q"):
            value = getattr(self, name)
            if value is not None and not isinstance(value, tuple):
                object.__setattr__(self, name, tuple(value))

    def to_dict(self):
        return _json_value(asdict(self))


@dataclass(frozen=True)
class CompletionPolicy:
    joint_tol_rad: float = 0.03
    pos_tol_m: float = 0.012
    rot_tol_rad: float = 0.10
    speed_tol_rad_s: float = 0.03
    settle_s: float = 0.4
    max_sample_age_s: float = 0.25
    sim_timeout_s: float = 30.0
    wall_timeout_s: float = 60.0
    reference_tol_rad: float = 0.002

    def __post_init__(self):
        for name, value in vars(self).items():
            if (not isinstance(value, Real) or isinstance(value, bool) or not math.isfinite(value)
                    or value < 0 or (name != "settle_s" and value == 0)):
                raise ValueError(f"invalid {name}")


@dataclass(frozen=True)
class MotionResult:
    """A terminal control verdict, independent of the benchmark reward."""

    episode_id: int
    action_id: str
    operation: str
    target_group: int
    status: str
    accepted: bool | None = None
    published_frames: int = 0
    reached: bool = False
    actual_q: tuple | None = None
    actual_pose: tuple | None = None
    joint_error_rad: float | None = None
    position_error_m: tuple | None = None
    rotation_error_rad: tuple | None = None
    elapsed_sim_s: float = 0.0
    elapsed_wall_s: float = 0.0
    steps: int = 0
    reason: str = ""
    diagnostics: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.reached != (self.status == "reached"):
            raise ValueError("reached must agree with the terminal status")

    def to_dict(self):
        return _json_value(asdict(self))


def angular_error(actual, target):
    """Return each arm's shortest angular error from (..., xyz + wxyz) poses."""
    a = np.asarray(actual, dtype=float)[..., 3:]
    b = np.asarray(target, dtype=float)[..., 3:]
    norm = np.linalg.norm(a, axis=-1) * np.linalg.norm(b, axis=-1)
    if np.any(norm == 0) or not np.isfinite(norm).all():
        raise ValueError("invalid feedback quaternion")
    dot = np.sum(a * b, axis=-1) / norm
    return 2 * np.arccos(np.clip(np.abs(dot), 0, 1))


class CompletionDetector:
    """Require a continuous simulated interval of fresh in-tolerance samples.

    Start at Move acceptance or the first acknowledged final Servo target.
    Repeated measurements cannot extend the window. Timeouts and controller
    failures are handled separately by the runtime.
    """

    def __init__(self, operation, target_group, target, initial, policy=None):
        self.policy = CompletionPolicy() if policy is None else policy
        self.operation = operation
        self.cartesian = operation in ("move_l", "move_p", "servo_p")
        indices = arm_indices(target_group)
        self.axes = slice(indices.start, indices.stop)
        if self.cartesian:
            self.target = np.asarray(cartesian_poses(target, target_group)).reshape(-1, 7)
        else:
            self.target = np.asarray(joint_positions(target, target_group))
        self.initial = self._seen = self._used = initial
        self._since = None
        self.errors = dict(joint_error_rad=None, position_error_m=None, rotation_error_rad=None)

    def _in_tolerance(self, frame):
        policy = self.policy
        if self.cartesian:
            actual = np.asarray(frame.ee_pose[self.axes]).reshape(-1, 7)
            pos = np.linalg.norm(actual[:, :3] - self.target[:, :3], axis=1)
            rot = angular_error(actual, self.target)
            self.errors.update(position_error_m=tuple(pos.tolist()), rotation_error_rad=tuple(rot.tolist()))
            good = pos.max() < policy.pos_tol_m and rot.max() < policy.rot_tol_rad
        else:
            error = float(np.max(np.abs(frame.q[self.axes] - self.target)))
            self.errors["joint_error_rad"] = error
            good = error < policy.joint_tol_rad
            if self.operation == "move_j":
                good = (good and frame.reference_q is not None
                        and np.max(np.abs(frame.reference_q[self.axes] - self.target)) < policy.reference_tol_rad)
        return good and np.max(np.abs(frame.dq[self.axes])) < policy.speed_tol_rad_s

    def update(self, frame, *, now_ns=None):
        if frame.episode_id != self.initial.episode_id:
            raise ValueError("measurement from a different episode")
        age = ((time.monotonic_ns() if now_ns is None else now_ns) - frame.host_rx_ns) * 1e-9
        limit = self.policy.max_sample_age_s
        previous, self._seen = self._seen, frame
        valid = (0 <= age <= limit and frame.host_rx_ns >= previous.host_rx_ns
                 and frame.sim_time_s >= previous.sim_time_s and frame.joint_seq >= previous.joint_seq
                 and frame.joint_seq > self.initial.joint_seq)
        if self.cartesian:
            valid = (valid and frame.ee_pose is not None and frame.fk_age_ms is not None
                     and 0 <= frame.fk_age_ms * 1e-3 <= limit - age
                     and frame.fk_seq >= previous.fk_seq and frame.fk_seq > self.initial.fk_seq
                     and frame.host_rx_ns - frame.fk_age_ms * 1e6 >= self.initial.host_rx_ns)
        if not valid:
            self._since = None
            self._used = frame
            self.errors = dict.fromkeys(self.errors)
            return False
        if not self._in_tolerance(frame):
            self._since = None
            self._used = frame
            return False
        if (frame.joint_seq <= self._used.joint_seq
                or (self.cartesian and frame.fk_seq <= self._used.fk_seq)):
            return False
        if self._since is None or (frame.host_rx_ns - self._used.host_rx_ns) * 1e-9 > limit:
            self._since = frame.sim_time_s
        self._used = frame
        return frame.sim_time_s - self._since >= self.policy.settle_s

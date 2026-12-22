"""Time-stamped ServoJ paths. All position and velocity checks use radians."""

from dataclasses import dataclass
import math

import numpy as np

from .motion import arm_indices


def _array(values, label):
    a = np.asarray(values)
    if a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError(f"{label} must be finite real numbers")
    return a.astype(np.float64, copy=False)


def _frozen(a):
    # Back the public array with immutable bytes. A caller cannot re-enable
    # writes on a view of planner memory after the preflight check.
    return np.frombuffer(a.tobytes(), dtype=np.float64).reshape(a.shape)


def _select(values, group, label, *shape):
    a = _array(values, label)
    indices = arm_indices(group)
    if a.shape in ((14, *shape), (16, *shape)):
        return a[indices]
    if a.shape == (len(indices), *shape):
        return a
    raise ValueError(f"{label} does not match the controlled joints")


def _internal_ratio(num, den):
    """Only extrema in (0, 1) matter. Map missing roots to the start knot."""
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        u = num / den
    return np.where((0 < u) & (u < 1), u, 0.0)


@dataclass(frozen=True, eq=False)
class JointTrajectory:
    """Linear segments, or cubic Hermite if velocities (rad/s) are supplied.

    Columns are ordered as in the Arm service, without head or gripper axes.
    Both arms of a dual-arm trajectory share the same time grid in seconds.
    """

    positions: np.ndarray
    timestamps: np.ndarray
    velocities: np.ndarray | None = None
    target_group: int = 2

    def __post_init__(self):
        n = len(arm_indices(self.target_group))
        t = _array(self.timestamps, "timestamps")
        if t.ndim != 1 or t.size < 2 or t[0] != 0 or not np.all(t[1:] > t[:-1]):
            raise ValueError("timestamps must start at 0 and strictly increase over at least 2 knots")
        q = _array(self.positions, "positions")
        if q.shape != (t.size, n):
            raise ValueError(f"positions must have shape ({t.size}, {n})")
        object.__setattr__(self, "positions", _frozen(q))
        object.__setattr__(self, "timestamps", _frozen(t))
        if self.velocities is not None:
            v = _array(self.velocities, "velocities")
            if v.shape != q.shape:
                raise ValueError("velocities must have the same shape as positions")
            object.__setattr__(self, "velocities", _frozen(v))

    @property
    def duration(self):
        return float(self.timestamps[-1])

    def _coefficients(self, i, dt):
        # q(u) = q0 + c*u + b*u² + a*u³, u in [0, 1].
        delta = self.positions[1:][i] - self.positions[:-1][i]
        c = self.velocities[:-1][i] * dt
        end = self.velocities[1:][i] * dt
        return c + end - 2 * delta, 3 * delta - 2 * c - end, c

    def sample(self, elapsed_s):
        """Sample at one elapsed time, clamping outside the trajectory."""
        if not math.isfinite(elapsed_s):
            raise ValueError("sample time must be finite")
        if elapsed_s <= 0:
            return self.positions[0].copy()
        if elapsed_s >= self.duration:
            return self.positions[-1].copy()
        i = int(self.timestamps.searchsorted(elapsed_s, side="right")) - 1
        dt = self.timestamps[i + 1] - self.timestamps[i]
        u = (elapsed_s - self.timestamps[i]) / dt
        q = self.positions[i]
        if self.velocities is None:
            return q + (self.positions[i + 1] - q) * u
        a, b, c = self._coefficients(i, dt)
        return q + ((a * u + b) * u + c) * u

    def validate(self, joint_limits, *, start_q, start_tolerance_rad=0.02,
                 velocity_limits=None, path_validator=None, require_path_validator=False):
        """Check the entire path before publishing. Limits use model joint order.

        The optional host callback receives this immutable trajectory. It may
        raise on unsafe paths or return False. No collision checks are implied
        by the independent joint bounds checked here.
        """
        if not math.isfinite(start_tolerance_rad) or start_tolerance_rad < 0:
            raise ValueError("start_tolerance_rad must be finite and non-negative")
        group = self.target_group
        lower, upper = _select(joint_limits, group, "joint_limits", 2).T
        if np.any(lower > upper):
            raise ValueError("inverted joint_limits")
        actual = _select(start_q, group, "start_q")
        if np.max(np.abs(self.positions[0] - actual)) > start_tolerance_rad:
            raise ValueError("START_MISMATCH")
        speeds = None
        if velocity_limits is not None:
            speeds = _select(velocity_limits, group, "velocity_limits")
            if np.any(speeds <= 0):
                raise ValueError("velocity_limits must be positive")

        def check_positions(q):
            if np.any((q < lower) | (q > upper)):
                raise ValueError("JOINT_LIMIT")

        def check_speeds(v):
            if speeds is not None and np.any(np.abs(v) > speeds):
                raise ValueError("VELOCITY_LIMIT")

        check_positions(self.positions)
        dt = np.diff(self.timestamps)[:, None]
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                if self.velocities is None:
                    check_speeds(np.diff(self.positions, axis=0) / dt)
                else:
                    check_speeds(self.velocities)
                    a, b, c = self._coefficients(slice(None), dt)
                    # Solve 3*a*u² + 2*b*u + c = 0 using the stable quadratic
                    # formula. The second root also handles the linear case a=0.
                    disc = b * b - 3 * a * c
                    root = -b - np.copysign(np.sqrt(np.maximum(disc, 0)), b)
                    for u in (_internal_ratio(root, 3 * a), _internal_ratio(c, root)):
                        u = np.where(disc >= 0, u, 0)
                        check_positions(self.positions[:-1] + ((a * u + b) * u + c) * u)
                    # Interior speed extrema occur where acceleration is zero.
                    u = _internal_ratio(-b, 3 * a)
                    check_speeds(((3 * a * u + 2 * b) * u + c) / dt)
        except FloatingPointError as exc:
            raise ValueError("unrepresentable trajectory coefficients") from exc

        if path_validator is None:
            if require_path_validator:
                raise ValueError("PATH_VALIDATOR_REQUIRED")
        else:
            valid = path_validator(self)
            if valid is not None and not valid:
                raise ValueError("PATH_REJECTED")

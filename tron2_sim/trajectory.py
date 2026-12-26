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


def _interior_positions(q0, a, b, c):
    """Per-column extrema of q0 + c*u + b*u² + a*u³ for 0 < u < 1."""
    # Solve 3*a*u² + 2*b*u + c = 0 with the stable quadratic formula.
    # The second root also handles the linear case a=0.
    disc = b * b - 3 * a * c
    root = -b - np.copysign(np.sqrt(np.maximum(disc, 0)), b)
    for u in (_internal_ratio(root, 3 * a), _internal_ratio(c, root)):
        u = np.where(disc >= 0, u, 0)
        yield q0 + ((a * u + b) * u + c) * u


def _derivative_limits(values, group, label):
    if values is None:
        return None
    limits = _select(values, group, label)
    if np.any(limits <= 0):
        raise ValueError(f"{label} must be positive")
    return limits


def _check_derivative(values, limits, reason):
    if limits is not None:
        # Hermite coefficients are reconstructed from rounded knots. Allow
        # arithmetic roundoff where a peak is exactly on the requested bound.
        peak = np.abs(values)
        if np.any((peak > limits) & ~np.isclose(peak, limits, rtol=1e-12, atol=1e-12)):
            raise ValueError(reason)


def _check_cubic_dynamics(a, b, dt, accelerations, jerks):
    # q'' is affine, so its largest magnitude occurs at a segment endpoint.
    initial = 2 * b / dt / dt
    final = (6 * a + 2 * b) / dt / dt
    _check_derivative(np.maximum(np.abs(initial), np.abs(final)), accelerations, "ACCELERATION_LIMIT")
    if jerks is not None:
        # Finite jerk requires continuous acceleration across *every* join,
        # including the constant holds outside the command interval.
        before = np.vstack((np.zeros_like(final[:1]), final))
        after = np.vstack((initial, np.zeros_like(initial[:1])))
        if not np.allclose(before, after, rtol=1e-10, atol=1e-10):
            raise ValueError("ACCELERATION_DISCONTINUITY")
        _check_derivative(6 * a / dt / dt / dt, jerks, "JERK_LIMIT")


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

    @classmethod
    def rest_to_rest(cls, start, end, duration, *, target_group=2):
        """Three equal-duration cubic segments with continuous acceleration.

        Constant jerk on the segments has the ratio 1 : -2 : 1. Both velocity
        and acceleration are zero at the outer ends. For a displacement d and
        duration T the peaks are 2.25|d|/T, 9|d|/T² and 54|d|/T³ respectively.
        """
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("duration must be positive and finite")
        q0 = _select(start, target_group, "start")
        q1 = _select(end, target_group, "end")
        delta = q1 - q0
        q = np.stack((q0, q0 + delta / 6, q1 - delta / 6, q1))
        v = np.zeros_like(q)
        v[1:3] = 1.5 * delta / duration
        return cls(q, np.linspace(0., duration, 4), v, target_group)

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
                 velocity_limits=None, acceleration_limits=None, jerk_limits=None,
                 path_validator=None, require_path_validator=False):
        """Check the entire path before publishing. Limits use model joint order.

        Optional positive derivative limits use rad/s, rad/s² and rad/s³.
        Higher derivatives are checked on the nominal command, including
        transitions to and from the constant holds used by sample(). A jump
        in velocity violates bounded acceleration. A jump in acceleration
        violates bounded jerk. Use rest_to_rest for a smooth two-pose move.

        The optional host callback receives this immutable trajectory. It may
        raise on unsafe paths or return False. Validators implementing
        validate_from(trajectory, start_q) also receive both measured arms,
        including the stationary arm for single-arm paths. No collision checks are implied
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
        speeds = _derivative_limits(velocity_limits, group, "velocity_limits")
        accelerations = _derivative_limits(acceleration_limits, group, "acceleration_limits")
        jerks = _derivative_limits(jerk_limits, group, "jerk_limits")
        check_dynamics = accelerations is not None or jerks is not None

        def check_positions(q):
            if np.any((q < lower) | (q > upper)):
                raise ValueError("JOINT_LIMIT")

        check_positions(self.positions)
        dt = np.diff(self.timestamps)[:, None]
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                if self.velocities is None:
                    delta = np.diff(self.positions, axis=0)
                    _check_derivative(delta / dt, speeds, "VELOCITY_LIMIT")
                    # Any nonstationary polyline must jump in velocity at
                    # an interior knot or a boundary with a constant hold.
                    if check_dynamics and np.any(delta):
                        raise ValueError("VELOCITY_DISCONTINUITY")
                else:
                    _check_derivative(self.velocities, speeds, "VELOCITY_LIMIT")
                    a, b, c = self._coefficients(slice(None), dt)
                    for q in _interior_positions(self.positions[:-1], a, b, c):
                        check_positions(q)
                    # Interior speed extrema occur where acceleration is zero.
                    u = _internal_ratio(-b, 3 * a)
                    _check_derivative(((3 * a * u + 2 * b) * u + c) / dt, speeds, "VELOCITY_LIMIT")
                    if check_dynamics:
                        if np.any(self.velocities[[0, -1]]):
                            raise ValueError("VELOCITY_DISCONTINUITY")
                        _check_cubic_dynamics(a, b, dt, accelerations, jerks)
        except FloatingPointError as exc:
            raise ValueError("unrepresentable trajectory coefficients") from exc

        if path_validator is None:
            if require_path_validator:
                raise ValueError("PATH_VALIDATOR_REQUIRED")
        else:
            if callable(getattr(type(path_validator), "validate_from", None)):
                valid = path_validator.validate_from(self, _frozen(_select(start_q, 2, "start_q")))
            else:
                valid = path_validator(self)
            if valid is not None and not valid:
                raise ValueError("PATH_REJECTED")

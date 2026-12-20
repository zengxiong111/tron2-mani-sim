"""V2.8.7 Arm motion contract shared by the host client and guest."""

import math
from numbers import Real


MOVE_J = 0
MOVE_L = 1
MOVE_P = 3
SERVO_J = 0
SERVO_P = 1


def arm_indices(group):
    if type(group) is not int or group not in (0, 1, 2):
        raise ValueError("target_group must be 0 (left), 1 (right), or 2 (both)")
    return range(7, 14) if group == 1 else range(7 if group == 0 else 14)


def finite_values(values, length, label):
    try:
        values = list(values)
    except TypeError as exc:
        raise ValueError(f"{label} requires {length} values") from exc
    if len(values) != length or any(
        isinstance(x, bool) or not isinstance(x, Real) or not math.isfinite(x) for x in values
    ):
        raise ValueError(f"{label} requires {length} finite numeric values")
    return [float(x) for x in values]


def joint_positions(values, group=2, limits=None):
    indices = arm_indices(group)
    q = finite_values(values, len(indices), "arm joint positions")
    if limits is not None:
        for index, value in zip(indices, q):
            lower, upper = limits[index]
            if not lower - 1e-6 <= value <= upper + 1e-6:
                raise ValueError(f"joint {index}: angle outside [{lower}, {upper}] rad")
    return q


def cartesian_poses(values, group=2):
    q = finite_values(values, len(arm_indices(group)), "Cartesian poses")
    for offset in range(0, len(q), 7):
        quaternion = q[offset + 3 : offset + 7]
        norm = math.sqrt(sum(x * x for x in quaternion))
        if abs(norm - 1.0) > 0.02:
            raise ValueError("pose quaternion must be unit length in qw,qx,qy,qz order")
        q[offset + 3 : offset + 7] = [x / norm for x in quaternion]
    return q


def timing(duration, speed=0.0, acceleration=0.0):
    values = finite_values((duration, speed, acceleration), 3, "execution timing")
    if any(x < 0 for x in values) or sum(x > 0 for x in values) != 1 or values[0] > 100:
        raise ValueError("exactly one timing value must be positive; duration must be <= 100 s")
    return values


def joint_waypoint(positions, duration, target_group=2, limits=None):
    duration, _, _ = timing(duration)
    return {
        "target_group": target_group,
        "execution_duration": duration,
        "execution_speed": 0.0,
        "execution_acc": 0.0,
        "blending_radius": 0.0,
        "joint_positions": joint_positions(positions, target_group, limits),
        "poses": [],
    }


def cartesian_waypoint(
    poses, target_group=2, execution_duration=2.0, execution_speed=0.0,
    execution_acc=0.0, blending_radius=0.0,
):
    duration, speed, acc = timing(execution_duration, execution_speed, execution_acc)
    radius, = finite_values((blending_radius,), 1, "blending radius")
    if radius < 0:
        raise ValueError("blending_radius cannot be negative")
    return {
        "target_group": target_group,
        "execution_duration": duration,
        "execution_speed": speed,
        "execution_acc": acc,
        "blending_radius": radius,
        "joint_positions": [],
        "poses": cartesian_poses(poses, target_group),
    }

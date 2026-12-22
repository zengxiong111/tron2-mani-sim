"""Validated, per-episode arm initial conditions. No simulator imports."""

from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from .motion import finite_values
from .protocol import NAMES


def arm_limits(joint_limits, xml):
    """Intersect model ranges with the prepared V2.8.7 controller URDF, when available."""
    limits = np.array(joint_limits, dtype=float, copy=True)
    if limits.shape != (16, 2) or not np.isfinite(limits).all() or (limits[:, 0] > limits[:, 1]).any():
        raise ValueError("expected 16 ordered position limits")
    urdf = (Path(xml).resolve().parent.parent.parent / "guest/opt/limx/install/etc/robot_description"
            / "tron2a/DACH_TRON2A/urdf/robot.urdf")
    if not urdf.is_file():
        return limits, None
    by_name = {j.get("name"): j.find("limit") for j in ET.parse(urdf).findall("joint")}
    velocity = []
    for i, name in enumerate(NAMES):
        attrs = by_name[name].attrib
        limits[i, 0] = max(limits[i, 0], float(attrs["lower"]))
        limits[i, 1] = min(limits[i, 1], float(attrs["upper"]))
        velocity.append(float(attrs["velocity"]))
    if (limits[:, 0] > limits[:, 1]).any():
        raise ValueError("model and controller joint ranges do not overlap")
    return limits, np.array(velocity)


@dataclass(frozen=True)
class ResetSpec:
    """Left arm, right arm and optional head, in radians. Seed is metadata only."""

    arm_q: tuple[float, ...]
    arm_dq: tuple[float, ...] | None = None
    head_q: tuple[float, float] | None = None
    seed: int | None = None

    def __post_init__(self):
        for name, size in (("arm_q", 14), ("arm_dq", 14), ("head_q", 2)):
            values = getattr(self, name)
            if values is None and name == "head_q":
                continue
            if values is None and name == "arm_dq":
                values = (0.,) * 14
            object.__setattr__(self, name, tuple(finite_values(values, size, name)))
        if any(self.arm_dq):
            raise ValueError("only stationary activation is supported (arm_dq must be zero)")
        if self.seed is not None and type(self.seed) is not int:
            raise ValueError("seed must be an integer or None")

    def validate(self, joint_limits):
        limits = np.asarray(joint_limits, dtype=float)
        if limits.shape != (16, 2) or not np.isfinite(limits).all() or (limits[:, 0] > limits[:, 1]).any():
            raise ValueError("expected joint_limits in protocol order (16, 2)")
        for name, value, (lo, hi) in zip(NAMES, self.arm_q + (self.head_q or ()), limits):
            if not lo <= value <= hi:
                raise ValueError(f"{name} outside [{lo}, {hi}] rad")

    def check_readback(self, state):
        expected = self.arm_q + (self.head_q or ())
        if not np.allclose(state.positions[:len(expected)], expected, rtol=0, atol=1e-5):
            raise RuntimeError("initial joint measurement does not match ResetSpec")


def validate_initial(plant, spec):
    if spec is None:
        return
    if not isinstance(spec, ResetSpec):
        raise TypeError("initial must be a ResetSpec")
    spec.validate(plant.joint_limits)
    validate = getattr(plant, "validate_initial", None)
    if validate is not None:
        validate(spec)

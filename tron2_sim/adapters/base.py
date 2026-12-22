"""A host supplies an initialized scene and retains ownership of physics."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Protocol

import numpy as np

from ..backends import motor_subset
from ..client import JointState, vector
from ..motion import finite_values

if TYPE_CHECKING:
    from ..reset import ResetSpec


class SceneAdapter(Protocol):
    """16 protocol channels in rad, rad/s, rad/s² and N·m, in NAMES order."""

    dt: float
    limits: np.ndarray
    joint_limits: np.ndarray

    def read_state(self) -> JointState: ...
    def write_effort(self, tau: np.ndarray) -> None: ...
    def set_initial_state(self, spec: ResetSpec) -> None: ...


class MappedAdapter:
    """Common validation for the two optional backends. No simulator imports."""

    velocity_limits = None

    def __init__(self, names, dt, name_map, fixed_head):
        if not math.isclose(dt, 0.001, rel_tol=0, abs_tol=1e-10):
            raise ValueError("embedded control requires a 1 ms physics step")
        self.dt = float(dt)
        self.fixed_head = None
        if fixed_head is not None:
            pitch, yaw = finite_values(fixed_head, 2, "fixed_head")
            # DACH_TRON2A MJCF limits, in protocol order (pitch before yaw).
            if not (-0.785398 <= pitch <= 1.0472 and -1.5708 <= yaw <= 1.5708):
                raise ValueError("fixed_head outside DACH head joint limits")
            self.fixed_head = (pitch, yaw)
        selected = motor_subset(names, name_map=name_map, fixed_head=fixed_head is not None)
        self.controlled_names = tuple(names[i] for i in selected)
        self.indices = np.array(selected, dtype=np.int32)
        self.indices.setflags(write=False)

    def _configure_limits(self, effort, position):
        def bounds(data, label):
            array = np.array(data, dtype=float, copy=True)
            if (array.shape != (len(self.indices), 2) or not np.isfinite(array).all()
                    or np.any(array[:, 0] >= array[:, 1])):
                raise ValueError(f"expected ordered, finite {label} pairs for controlled joints")
            return array

        effort = bounds(effort, "effort limits")
        position = bounds(position, "position limits")
        if np.any(effort[:, 0] > 0) or np.any(effort[:, 1] < 0):
            raise ValueError("effort limits must permit zero torque")
        if self.fixed_head is not None:
            effort = np.vstack((effort, np.zeros((2, 2))))
            position = np.vstack((position, np.column_stack((self.fixed_head, self.fixed_head))))
        self.limits, self.joint_limits = effort, position
        self.limits.setflags(write=False)
        self.joint_limits.setflags(write=False)

    def validate_initial(self, spec: ResetSpec):
        spec.validate(self.joint_limits)

    def _initial_q(self, spec: ResetSpec, head_default):
        self.validate_initial(spec)
        q = np.asarray(spec.arm_q, dtype=float)
        if self.fixed_head is None:
            head = spec.head_q if spec.head_q is not None else head_default
            q = np.concatenate((q, head))
            if np.any(q < self.joint_limits[:, 0]) or np.any(q > self.joint_limits[:, 1]):
                raise ValueError("initial pose outside host joint limits")
        return q

    def _effort(self, tau):
        # The final two outputs do not address host DOFs for a fixed head.
        effort = vector(tau, 16, "effort")[:len(self.indices)]
        limits = self.limits[:len(self.indices)]
        if np.any(effort < limits[:, 0]) or np.any(effort > limits[:, 1]):
            raise ValueError("effort outside host limits")
        return effort

    def _state(self, q, dq, ddq, effort):
        if self.fixed_head is not None:
            q = np.append(q, self.fixed_head)
            dq, ddq, effort = (np.append(x, (0., 0.)) for x in (dq, ddq, effort))
        return JointState(q, dq, ddq, effort)

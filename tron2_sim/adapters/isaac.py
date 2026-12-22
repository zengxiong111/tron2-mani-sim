"""Bind a NumPy Isaac Sim 5.1 articulation. No Kit imports at module load."""

import numpy as np

from .base import MappedAdapter


class IsaacAdapter(MappedAdapter):
    """Use an initialized SingleArticulation or a single row of an Articulation.

    The host must use a metre-scale stage, radians, 1 ms steps and zero PD
    gains on the controlled DOFs. Specify env_index for an Articulation view.
    Supply the robot's [min, max] torque and joint limits in *protocol*
    order (14 pairs when fixed_head is specified, otherwise 16). No call
    changes the drive mode, advances the world or writes unrelated DOFs.
    """

    def __init__(self, articulation, *, dt, limits, joint_limits, env_index=None,
                 name_map=None, fixed_head=None, velocity_limits=None, meters_per_unit=1.0):
        if meters_per_unit != 1.0:
            raise ValueError("expected a metre-scale Isaac stage")
        if env_index is None and not hasattr(articulation, "handles_initialized"):
            raise ValueError("supply env_index for an Articulation view")
        initialized = (articulation.handles_initialized if env_index is None
                       else articulation.is_physics_handle_valid())
        if not initialized:
            raise ValueError("initialize the articulation before attaching")
        super().__init__(articulation.dof_names, dt, name_map, fixed_head)
        self.articulation = articulation
        self.env_index = env_index
        self._selection = {"joint_indices": self.indices}
        self._shape = (len(self.indices),)
        if env_index is None:
            props = articulation.dof_properties[self.indices]
            # In Isaac 5.1 SingleArticulation broadcasts the first DOF type
            # across dof_properties. Query the per-joint enums on its view.
            view = getattr(articulation, "_articulation_view", None)
            if view is not None:
                self._require_rotation(view)
            elif not np.all(props["type"] == 1):
                raise ValueError("controlled DOFs must be rotational (rad)")
            gains = (props["stiffness"], props["damping"])
            if velocity_limits is None:
                velocity_limits = props["maxVelocity"]
        else:
            if type(env_index) is not int or not 0 <= env_index < articulation.count:
                raise ValueError("invalid articulation view env_index")
            self._selection["indices"] = np.array([env_index], dtype=np.int32)
            self._shape = (1, len(self.indices))
            self._require_rotation(articulation)
            gains = articulation.get_gains(**self._selection)
        kp, kd = gains
        if any(np.shape(g) != self._shape or np.any(np.asarray(g) != 0) for g in (kp, kd)):
            raise ValueError("disable implicit PD gains on controlled DOFs before attaching")
        self._configure_limits(limits, joint_limits)
        if velocity_limits is not None:
            vel = np.array(velocity_limits, dtype=float, copy=True)
            if vel.shape != (len(self.indices),) or not np.isfinite(vel).all() or np.any(vel <= 0):
                raise ValueError("expected positive velocity limits in rad/s")
            if fixed_head is not None:
                vel = np.append(vel, (0., 0.))
            vel.setflags(write=False)
            self.velocity_limits = vel
        self._velocity = self._before_velocity = None
        self._effort_selection = dict(self._selection)
        if len(self.indices) != len(articulation.dof_names):
            # Isaac 5.1 zero-fills *all* other efforts on an indexed write.
            # Preserve the host's latest finger commands in this instance.
            self._effort_selection["joint_indices"] = np.arange(len(articulation.dof_names), dtype=np.int32)

    def _require_rotation(self, view):
        types = view.get_dof_types(dof_names=list(self.controlled_names))
        if len(types) != len(self.indices) or any(
            getattr(t, "name", str(t).split(".")[-1]).lower() != "rotation" for t in types
        ):
            raise ValueError(f"controlled DOFs must be rotational (rad), got {types}")

    def _read(self, getter):
        data = np.array(getter(**self._selection), dtype=float, copy=True)
        if data.shape != self._shape or not np.isfinite(data).all():
            raise RuntimeError("invalid Isaac joint feedback")
        return data.ravel()

    def read_state(self):
        robot = self.articulation
        q = self._read(robot.get_joint_positions)
        dq = self._read(robot.get_joint_velocities)
        tau = self._read(robot.get_applied_joint_efforts)
        # Keep the same difference across repeated reads of one physics
        # frame. Only the pre-step write advances the derivative baseline.
        ddq = np.zeros_like(dq) if self._before_velocity is None else (dq - self._before_velocity) / self.dt
        self._velocity = dq.copy()
        return self._state(q, dq, ddq, tau)

    def _set_effort(self, effort):
        selection = self._effort_selection
        if selection["joint_indices"] is not self.indices:
            merged = np.array(self.articulation.get_applied_joint_efforts(**selection), copy=True)
            merged[..., self.indices] = effort
            effort = merged
        self.articulation.set_joint_efforts(effort, **selection)

    def write_effort(self, tau):
        effort = self._effort(tau).reshape(self._shape)
        self._set_effort(effort)
        self._before_velocity = self._velocity

    def set_initial_state(self, spec):
        q = self._initial_q(spec, np.zeros(2)).reshape(self._shape)
        robot = self.articulation
        robot.set_joint_positions(q, **self._selection)
        robot.set_joint_velocities(np.zeros_like(q), **self._selection)
        self._set_effort(np.zeros_like(q))
        self._velocity = self._before_velocity = None

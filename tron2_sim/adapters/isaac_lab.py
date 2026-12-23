"""Torch articulation adapter. Only the host flushes targets and advances Isaac Lab."""

from __future__ import annotations

import copy
from dataclasses import dataclass
import math

import numpy as np

from .base import MappedAdapter


def _numpy(value):
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return np.asarray(value)


def _ids(value, label):
    data = _numpy(value)
    if data.ndim != 1 or data.dtype.kind not in "iu" or not len(data) or len(np.unique(data)) != len(data):
        raise ValueError(f"expected distinct integer {label}")
    return tuple(data.tolist())


@dataclass
class _Frame:
    read_s: float | None = None
    sampled_s: float | None = None
    written_s: float | None = None
    fresh: bool = False
    valid: bool = True
    target: object = None
    reset: bool = False


class IsaacLabAdapter(MappedAdapter):
    """Bind one or more initialized Isaac Lab 2.x articulation rows.

    Use radians, metres, a 1 ms step and a zero-gain ImplicitActuator on each
    controlled joint. Specify all limits and signs in controller order and
    coordinates. q_controller = joint_signs * q_host (same zero point).
    Optional joint IDs must match the names, using name_map for USD aliases.
    The host must exclude these joints from its other action managers.

    A single row plugs directly into VMPool.attach. For a batch use for_env()
    with the actual environment ID for each lease, or read_states() and
    write_efforts() in env_ids order with explicit host timestamps. Call
    verify_efforts() after other writers and before scene.write_data_to_sim().
    The host then calls sim.step() and scene.update(dt) exactly once.
    Supply clock() returning host simulation seconds to override the Lab 2.x
    articulation data timestamp. It must remain constant within one step.
    """

    def __init__(self, articulation, *, env_ids, dt, joint_limits, effort_limits,
                 arm_joint_ids=None, head_joint_ids=None, joint_signs=None,
                 name_map=None, fixed_head=None, velocity_limits=None, clock=None):
        import torch

        if not articulation.is_initialized:
            raise ValueError("initialize the Isaac Lab articulation before attaching")
        super().__init__(articulation.joint_names, dt, name_map, fixed_head)
        self.articulation = articulation
        self._clock = clock
        self.env_ids = _ids(env_ids, "env_ids")
        if min(self.env_ids) < 0 or max(self.env_ids) >= articulation.num_instances:
            raise ValueError("env_ids outside articulation")
        for ids, expected, label in ((arm_joint_ids, self.indices[:14], "arm_joint_ids"),
                                     (head_joint_ids, self.indices[14:], "head_joint_ids")):
            if ids is not None and _ids(ids, label) != tuple(expected):
                raise ValueError(f"{label} must match protocol joint names and order")
        n = len(self.indices)
        self._sign = np.ones(n) if joint_signs is None else _numpy(joint_signs).astype(float)
        if self._sign.shape != (n,) or not np.isin(self._sign, (-1, 1)).all():
            raise ValueError("expected one +1 or -1 per controlled joint")

        data = articulation.data
        self._shape = (articulation.num_instances, len(articulation.joint_names))
        if tuple(data.joint_pos.shape) != self._shape or not data.joint_pos.is_floating_point():
            raise ValueError("invalid articulation joint_pos tensor")
        device = data.joint_pos.device
        self._env = torch.tensor(self.env_ids, device=device)
        self._joints = torch.tensor(self.indices, device=device, dtype=torch.long)
        self._frames = {i: _Frame() for i in self.env_ids}
        # Lab reports zero simulator gains even for explicit actuator models
        # which can transform or replace a requested torque at flush time.
        for name in self.controlled_names:
            owners = [a for a in articulation.actuators.values() if name in a.joint_names]
            if len(owners) != 1 or not owners[0].is_implicit_model:
                raise ValueError(f"expected one implicit actuator for {name}")
        if any(np.any(_numpy(self._select(g)) != 0) for g in (data.joint_stiffness, data.joint_damping)):
            raise ValueError("disable implicit PD gains on controlled DOFs before attaching")

        effort = _numpy(effort_limits)
        if effort.shape == (n,):
            effort = np.column_stack((-effort, effort))
        self._configure_limits(effort, _numpy(joint_limits))
        # Intersect controller limits with the strictest selected host row.
        host = _numpy(self._select(data.joint_pos_limits, tail=(2,))) * self._sign[:, None]
        host = np.where(self._sign[:, None] < 0, host[..., ::-1], host)
        position = self.joint_limits[:n].copy()
        position[:, 0] = np.maximum(position[:, 0], host[..., 0].max(axis=0))
        position[:, 1] = np.minimum(position[:, 1], host[..., 1].min(axis=0))
        cap = _numpy(self._select(data.joint_effort_limits)).min(axis=0)
        bounds = np.column_stack((np.maximum(self.limits[:n, 0], -cap), np.minimum(self.limits[:n, 1], cap)))
        self._configure_limits(bounds, position)
        vel = _numpy(self._select(data.joint_vel_limits)).min(axis=0)
        if velocity_limits is not None:
            if _numpy(velocity_limits).shape != (n,):
                raise ValueError("expected one velocity limit per controlled joint")
            vel = np.minimum(vel, _numpy(velocity_limits))
        if not np.isfinite(vel).all() or np.any(vel <= 0):
            raise ValueError("expected finite positive velocity limits in rad/s")
        self.velocity_limits = vel if fixed_head is None else np.append(vel, (0., 0.))
        self.velocity_limits.setflags(write=False)

    def _select(self, data, *, tail=()):
        if tuple(data.shape) != self._shape + tail:
            raise ValueError("invalid Isaac Lab joint buffer shape")
        return data[self._env[:, None], self._joints]

    def for_env(self, env_id):
        """A single SceneAdapter sharing the parent's per-row write guard."""
        if type(env_id) is not int or env_id not in self.env_ids:
            raise ValueError("env_id outside selected rows")
        row = copy.copy(self)
        i = self.env_ids.index(env_id)
        row.env_ids = (env_id,)
        row._env = self._env[i:i + 1]
        return row

    def _require_single(self):
        if len(self.env_ids) != 1:
            raise ValueError("use for_env(env_id) for a single controller")

    def _time(self, fallback):
        # Lab 2.x advances the data timestamp in scene.update(). A host can
        # supply its own step clock for Lab versions with a different cache.
        value = (self._clock() if self._clock is not None else
                 getattr(self.articulation.data, "_sim_timestamp", fallback))
        if value is None or not math.isfinite(value):
            raise ValueError("provide a finite simulation clock")
        return float(value)

    def read_state(self):
        self._require_single()
        return self.read_states(sim_time_s=self._time(None))[0]

    def read_states(self, *, sim_time_s):
        """Collect independent CPU JointState samples from one simulation frame."""
        states = self.read_states_isolated(sim_time_s=sim_time_s)
        for state in states:
            if isinstance(state, Exception):
                raise state
        return states

    def read_states_isolated(self, *, sim_time_s):
        """Shared worlds can quarantine one invalid row and still drive the rest."""
        import torch

        if not math.isfinite(sim_time_s):
            raise ValueError("expected finite simulation time")
        sampled_s = self._time(sim_time_s)
        data = self.articulation.data
        fields = (data.joint_pos, data.joint_vel, data.joint_acc, data.applied_torque,
                  data.joint_stiffness, data.joint_damping)
        values = _numpy(torch.stack([self._select(field) for field in fields], dim=1))
        # Lab computes applied_torque on the next scene flush. An activation
        # must never use a preceding episode's value, including a stale NaN.
        for index, env_id in enumerate(self.env_ids):
            if self._frames[env_id].reset:
                values[index, 3].fill(0)
        valid = np.isfinite(values).all(axis=(1, 2)) & (values[:, 4:] == 0).all(axis=(1, 2))
        states = []
        for i, ok, (q, dq, ddq, tau) in zip(self.env_ids, valid, values[:, :4] * self._sign):
            frame = self._frames[i]
            frame.read_s, frame.sampled_s, frame.fresh = sim_time_s, sampled_s, True
            frame.valid = ok
            if not ok:
                states.append(RuntimeError(f"invalid Isaac Lab feedback or active PD gains in env {i}"))
                continue
            states.append(self._state(q, dq, ddq, tau))
        return tuple(states)

    def write_effort(self, tau):
        self._require_single()
        self.write_efforts(_numpy(tau)[None], sim_time_s=self._time(None))

    def write_efforts(self, tau, *, sim_time_s):
        """Stage a complete (N, 16) command. Refuse partial or duplicate writes."""
        tau = _numpy(tau)
        if tau.shape != (len(self.env_ids), 16):
            raise ValueError("expected (len(env_ids), 16) efforts")
        now = self._time(sim_time_s)
        for i, effort in zip(self.env_ids, tau):
            frame = self._frames[i]
            if not frame.valid and np.any(effort):
                raise RuntimeError(f"cannot apply nonzero torque to invalid row {i}")
            if (not frame.fresh or frame.read_s != sim_time_s or frame.sampled_s != now or
                    (frame.written_s is not None and now - frame.written_s < self.dt - 1e-7)):
                raise RuntimeError(f"missing current feedback or duplicate effort in env {i}")
        command = np.stack([self._effort(row) for row in tau]) * self._sign
        target = self.articulation.data.joint_effort_target.new_tensor(command)
        self.articulation.set_joint_effort_target(target, joint_ids=self._joints, env_ids=self._env)
        for i, row in zip(self.env_ids, target):
            self._frames[i] = _Frame(written_s=now, target=row)

    def verify_efforts(self):
        """Fail before flushing if another action manager overwrote an effort."""
        import torch

        frames = [self._frames[i] for i in self.env_ids]
        if any(f.target is None for f in frames):
            raise RuntimeError("missing Isaac Lab effort target")
        now = self._time(frames[0].written_s)
        actual = self._select(self.articulation.data.joint_effort_target)
        if any(f.written_s != now for f in frames) or not torch.equal(actual, torch.stack([f.target for f in frames])):
            raise RuntimeError("stale or overwritten Isaac Lab effort target")

    def set_initial_state(self, spec):
        """Reset only this row's controlled positions, velocities and torque."""
        self._require_single()
        q = self._initial_q(spec, np.zeros(2)) * self._sign
        robot = self.articulation
        values = robot.data.joint_pos.new_tensor(q[None])
        zeros = values.new_zeros(values.shape)
        robot.write_joint_state_to_sim(values, zeros, joint_ids=self._joints, env_ids=self._env)
        robot.set_joint_effort_target(zeros, joint_ids=self._joints, env_ids=self._env)
        self._frames[self.env_ids[0]] = _Frame(reset=True)

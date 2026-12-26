"""Stationary MuJoCo scene checkpoints. Never copy a running controller's state."""

from dataclasses import dataclass
import hashlib
import json
import math

import numpy as np


_DATA = ("qpos", "qvel", "ctrl", "act", "mocap_pos", "mocap_quat")
_MODEL = ("body_mass", "body_inertia", "geom_pos", "geom_quat", "geom_size",
          "geom_friction", "geom_rgba", "dof_damping", "cam_pos", "cam_quat", "cam_fovy",
          "cam_intrinsic", "cam_resolution", "cam_sensorsize", "light_pos", "light_dir",
          "light_diffuse", "light_ambient", "light_specular", "sensor_noise")


def _layout(model):
    """Match compiled name/order and kinematic structure before writing arrays."""
    h = hashlib.sha256(model.names)
    for v in (model.jnt_type, model.jnt_bodyid, model.body_parentid, model.geom_type, model.geom_bodyid,
              model.actuator_trnid, model.cam_bodyid, model.body_pos, model.body_quat):
        h.update(v.tobytes())
    return h.hexdigest()


def _fields(obj, keys):
    for key in keys:
        value = getattr(obj, key)
        if not np.isfinite(value).all():
            raise ValueError(f"non-finite {key}")
        yield key, value.shape, tuple(value.ravel().tolist())


@dataclass(frozen=True)
class MuJoCoInitialState:
    """Immutable settled state plus task metadata and measured randomization.

    Use with the same compiled asset. Record application settings (seed,
    instruction, target, asset and controller versions) in metadata. Hosts
    managing multiple MjData instances must not mutate a shared MjModel.
    """

    layout: str
    fields: tuple
    speed_tol: float
    metadata_json: str

    @classmethod
    def capture(cls, model, data, *, speed_tol=1e-6, metadata=None):
        if data.model is not model or not math.isfinite(speed_tol) or speed_tol < 0:
            raise ValueError("invalid model or speed tolerance")
        if not np.isfinite(data.qvel).all() or np.any(abs(data.qvel) > speed_tol):
            raise ValueError("only stationary scenes can be captured")
        fields = (*_fields(data, _DATA), *_fields(model, _MODEL))
        return cls(_layout(model), fields, speed_tol,
                   json.dumps(metadata or {}, sort_keys=True, allow_nan=False))

    def to_dict(self):
        return dict(layout=self.layout, fields=self.fields, speed_tol=self.speed_tol,
                    metadata=json.loads(self.metadata_json))

    @classmethod
    def from_dict(cls, record):
        fields = tuple((k, tuple(shape), tuple(v)) for k, shape, v in record["fields"])
        if (tuple(k for k, _, _ in fields) != _DATA + _MODEL or
                any(math.prod(shape) != len(v) or not np.isfinite(v).all() for _, shape, v in fields)):
            raise ValueError("invalid initial state fields")
        tol = record["speed_tol"]
        if not math.isfinite(tol) or tol < 0 or np.any(np.abs(fields[1][2]) > tol):
            raise ValueError("invalid stationary state")
        return cls(record["layout"], fields, tol, json.dumps(record["metadata"], sort_keys=True, allow_nan=False))

    @property
    def initial_state_id(self):
        return hashlib.sha256(json.dumps(self.to_dict(), allow_nan=False, sort_keys=True).encode()).hexdigest()

    def _check(self, model, data):
        if (data.model is not model or _layout(model) != self.layout
                or any(getattr(data if k in _DATA else model, k).shape != shape for k, shape, _ in self.fields)):
            raise ValueError("scene layout mismatch")

    def verify(self, model, data, *, atol=1e-8):
        """Compare actual readback, independently of any seed or requested pose."""
        self._check(model, data)
        if not math.isfinite(atol) or atol < 0:
            raise ValueError("invalid verification tolerance")
        errors = {}
        for key, _, values in self.fields:
            delta = np.abs(getattr(data if key in _DATA else model, key).ravel() - values)
            errors[key] = float(delta.max(initial=0.))
            if not errors[key] <= atol:
                raise RuntimeError(f"initial state mismatch: {key} error {errors[key]}")
        return errors

    def restore(self, model, data, *, clear=()):
        """Call with the controller disconnected. Clear task, tactile and observation caches."""
        import mujoco as mj

        self._check(model, data)
        changed = False
        for key, shape, values in self.fields[len(_DATA):]:
            target = getattr(model, key)
            if not np.array_equal(target.ravel(), values):
                target[:] = np.reshape(values, shape)
                changed = True
        if changed:
            mj.mj_setConst(model, data)
        mj.mj_resetData(model, data)
        for key, shape, values in self.fields[:len(_DATA)]:
            getattr(data, key)[:] = np.reshape(values, shape)
        mj.mj_forward(model, data)
        for reset in clear:
            reset()
        return self.verify(model, data)

    def activate(self, session, *, clear=()):
        """End any old embedded episode and verify the new controller at step zero."""
        adapter = session.plant
        self._check(adapter.model, adapter.data)
        session.end_episode()
        errors = self.restore(adapter.model, adapter.data, clear=clear)
        session.begin_episode()
        try:
            rt = session.runtime
            frame = rt.snapshot()
            # _Lease._activate already checked both service-ready flags. Recheck
            # measurement, reference and generation before accepting this rollout.
            if (rt.health().loop_state != "ready" or frame.step_id or frame.sim_time_s
                    or rt.health().active_action_id is not None or frame.command_seq <= 15
                    or frame.reference_q is None or max(map(abs, frame.dq)) > 1e-6
                    or not np.allclose(frame.reference_q[:14], frame.q[:14], atol=.002, rtol=0.)):
                raise RuntimeError("controller is not holding the stationary reset")
            self.verify(adapter.model, adapter.data)
            return errors
        except BaseException:
            session.end_episode()
            raise

"""TRON2 control of a subset of an existing MuJoCo scene."""

import numpy as np

from .base import MappedAdapter


class MuJoCoAdapter(MappedAdapter):
    """Bind host-owned MjModel/MjData without creating or stepping a world.

    name_map maps NAMES to scene joints. Only direct, unit-gain torque
    motors are supported. Pass fixed_head=(pitch, yaw) only for models
    with neither head joint.
    """

    def __init__(self, model, data, *, name_map=None, fixed_head=None):
        import mujoco as mj

        if data.model is not model:
            raise ValueError("MjData does not belong to the supplied MjModel")
        names = [model.joint(i).name for i in range(model.njnt)]
        super().__init__(names, model.opt.timestep, name_map, fixed_head)
        self.model, self.data = model, data
        j = self.indices
        if np.any(model.jnt_type[j] != mj.mjtJoint.mjJNT_HINGE) or not model.jnt_limited[j].all():
            raise ValueError("controlled channels must be limited hinges (rad)")
        self.qi = model.jnt_qposadr[j]
        self.vi = model.jnt_dofadr[j]
        motors = []
        for joint in j:
            ids = np.flatnonzero(
                np.isin(model.actuator_trntype, (mj.mjtTrn.mjTRN_JOINT, mj.mjtTrn.mjTRN_JOINTINPARENT))
                & (model.actuator_trnid[:, 0] == joint)
            )
            if len(ids) != 1:
                raise ValueError(f"{names[joint]} must have exactly one torque actuator")
            motors.append(ids[0])
        self.act = a = np.asarray(motors)
        if not (np.all(model.actuator_trntype[a] == mj.mjtTrn.mjTRN_JOINT)
                and np.all(model.actuator_dyntype[a] == mj.mjtDyn.mjDYN_NONE)
                and np.all(model.actuator_gaintype[a] == mj.mjtGain.mjGAIN_FIXED)
                and np.all(model.actuator_biastype[a] == mj.mjtBias.mjBIAS_NONE)
                and np.all(model.actuator_plugin[a] == -1)
                and np.all(model.actuator_gainprm[a, 0] == 1.)
                and np.all(model.actuator_gear[a, 0] == 1.)
                and np.all(model.actuator_ctrllimited[a])):
            raise ValueError("expected direct unit-gain torque motors with finite control limits")
        bounds = model.actuator_ctrlrange[a]
        for enabled, limits in ((model.actuator_forcelimited[a], model.actuator_forcerange[a]),
                                (model.jnt_actfrclimited[j], model.jnt_actfrcrange[j])):
            mask = enabled.astype(bool)
            bounds[mask, 0] = np.maximum(bounds[mask, 0], limits[mask, 0])
            bounds[mask, 1] = np.minimum(bounds[mask, 1], limits[mask, 1])
        self._configure_limits(bounds, model.jnt_range[j])

    def read_state(self):
        d = self.data
        return self._state(d.qpos[self.qi], d.qvel[self.vi], d.qacc[self.vi], d.qfrc_actuator[self.vi])

    def write_effort(self, tau):
        self.data.ctrl[self.act] = self._effort(tau)

    def set_initial_state(self, spec):
        d = self.data
        q = self._initial_q(spec, self.model.qpos0[self.qi[14:]])
        d.qpos[self.qi] = q
        d.qvel[self.vi] = 0
        d.qacc_warmstart[self.vi] = 0
        d.ctrl[self.act] = 0
        # The host owns external forces, sensors, constraints and mj_forward.
        d.qacc[self.vi] = 0
        d.qfrc_actuator[self.vi] = 0

"""Official DACH_TRON2A and DAM_TRON2A plants using direct MuJoCo motor efforts."""

from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from . import motor_order
from ..client import JointState
from ..mobile import MobileBase
from ..protocol import NAMES
from ..reset import arm_limits, validate_initial


class MuJoCoPlant:
    engine = "MuJoCo"
    version = mj.__version__
    dt = 0.001

    def __init__(self, xml, *, model=None):
        self.model = m = mj.MjModel.from_xml_path(str(Path(xml).resolve()))
        self.data = mj.MjData(m)
        if abs(m.opt.timestep - self.dt) > 1e-10:
            raise ValueError("expected a 1 ms physics step")
        by_joint = {
            m.joint(int(m.actuator_trnid[i, 0])).name: i
            for i in range(m.nu)
            if m.actuator_trntype[i] == mj.mjtTrn.mjTRN_JOINT
        }
        name, order = motor_order(by_joint, model)
        self.variant = name.upper() + "_TRON2A"
        act = np.array([by_joint[j] for j in order])
        qi = np.array([m.joint(j).qposadr[0] for j in order])
        vi = np.array([m.joint(j).dofadr[0] for j in order])
        if not (len(act) == m.nu and np.allclose(m.actuator_gear[act, 0], 1.0)
                and np.all(m.actuator_ctrllimited[act])):
            raise ValueError("expected direct motor transmissions with effort limits")

        n = len(NAMES)
        self.act, self.qi, self.vi = act[:n], qi[:n], vi[:n]
        self.limits = m.actuator_ctrlrange[self.act].copy()
        self.joint_limits, self.velocity_limits = arm_limits(m.jnt_range[m.actuator_trnid[self.act, 0]], xml)
        self.mobile = None
        if name == "dam":
            self.mobile_act, self.mobile_qi, self.mobile_vi = act[n:], qi[n:], vi[n:]
            root = m.body("base_Link")
            if root.jntnum[0] != 1 or m.jnt_type[root.jntadr[0]] != mj.mjtJoint.mjJNT_FREE:
                raise ValueError("DAM requires a floating base_Link")
            self.root_qi = m.jnt_qposadr[root.jntadr[0]]
            self.mobile = MobileBase(ET.parse(xml).getroot(), m.actuator_ctrlrange[self.mobile_act],
                                     self._mobile_state)
        self.reset()

    def reset(self, *, initial=None):
        """Restore the initial MJCF state, clearing contacts, time and applied forces."""
        validate_initial(self, initial)
        mj.mj_resetData(self.model, self.data)
        if self.mobile is not None:
            self.mobile.reset()
        if initial is None:
            self.data.qpos[self.qi[[3, 10]]] = [-0.065, -0.050]
        else:
            self.data.qpos[self.qi[:14]] = initial.arm_q
            self.data.qvel[self.vi[:14]] = initial.arm_dq
            if initial.head_q is not None:
                self.data.qpos[self.qi[14:]] = initial.head_q
        mj.mj_forward(self.model, self.data)

    def _mobile_state(self):
        d = self.data
        # mj_step integrates qpos after computing xpos. Read the current free pose directly.
        root = d.qpos[self.root_qi:self.root_qi + 7]
        return d.qpos[self.mobile_qi], d.qvel[self.mobile_vi], root[:3], root[3:]

    @property
    def time(self):
        return self.data.time

    @property
    def warning_count(self):
        return int(sum(self.data.warning.number))

    def state(self):
        d = self.data
        return JointState(d.qpos[self.qi], d.qvel[self.vi], d.qacc[self.vi], d.qfrc_actuator[self.vi])

    def step(self, effort, external):
        d = self.data
        d.ctrl[self.act] = effort
        d.qfrc_applied[self.vi] = external
        if self.mobile is not None:
            d.ctrl[self.mobile_act] = self.mobile.effort(
                d.qpos[self.mobile_qi], d.qvel[self.mobile_vi], self.dt
            )
        mj.mj_step(self.model, d)
        if self.warning_count or not np.all(np.isfinite(d.qpos)):
            raise RuntimeError("MuJoCo warning or non-finite state")

    def close(self):
        pass

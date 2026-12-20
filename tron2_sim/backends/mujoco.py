"""Official DACH_TRON2A MJCF plant using direct MuJoCo motor efforts."""

from pathlib import Path
import numpy as np
import mujoco as mj

from ..client import JointState
from ..protocol import NAMES


class MuJoCoPlant:
    engine = "MuJoCo"
    version = mj.__version__
    dt = 0.001

    def __init__(self, xml):
        self.model = model = mj.MjModel.from_xml_path(str(Path(xml).resolve()))
        self.data = d = mj.MjData(model)
        if abs(model.opt.timestep - self.dt) > 1e-10 or model.nu != 16:
            raise ValueError("Use the official DACH_TRON2A 16-channel robot.xml")
        by_joint = {
            model.joint(int(model.actuator_trnid[i, 0])).name: i
            for i in range(model.nu)
            if model.actuator_trntype[i] == mj.mjtTrn.mjTRN_JOINT
        }
        self.act = np.array([by_joint[name] for name in NAMES])
        self.qi = np.array([int(model.joint(name).qposadr[0]) for name in NAMES])
        self.vi = np.array([int(model.joint(name).dofadr[0]) for name in NAMES])
        if not (np.allclose(model.actuator_gear[self.act, 0], 1.0)
                and np.all(model.actuator_ctrllimited[self.act])):
            raise ValueError("expected direct motor transmissions with effort limits")
        self.limits = model.actuator_ctrlrange[self.act].copy()
        d.qpos[self.qi[[3, 10]]] = [-0.065, -0.050]
        mj.mj_forward(model, d)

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
        mj.mj_step(self.model, d)
        if self.warning_count or not np.all(np.isfinite(d.qpos)):
            raise RuntimeError("MuJoCo warning or non-finite state")

    def close(self):
        pass

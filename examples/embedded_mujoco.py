"""Attach a controller to a host-owned MuJoCo world, then continue using it."""

from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim.adapters import MuJoCoAdapter
from .embedded_common import MARKER, FINGERS, FINGER_TAU, add_fingers, arguments, run, weld_head


class Host:
    engine = "MuJoCo"

    def __init__(self, xml, *, fixed_head=False):
        import mujoco as mj

        self.mj, self.version = mj, mj.__version__
        root = ET.parse(xml).getroot()
        compiler = root.find("compiler")
        compiler.set("meshdir", str((xml.parent / compiler.get("meshdir", ".")).resolve()))
        base = root.find("worldbody/body[@name='base_Link']")
        for joint in base.findall("joint[@type='free']"):
            base.remove(joint)
        if fixed_head:
            weld_head(root)
        add_fingers(root)
        marker = ET.SubElement(root.find("worldbody"), "body", name="target", mocap="true", pos="1 0 0.2")
        ET.SubElement(marker, "geom", type="box", size="0.02 0.02 0.02", contype="0", conaffinity="0")
        self.model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.data = mj.MjData(self.model)
        self.fingers = [self.model.actuator(name + "_motor").id for name in FINGERS]
        self.marker_id = self.model.body("target").mocapid[0]
        self.data.mocap_pos[self.marker_id] = MARKER  # different from the model default
        mj.mj_forward(self.model, self.data)
        self.steps = 0
        self.adapter = MuJoCoAdapter(self.model, self.data, fixed_head=(0., 0.) if fixed_head else None)

    @property
    def time(self):
        return self.data.time

    def marker(self):
        return self.data.mocap_pos[self.marker_id]

    def control_fingers(self):
        self.data.ctrl[self.fingers] = FINGER_TAU

    def gripper_efforts(self):
        return self.data.ctrl[self.fingers]

    def step(self):
        if not np.allclose(self.gripper_efforts(), FINGER_TAU):
            raise RuntimeError("controller overwrote gripper commands")
        self.mj.mj_step(self.model, self.data)
        self.steps += 1
        if self.data.warning.number.any() or not np.isfinite(self.data.qpos).all():
            raise RuntimeError("MuJoCo warning or non-finite host state")


if __name__ == "__main__":
    args = arguments("mujoco")
    run(Host(args.xml, fixed_head=args.fixed_head), args.out)

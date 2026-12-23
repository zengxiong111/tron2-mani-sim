"""Small host-owned MuJoCo contact test rig with a motorized X/Z carriage."""

from xml.etree import ElementTree as ET

import numpy as np

from .gripper import MuJoCoParallelGripper, add_parallel_gripper


def contact_xml():
    root = ET.fromstring("""
    <mujoco model="contact">
      <option timestep=".001" cone="elliptic" impratio="10" integrator="implicitfast"/>
      <worldbody>
        <light pos="0 0 1"/>
        <geom name="table" type="box" pos="0 0 -.02" size=".4 .25 .02" solref=".003 1"/>
        <body name="target" pos="0 0 .022">
          <freejoint name="target"/>
          <geom name="target" type="box" size=".022 .022 .022" mass=".09"
                solref=".003 1" rgba=".85 .28 .09 1"/>
        </body>
        <body name="distractor" pos="-.12 .10 .022">
          <freejoint name="distractor"/>
          <geom name="distractor" type="box" size=".022 .022 .022" mass=".09"
                solref=".003 1" rgba=".1 .6 .8 1"/>
        </body>
        <body name="carriage" pos="0 0 .067" gravcomp="1">
          <joint name="x" type="slide" axis="1 0 0"/>
          <joint name="z" type="slide" axis="0 0 1"/>
          <geom type="box" pos="0 0 .04" size=".015 .015 .03" mass=".4"/>
        </body>
      </worldbody>
      <actuator>
        <position name="x" joint="x" kp="5000" kv="110"/>
        <position name="z" joint="z" kp="5000" kv="110"/>
      </actuator>
    </mujoco>""")
    add_parallel_gripper(root, root.find(".//body[@name='carriage']"))
    return ET.tostring(root, encoding="unicode")


class ContactScene:
    """Contact mechanics fixture. No welds, direct object manipulation or arm IK."""

    def __init__(self):
        import mujoco as mj

        self._mj = mj
        self.model = mj.MjModel.from_xml_string(contact_xml())
        self.data = mj.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.gripper = MuJoCoParallelGripper(self.model, self.data)
        self.reset()

    def step(self):
        self._mj.mj_step(self.model, self.data)
        # Align transforms and tactile forces with integrated qpos.
        self._mj.mj_forward(self.model, self.data)
        self.gripper.update()

    def wait(self, seconds):
        for _ in range(round(seconds / self.dt)):
            self.step()

    def reset(self):
        self._mj.mj_resetData(self.model, self.data)
        self.gripper.reset()
        self.wait(.2)
        if not np.all(np.abs(self.data.qvel) < 1e-6):
            raise RuntimeError("contact scene did not settle")

    def _travel(self, axis, target):
        act = self.data.actuator(axis).ctrl
        start = act[0]
        n = round(.8 / self.dt)
        for i in range(1, n + 1):
            u = i / n
            act[0] = start + (target - start) * u * u * (3 - 2 * u)
            self.step()
        self.wait(.15)

    def lift(self):
        self.gripper.close()
        self.wait(.25)
        self._travel("z", .13)

    def move(self):
        self._travel("x", .14)

    def release(self):
        self.gripper.open()
        self.wait(.6)

    def snapshot(self):
        return dict(sim_time_s=self.data.time, tcp=self.data.site("grip_tcp").xpos.tolist(),
                    object_pose=self.data.joint("target").qpos.tolist(),
                    distractor_pose=self.data.joint("distractor").qpos.tolist(),
                    qpos=self.data.qpos.tolist(), qvel=self.data.qvel.tolist(),
                    gripper=self.gripper.get_state(), contact=self.gripper.get_contact())

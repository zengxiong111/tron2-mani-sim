"""Independent end-effectors for host-owned scenes. Lengths in m, forces in N."""

from typing import Protocol
from xml.etree import ElementTree as ET

import numpy as np


class EndEffector(Protocol):
    def open(self) -> None: ...
    def close(self) -> None: ...
    def set_opening(self, value: float) -> None: ...
    def get_state(self) -> dict: ...
    def get_contact(self) -> dict: ...
    def is_holding(self) -> bool: ...


def add_parallel_gripper(root, parent, *, name="grip", pos="0 0 0"):
    """Add an 80 mm parallel jaw to an MJCF wrist. The TCP points down local Z.

    For the DACH model, replace the fixed grasper_L_Link under wrist_roll_L_Link
    and use pos="-0.0317 0 -0.0812". Use a distinct name for each wrist.
    All drives and contact geometry are local to this hand.
    """
    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    hand = ET.SubElement(parent, "body", name=name, pos=pos)
    ET.SubElement(hand, "geom", type="box", size=".050 .018 .010", mass=".20",
                  rgba=".25 .33 .45 1")
    ET.SubElement(hand, "site", name=name + "_tcp", pos="0 0 -.045", size=".002")
    for suffix, sign in (("_a", -1), ("_b", 1)):
        key = name + suffix
        finger = ET.SubElement(hand, "body", name=key, pos=f"{sign * .045} 0 -.037")
        ET.SubElement(finger, "joint", name=key, type="slide", axis=f"{-sign} 0 0",
                      limited="true", range="0 .04")
        ET.SubElement(finger, "geom", name=key, type="box", size=".005 .016 .025",
                      mass=".045", contype="1", conaffinity="1", margin="0",
                      friction="1.2 .005 .0001", solref=".003 1", rgba=".18 .22 .25 1")
        ET.SubElement(actuator, "position", name=key, joint=key, kp="400", kv="8",
                      ctrllimited="true", ctrlrange="0 .04",
                      forcelimited="true", forcerange="-10 10")


class MuJoCoParallelGripper:
    """Bind an add_parallel_gripper hand without advancing the host world.

    Call update() after each physics step and reset() after each world reset.
    get_state() emulates encoders and tactile pads (pressure and local slip
    velocity). These estimates require comparable tactile sensing on hardware.
    Only get_contact() exposes simulator identities for environment diagnostics.

    blocked means contact prevented the requested closure, including a good
    pinch. holding requires 40 ms of simultaneous stationary contact and
    dropped requires 20 ms of contact loss without a target change. Confirm
    the object identity and lift height separately in the task evaluator.
    """

    def __init__(self, model, data, *, name="grip"):
        import mujoco as mj

        if data.model is not model:
            raise ValueError("gripper and data must share a model")
        self.model, self.data = model, data
        self._mj = mj
        keys = (name + "_a", name + "_b")
        self._pads = {model.geom(k).id: i for i, k in enumerate(keys)}
        self._act = [model.actuator(k).id for k in keys]
        joints = [model.joint(k).id for k in keys]
        self._q = model.jnt_qposadr[joints]
        self._v = model.jnt_dofadr[joints]
        self._jac = np.empty((2, 3, model.nv))
        self.reset()

    def reset(self):
        """Clear tactile history. The host owns initial qpos and actuator targets."""
        self._since = self._lost = None
        self._held = self._dropped = False
        self._time = None
        self._target = float(1 - self.data.ctrl[self._act].mean() / .04)

    def open(self):
        self.set_opening(1.)

    def close(self):
        self.set_opening(0.)

    def set_opening(self, value):
        """Command a normalized gap in [0, 1]. Repeated commands are idempotent."""
        value = float(value)
        if not 0 <= value <= 1:
            raise ValueError("opening must be in [0, 1]")
        if self._target != value:
            self.reset()
            self._target = value
        self.data.ctrl[self._act] = (1 - value) * .04

    def _tactile(self):
        m, d, mj = self.model, self.data, self._mj
        forces = [0., 0.]
        speeds = [0., 0.]
        contacts = {}
        wrench = np.empty(6)
        for i, c in enumerate(d.contact):
            pad, other = map(int, c.geom)
            if pad not in self._pads:
                pad, other = other, pad
            if pad not in self._pads or other in self._pads:
                continue
            mj.mj_contactForce(m, d, i, wrench)
            if wrench[0] <= 0:
                continue
            # Pad and contacting body point velocities in the contact frame.
            bodies = m.geom_bodyid[[pad, other]]
            for jac, body in zip(self._jac, bodies):
                mj.mj_jac(m, d, jac, None, c.pos, body)
            velocity = (self._jac[0] - self._jac[1]) @ d.qvel
            speed = np.linalg.norm(c.frame.reshape(3, 3)[1:] @ velocity)
            side = self._pads[pad]
            forces[side] += float(wrench[0])
            speeds[side] += float(speed * wrench[0])
            body = m.body(bodies[1])
            key = body.name or f"body_{body.id}"
            contacts.setdefault(key, [0., 0.])[side] += float(wrench[0])
        self._contacts = {k: tuple(v) for k, v in contacts.items()}
        # Pressure-weighted tangential speed suppresses noise at contact edges.
        slip = max(v / max(f, .05) for v, f in zip(speeds, forces))
        return forces, slip

    def update(self):
        t = self.data.time
        if self._time == t:
            return
        if self._time is not None and t < self._time:
            raise RuntimeError("call gripper.reset() after a scene reset")
        self._time = t
        forces, slip = self._tactile()
        width = float(np.clip(.08 - self.data.qpos[self._q].sum(), 0., .08))
        stalled = (width > .08 * self._target + .001
                   and np.max(np.abs(self.data.qvel[self._v])) < .005)
        bilateral = min(forces) > .05 and width > .001
        slipping = self._held and bilateral and slip > .01
        if bilateral and stalled and slip <= .01:
            self._since = t if self._since is None else self._since
        else:
            self._since = None
        holding = self._since is not None and t - self._since >= .04
        if holding:
            self._held = True
            self._dropped = False
        if self._held and not bilateral:
            self._lost = t if self._lost is None else self._lost
            if t - self._lost >= .02:
                self._dropped, self._held = True, False
        else:
            self._lost = None
        self._state = dict(opening=width / .08, width_m=width, target_opening=self._target,
                           contact_force=sum(forces), pad_forces_n=tuple(forces),
                           blocked=bool(stalled and max(forces) > .05), holding=holding,
                           slipping=slipping, dropped=self._dropped)

    def get_state(self):
        self.update()
        return self._state.copy()

    def get_contact(self):
        """Return diagnostic body names mapped to both measured pad loads in N."""
        self.update()
        return self._contacts.copy()

    def is_holding(self):
        return self.get_state()["holding"]

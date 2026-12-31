"""DAM_TRON2A lower body for the OEM grasper scene."""

import math
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

from .mobile import MOBILE_NAMES, MobileBase

# limxdynamics/tron2-robot-description 0b68a82, identical to V2.8.7.
DAM_SHA256 = "9c21f6847ab27e680707453fd649770c3ba6444be49a0d4b02215e0a3f3eceb4"


def _set_chassis_mass(chassis, target):
    """Sensitivity model: vary only the density of the fixed chassis casting."""
    if isinstance(target, bool) or not isinstance(target, (int, float)):
        raise TypeError("chassis_mass_kg must be a finite mass in kg")
    casting = chassis.find("inertial")
    other = math.fsum(
        float(i.get("mass")) for i in chassis.iter("inertial") if i is not casting
    )
    mass = target - other
    if not math.isfinite(mass) or mass <= 0:
        raise ValueError(
            "chassis_mass_kg must exceed the mass of the fixed-profile components"
        )
    ratio = mass / float(casting.get("mass"))
    diagonal = [float(i) * ratio for i in casting.get("diaginertia").split()]
    casting.set("mass", str(mass))
    casting.set("diaginertia", " ".join(map(str, diagonal)))


def attach_dam(tree, xml, *, chassis_mass_kg=None):
    """Replace only the fixed pedestal. Keep the OEM upper body, cameras and jaws."""
    path = Path(xml).resolve()
    raw = path.read_bytes()
    if sha256(raw).hexdigest() != DAM_SHA256:
        raise ValueError("expected the V2.8.7 DAM_TRON2A robot.xml")
    dam = ET.fromstring(raw)
    base = tree.find("worldbody/body[@name='base_Link']")
    source = dam.find("worldbody/body[@name='base_Link']")
    base.remove(base.find("body[@name='base_2_Link']"))
    base.remove(base.find("joint[@type='free']"))
    base.append(source.find("joint[@type='free']"))
    base.set("pos", "-0.16 0 " + source.get("pos").split()[2])
    platform = source.find("body[@name='lift_platform_Link']")
    if chassis_mass_kg is not None:
        _set_chassis_mass(
            platform.find(".//body[@name='chassis_Link']"), chassis_mass_kg
        )
    base.append(platform)
    # The grasper variant already accounts for the D455 in its 0.61 kg
    # pitch link. Add only the missing DAM housing, leaving calibrated
    # optics and the dynamic mass unchanged. Group 3 hides it from itself.
    camera = source.find(".//body[@name='d455_Link']")
    head = base.find(".//body[@name='head_pitch_Link']")
    ET.SubElement(
        head,
        "geom",
        {
            "name": "d455_housing",
            "mesh": "d455_Link",
            "class": "visual",
            "group": "3",
            "rgba": "0.12 0.15 0.19 1",
            "pos": camera.get("pos"),
            "quat": camera.get("quat"),
        },
    )
    meshes = {geom.get("mesh") for geom in platform.iter("geom")} | {"d455_Link"}
    for mesh in dam.findall("asset/mesh"):
        if mesh.get("name") in meshes:
            mesh.set("file", str(path.parents[1] / "meshes" / mesh.get("file")))
            tree.find("asset").append(mesh)
    for geom in platform.iter("geom"):
        if geom.get("class") != "visual":
            geom.set("rgba", "0 0 0 0")
    for motor in dam.findall("actuator/motor"):
        if motor.get("joint") in MOBILE_NAMES:
            tree.find("actuator").append(motor)


class DAMDrive:
    """Drive the free root through ground contact, never by writing its pose."""

    def __init__(self, tree, model, data):
        self.data = data
        joints = [model.joint(j).id for j in MOBILE_NAMES]
        self.qi = model.jnt_qposadr[joints]
        self.vi = model.jnt_dofadr[joints]
        self.act = [model.actuator(j.removesuffix("_Joint")).id for j in MOBILE_NAMES]
        self.start = model.jnt_qposadr[model.body("base_Link").jntadr[0]]
        self.controller = MobileBase(
            tree, model.actuator_ctrlrange[self.act], self.read
        )

    def read(self):
        d = self.data
        root = d.qpos[self.start : self.start + 7]
        return d.qpos[self.qi], d.qvel[self.vi], root[:3], root[3:]

    def apply(self):
        q, v, _, _ = self.read()
        self.data.ctrl[self.act] = self.controller.effort(
            q, v, self.data.model.opt.timestep
        )

    def sample(self):
        s = self.controller.state()
        return {
            "chassis_pose": s.chassis_pose.tolist(),
            "base_pose": s.base_pose.tolist(),
            "lift_m": s.lift,
            "steering_rad": s.steering.tolist(),
            "wheels_rad_s": s.wheel_speeds.tolist(),
            "effort": self.data.ctrl[self.act].tolist(),
        }

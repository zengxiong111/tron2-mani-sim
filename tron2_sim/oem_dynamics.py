"""Host-owned OEM DACH tabletop. The arm adapter and finger drives issue torques only."""

from xml.etree import ElementTree as ET

import numpy as np

from .adapters.mujoco import MuJoCoAdapter
from .backends.lab_model import weld_head
from .motion import finite_values
from .oem_gripper import (
    _ARMS,
    _OPEN_RAD,
    DEFAULT_ROOT,
    _compile,
    _initialize_linkages,
    _model_tree,
    measure_gripper,
)


def build_oem_scene(
    root=DEFAULT_ROOT,
    *,
    dam_xml=None,
    chassis_mass_kg=None,
    cabinet=None,
    mirror=False,
    head=(0.78, 0.0),
    openings=(1.0, 1.0),
):
    """Return (MuJoCoAdapter, OEMGrippers) for a fixed or DAM base and a free 40 mm cube.

    Set initial arm joints through the adapter. Run mj_forward after setup.
    Call grippers.apply() once immediately before each 1 ms host physics step.
    """
    if chassis_mass_kg is not None and dam_xml is None:
        raise ValueError("chassis_mass_kg requires DAM")
    import mujoco as mj

    pitch, yaw = finite_values(head, 2, "head")
    gaps = finite_values(openings, 2, "openings")
    if not all(0 <= x <= 1 for x in gaps):
        raise ValueError("openings must be in [0, 1]")
    tree = _model_tree(root, cameras=True, tabletop=True, dam_xml=dam_xml)
    world = tree.find("worldbody")
    base = world.find("body[@name='base_Link']")
    if dam_xml is None:
        base.remove(base.find("joint[@type='free']"))
    else:
        from .oem_mobile import attach_dam

        attach_dam(tree, dam_xml, chassis_mass_kg=chassis_mass_kg)
    # Preserve the two overlapping shoulder socket exclusions after fixing the base.
    pads = []
    for side in _ARMS.values():
        ET.SubElement(
            tree.find("contact"),
            "exclude",
            body1="base_Link",
            body2=f"proximal_pitch_{side}_Link",
        )
        for finger in ("left", "right"):
            name = f"grasper_{side}_jaw_{finger}_Link"
            pad = base.find(f".//body[@name='{name}']/geom[@class='collision']")
            pad.set("name", name)
            pads.append(pad)
    weld_head(tree)
    base.find(".//body[@name='head_pitch_Link']").set("axisangle", f"0 1 0 {pitch}")
    base.find(".//body[@name='head_yaw_Link']").set("axisangle", f"0 0 1 {yaw}")
    red = world.find("geom[@name='red_block']")
    if mirror:
        blue = world.find("geom[@name='blue_block']")
        red.attrib["pos"], blue.attrib["pos"] = blue.get("pos"), red.get("pos")
    world.remove(red)
    cube = ET.SubElement(world, "body", name="red_block", pos=red.attrib.pop("pos"))
    ET.SubElement(cube, "freejoint", name="red_block")
    # A finite contact patch provides torsional friction as well as sliding friction.
    red.attrib.update(mass=".05", condim="4")
    cube.append(red)
    tree.find("option").attrib.update(
        cone="elliptic", impratio="10", integrator="implicitfast"
    )
    for geom in [red, world.find("geom[@name='table']"), *pads]:
        geom.attrib.update(margin="0", solref=".003 1", friction="1.0 .005 .0001")
    if cabinet is not None:
        cabinet.install(world, cube, red)
    model = _compile(tree, cameras=True)
    data = mj.MjData(model)
    adapter = MuJoCoAdapter(model, data, fixed_head=(pitch, yaw))
    _initialize_linkages(model, data, gaps)
    if dam_xml is not None:
        from .oem_mobile import DAMDrive

        adapter.drive = DAMDrive(tree, model, data)
    return adapter, OEMGrippers(model, data)


class OEMGrippers:
    """Speed-limited PD on each OEM drive.

    At speed 50, a full stroke takes 0.30 s at the reference. Force 100
    permits the OEM 2 N m drive limit. Both scales are simulation assumptions.
    """

    def __init__(self, model, data):
        self.model, self.data = model, data
        self._motors = {}
        self._pads = {}
        for arm, side in _ARMS.items():
            for finger, i in (("left", 0), ("right", 1)):
                self._pads[model.body(f"grasper_{side}_jaw_{finger}_Link").id] = (
                    arm,
                    i,
                )
            self._motors[arm] = (
                data.joint(f"grasper_{side}_drive_Joint"),
                data.actuator(f"grasper_{side}_drive_Joint_ctrl"),
                data.joint(f"grasper_base_{side}_Joint"),
                data.actuator(f"grasper_base_{side}_Joint_ctrl"),
            )
        self._target = model.body("red_block").id
        # The fixed base, floor, table and blue block all share the world
        # weld id, so classify robot bodies by ancestry instead.
        self._robot = np.zeros(model.nbody, dtype=bool)
        self._robot[model.body("base_Link").id] = True
        for child in range(1, model.nbody):
            self._robot[child] |= self._robot[model.body_parentid[child]]
        self.reset()

    def reset(self):
        self._reference = {
            arm: float(drive.qpos[0]) for arm, (drive, *_) in self._motors.items()
        }
        self._commands = {
            arm: (value / _OPEN_RAD, 50, 50) for arm, value in self._reference.items()
        }

    def command(self, arm, opening, *, speed=50, force=50):
        (opening,) = finite_values([opening], 1, "opening")
        if arm not in _ARMS or not 0 <= opening <= 1:
            raise ValueError("expected left/right and normalized opening")
        if any(type(v) is not int or not 0 <= v <= 100 for v in (speed, force)):
            raise ValueError("speed and force must be integers in [0, 100]")
        self._commands[arm] = (opening, speed, force)

    def apply(self):
        """Write only grasper motor controls. Never advance or reposition the world."""
        for arm, (drive, motor, base, mount) in self._motors.items():
            goal, speed, force = self._commands[arm]
            delta = _OPEN_RAD * (speed / 50.0) * self.model.opt.timestep / 0.30
            self._reference[arm] += np.clip(
                _OPEN_RAD * goal - self._reference[arm], -delta, delta
            )
            tau = 12 * (self._reference[arm] - drive.qpos[0]) - 0.18 * drive.qvel[0]
            motor.ctrl[0] = np.clip(tau, -0.02 * force, 0.02 * force)
            mount.ctrl[0] = np.clip(
                -40 * base.qpos[0] - 0.3 * base.qvel[0], -20.0, 20.0
            )

    def pad_forces_n(self, arm):
        """Left and right jaw loads against the red cube, for evaluation only."""
        return self._pad_loads(arm)[0]

    def _pad_loads(self, arm):
        import mujoco as mj

        if arm not in _ARMS:
            raise ValueError("expected left or right")
        forces = [0.0, 0.0]
        touching = set()
        wrench = np.empty(6)
        for index, contact in enumerate(self.data.contact):
            pad, other = self.model.geom_bodyid[contact.geom]
            if pad not in self._pads:
                pad, other = other, pad
            if pad not in self._pads or self._pads[pad][0] != arm or self._robot[other]:
                continue
            mj.mj_contactForce(self.model, self.data, index, wrench)
            if wrench[0] > 0:
                finger = self._pads[pad][1]
                touching.add(finger)
                if other == self._target:
                    forces[finger] += float(wrench[0])
        return tuple(forces), len(touching)

    def state(self, arm):
        """Encoder/geometry plus red-cube contact diagnostics for the evaluator."""
        state = measure_gripper(self.data, arm)
        goal, speed, force = self._commands[arm]
        forces, count = self._pad_loads(arm)
        state.update(
            requested_opening=goal,
            speed=speed,
            force=force,
            pad_forces_n=forces,
            contacts=count,
            holding=False if goal == 1.0 else None,
        )
        return state

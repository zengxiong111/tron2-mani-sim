"""Isaac Sim 5.1 fixed-base PhysX plant using the official MJCF joints."""

import atexit
import os
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET

import numpy as np
from isaacsim import SimulationApp

from ..client import JointState
from ..protocol import NAMES


def fixed_robot_xml(original, output):
    tree = ET.parse(original)
    root = tree.getroot()
    root.find("compiler").set("meshdir", os.path.relpath(original.parent.parent / "meshes", output.parent))
    world = root.find("worldbody")
    base = world.find("body[@name='base_Link']")
    for child in list(world):
        if child is not base:
            world.remove(child)
    base.set("pos", "0 0 0")
    for child in list(base):
        if child.tag == "joint" and child.get("type") == "free":
            base.remove(child)
    sensors = root.find("sensor")
    if sensors is not None:
        root.remove(sensors)
    tree.write(output, encoding="utf-8", xml_declaration=True)


class IsaacPlant:
    engine = "Isaac Sim / PhysX"
    version = "5.1.0"
    dt = 0.001
    warning_count = None

    def __init__(self, xml):
        xml = Path(xml).resolve()
        root = ET.parse(xml).getroot()
        motors = {x.get("joint"): x for x in root.findall("actuator/motor")}
        if len(motors) != 16 or set(motors) != set(NAMES):
            raise ValueError("expected the 16 official motor commands")
        self.limits = np.array([[float(v) for v in motors[name].get("ctrlrange").split()] for name in NAMES])
        self.app = SimulationApp({"headless": True, "disable_viewport_updates": True})
        atexit.register(self.close)
        self.temp = tempfile.TemporaryDirectory(prefix="tron2-isaac-", dir=Path.cwd())

        import omni.kit.commands
        import omni.usd
        from pxr import UsdPhysics, UsdGeom
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.asset.importer.mjcf")
        self.app.update()
        self.world = World(
            physics_dt=self.dt, rendering_dt=0.02, stage_units_in_meters=1.0,
            backend="numpy", device="cpu",
        )
        stage = omni.usd.get_context().get_stage()
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
        derivative = Path(self.temp.name) / "fixed_robot.xml"
        fixed_robot_xml(xml, derivative)
        ok, cfg = omni.kit.commands.execute("MJCFCreateImportConfig")
        if not ok:
            raise RuntimeError("Isaac MJCF configuration failed")
        cfg.set_fix_base(True)
        cfg.set_import_inertia_tensor(True)
        cfg.set_create_physics_scene(False)
        cfg.set_self_collision(False)
        cfg.set_import_sites(False)
        cfg.set_default_drive_strength(0.0)
        imported, _ = omni.kit.commands.execute(
            "MJCFCreateAsset", mjcf_path=str(derivative), import_config=cfg, prim_path="/World/TRON2"
        )
        if not imported:
            raise RuntimeError("Isaac MJCF import failed")
        roots = [str(p.GetPath()) for p in stage.Traverse()
                 if p.HasAPI(UsdPhysics.ArticulationRootAPI) and "/base_Link/" in str(p.GetPath())]
        if len(roots) != 1:
            raise RuntimeError(f"expected one robot articulation, found {roots}")
        self.robot = self.world.scene.add(SingleArticulation(prim_path=roots[0], name="tron2"))
        self.world.reset()
        names = self.robot.dof_names
        if len(names) != 16 or set(names) != set(NAMES):
            raise RuntimeError(f"unexpected DOFs: {names}")
        self.indices = np.array([names.index(name) for name in NAMES], dtype=np.int32)
        self.robot.get_articulation_controller().set_gains(kps=np.zeros(16), kds=np.zeros(16))
        q = np.zeros(16)
        q[[3, 10]] = [-0.065, -0.050]
        self.qvel = np.zeros(16)
        self.qacc = np.zeros(16)
        self.qeffort = np.zeros(16)
        self.time = 0.0
        self.robot.set_joint_positions(q, joint_indices=self.indices)
        self.robot.set_joint_velocities(self.qvel, joint_indices=self.indices)
        self.qpos = self.robot.get_joint_positions(joint_indices=self.indices).astype(float)
        print("ISAAC_PLANT_READY", roots[0], names, flush=True)

    def state(self):
        return JointState(self.qpos, self.qvel, self.qacc, self.qeffort)

    def step(self, effort, external):
        self.robot.set_joint_efforts(effort + external, joint_indices=self.indices)
        self.world.step(render=False)
        qvel = self.robot.get_joint_velocities(joint_indices=self.indices).astype(float)
        self.qacc = (qvel - self.qvel) / self.dt
        self.qvel = qvel
        self.qpos = self.robot.get_joint_positions(joint_indices=self.indices).astype(float)
        self.qeffort = effort.copy()
        self.time += self.dt
        if not np.all(np.isfinite(np.concatenate(self.state().arrays()))):
            raise RuntimeError("Isaac Sim non-finite state")

    def close(self):
        if self.app is not None:
            atexit.unregister(self.close)
            app, self.app = self.app, None
            app.close()
            self.temp.cleanup()

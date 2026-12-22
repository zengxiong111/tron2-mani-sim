"""Run the external-host acceptance scenario with Isaac Sim 5.1 and PhysX."""

from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
import os
import tempfile
from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim.adapters import IsaacAdapter
from tron2_sim.backends.isaac import robot_xml, robot_articulation
from tron2_sim.protocol import NAMES
from tron2_sim.reset import arm_limits
from .embedded_common import MARKER, FINGERS, FINGER_TAU, add_fingers, arguments, run, weld_head


class Host:
    engine = "Isaac Sim / PhysX"

    def __init__(self, app, xml, tmp, *, fixed_head=False):
        import omni.kit.commands
        import omni.usd
        from pxr import UsdGeom, UsdPhysics
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import VisualCuboid
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.extensions import enable_extension

        try:
            self.version = version("isaacsim")
        except PackageNotFoundError:
            self.version = "unknown (target 5.1.0)"

        source = tmp / "robot.xml"
        robot_xml(xml, source, mobile=False)
        tree = ET.parse(source)
        root = tree.getroot()
        if root.find("compiler").get("angle") != "radian":
            raise ValueError("expected the prepared DACH model with radian ranges")
        add_fingers(root)
        motors = {x.get("joint"): x.get("ctrlrange").split() for x in root.findall("actuator/motor")}
        joints = {x.get("name"): x.get("range").split() for x in root.findall("worldbody//joint")}
        limits, speeds = arm_limits([joints[k] for k in NAMES], xml)
        channels = NAMES
        if fixed_head:
            weld_head(root)
            channels = NAMES[:14]
            limits = limits[:14]
            speeds = speeds[:14] if speeds is not None else None
        tree.write(source, encoding="utf-8", xml_declaration=True)

        enable_extension("isaacsim.asset.importer.mjcf")
        app.update()
        self.world = World(physics_dt=0.001, rendering_dt=0.02, stage_units_in_meters=1.0,
                           backend="numpy", device="cpu")
        stage = omni.usd.get_context().get_stage()
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
        ok, cfg = omni.kit.commands.execute("MJCFCreateImportConfig")
        if not ok:
            raise RuntimeError("MJCFCreateImportConfig failed")
        cfg.set_fix_base(True)
        cfg.set_import_inertia_tensor(True)
        cfg.set_create_physics_scene(False)
        cfg.set_self_collision(False)
        cfg.set_import_sites(False)
        cfg.set_default_drive_strength(0.0)
        ok, _ = omni.kit.commands.execute("MJCFCreateAsset", mjcf_path=str(source),
                                          import_config=cfg, prim_path="/World/TRON2")
        if not ok:
            raise RuntimeError("MJCFCreateAsset failed")
        path = robot_articulation(str(p.GetPath()) for p in stage.Traverse()
                                  if p.HasAPI(UsdPhysics.ArticulationRootAPI))
        self.robot = self.world.scene.add(SingleArticulation(prim_path=path, name="tron2"))
        self.target = self.world.scene.add(VisualCuboid(prim_path="/World/Target", name="target",
                                                       position=np.array([1., 0., 0.2]), size=0.04))
        self.world.reset()
        self.target.set_world_pose(position=MARKER)
        self.fingers = np.array([self.robot.dof_names.index(k) for k in FINGERS], dtype=np.int32)
        # The host chooses explicit effort mode on both arms and the fingers.
        zeros = np.zeros(len(self.robot.dof_names))
        self.robot.get_articulation_controller().set_gains(kps=zeros.copy(), kds=zeros.copy())
        self.adapter = IsaacAdapter(self.robot, dt=self.world.get_physics_dt(),
                                    fixed_head=(0., 0.) if fixed_head else None,
                                    limits=[motors[k] for k in channels], joint_limits=limits,
                                    velocity_limits=speeds, meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage))

    @property
    def steps(self):
        return int(self.world.current_time_step_index)

    @property
    def time(self):
        return self.steps * self.adapter.dt

    def marker(self):
        return self.target.get_world_pose()[0]

    def control_fingers(self):
        self.robot.set_joint_efforts(FINGER_TAU, joint_indices=self.fingers)

    def gripper_efforts(self):
        return self.robot.get_applied_joint_efforts(joint_indices=self.fingers)

    def step(self):
        if not np.allclose(self.gripper_efforts(), FINGER_TAU):
            raise RuntimeError("controller overwrote gripper commands")
        self.world.step(render=False)


def main():
    args = arguments("isaac")
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True, "limit_cpu_threads": int(os.getenv("TRON2_ISAAC_THREADS", "4"))})
    try:
        with tempfile.TemporaryDirectory(prefix="tron2-isaac-", dir=Path.cwd()) as tmp:
            run(Host(app, args.xml.resolve(), Path(tmp), fixed_head=args.fixed_head), args.out)
    except Exception:
        import traceback
        import omni.kit.app
        traceback.print_exc()
        omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()

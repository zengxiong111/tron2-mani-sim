"""Isaac Sim 5.1 PhysX plant using the official DACH and DAM MJCF joints."""

import atexit
import os
import shutil
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET

import numpy as np

from . import motor_order
from ..client import JointState
from ..mobile import MobileBase
from ..protocol import NAMES
from ..reset import arm_limits, validate_initial


def robot_articulation(paths):
    """Select the imported robot, excluding the MJCF importer's worldBody root."""
    base = "/World/TRON2/base_Link"
    roots = [path for path in paths if path == base or path.startswith(base + "/")]
    if len(roots) != 1:
        raise RuntimeError(f"expected one robot articulation under {base}, found {roots}")
    return roots[0]


def robot_xml(original, output, *, mobile):
    tree = ET.parse(original)
    root = tree.getroot()
    compiler = root.find("compiler")
    meshes = (original.parent / compiler.get("meshdir", ".")).resolve()
    # Kit's MJCF converter creates and removes <mesh>_tmp/*.tmp.usd
    # beside each input mesh. Never let concurrent imports share that path.
    private = output.parent / "import_meshes"
    for asset in root.findall("asset/mesh[@file]"):
        source = (meshes / asset.get("file")).resolve()
        local = private / source.relative_to(meshes)
        local.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, local)
        asset.set("file", str(local.relative_to(private)))
    compiler.set("meshdir", private.name)
    world = root.find("worldbody")
    base = world.find("body[@name='base_Link']")
    for child in list(world):
        if child is not base:
            world.remove(child)
    if not mobile:
        base.set("pos", "0 0 0")
        for child in base.findall("joint[@type='free']"):
            base.remove(child)
    elif base.find("joint[@type='free']") is None:
        raise ValueError("DAM requires a floating base_Link")
    sensors = root.find("sensor")
    if sensors is not None:
        root.remove(sensors)
    tree.write(output, encoding="utf-8", xml_declaration=True)


class IsaacPlant:
    engine = "Isaac Sim / PhysX"
    version = "5.1.0"
    dt = 0.001
    warning_count = None

    def __init__(self, xml, *, model=None, soft_reset=False):
        xml = Path(xml).resolve()
        root = ET.parse(xml).getroot()
        joints = [x.get("joint") for x in root.findall("actuator/motor")]
        model, order = motor_order(joints, model)
        self.variant = model.upper() + "_TRON2A"
        motors = {x.get("joint"): x for x in root.findall("actuator/motor")}
        limits = np.array([motors[name].get("ctrlrange").split() for name in order], dtype=float)
        self.limits = limits[:len(NAMES)]
        ranges = {j.get("name"): j.get("range") for j in root.findall(".//worldbody//joint")}
        if root.find("compiler").get("angle", "degree") != "radian":
            raise ValueError("expected joint ranges in radians")
        self.joint_limits, self.velocity_limits = arm_limits([ranges[k].split() for k in NAMES], xml)
        mobile = model == "dam"
        if soft_reset and mobile:
            raise ValueError("soft reset is limited to fixed-base DACH control trials")
        self.soft_reset = soft_reset
        self.mobile = MobileBase(root, limits[len(NAMES):], self._mobile_state) if mobile else None

        from isaacsim import SimulationApp

        threads = int(os.getenv("TRON2_ISAAC_THREADS", "4"))
        if threads < 1:
            raise ValueError("TRON2_ISAAC_THREADS must be positive")
        config = {"headless": True, "disable_viewport_updates": True, "limit_cpu_threads": threads}
        if "TRON2_ISAAC_GPU" in os.environ:
            config.update(active_gpu=int(os.environ["TRON2_ISAAC_GPU"]), multi_gpu=False)
        self.app = SimulationApp(config)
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
        if mobile:
            # Use DAM's sliding friction on a non-bouncing floor. The default
            # ground and TGS produced wheel-speed spikes on the parked chassis.
            self.world.get_physics_context().set_solver_type("PGS")
            self.world.scene.add_default_ground_plane(
                static_friction=1.0, dynamic_friction=1.0, restitution=0.0,
            )
        derivative = Path(self.temp.name) / "robot.xml"
        robot_xml(xml, derivative, mobile=mobile)
        ok, cfg = omni.kit.commands.execute("MJCFCreateImportConfig")
        if not ok:
            raise RuntimeError("Isaac MJCF configuration failed")
        cfg.set_fix_base(not mobile)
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
        root_path = robot_articulation(
            str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)
        )
        self.robot = self.world.scene.add(SingleArticulation(prim_path=root_path, name="tron2"))
        self.world.reset()
        names = self.robot.dof_names
        if len(names) != len(order) or set(names) != set(order):
            raise RuntimeError(f"unexpected DOFs: {names}")
        self.indices = np.array([names.index(name) for name in order], dtype=np.int32)
        if mobile:
            base = root.find("worldbody/body[@name='base_Link']")
            self._initial_xyz = np.fromstring(base.get("pos"), sep=" ")
        self._initialize_state()
        print("ISAAC_PLANT_READY", root_path, names, flush=True)

    def reset(self, *, initial=None):
        """Reset the existing World without importing another stage or starting Kit again."""
        validate_initial(self, initial)
        # The initial World.reset() in __init__ creates the physics view.
        # For the dedicated DACH benchmark we can reuse that view, avoiding
        # a second stop/play and a concurrent RTX setup during activation.
        self.world.reset(soft=self.soft_reset and self.world.is_playing())
        self._initialize_state(initial)

    def _initialize_state(self, initial=None):
        if self.mobile is not None:
            self.mobile.reset()
            self.robot.set_solver_velocity_iteration_count(4)
            self.robot.set_world_pose(position=self._initial_xyz, orientation=np.array([1., 0., 0., 0.]))
            self.robot.set_linear_velocity(np.zeros(3))
            self.robot.set_angular_velocity(np.zeros(3))
        q = np.zeros(len(self.indices))
        self.robot.get_articulation_controller().set_gains(kps=q.copy(), kds=q.copy())
        self.robot.set_joint_efforts(q.copy(), joint_indices=self.indices)
        if initial is None:
            q[[3, 10]] = [-0.065, -0.050]
        else:
            q[:14] = initial.arm_q
            if initial.head_q is not None:
                q[14:16] = initial.head_q
        self.qvel = np.zeros_like(q)
        self.qacc = np.zeros_like(q)
        self.qeffort = np.zeros(len(NAMES))
        self.time = 0.0
        self.robot.set_joint_positions(q, joint_indices=self.indices)
        self.robot.set_joint_velocities(self.qvel, joint_indices=self.indices)
        self.qpos = self.robot.get_joint_positions(joint_indices=self.indices).astype(float)

    def state(self):
        n = len(NAMES)
        return JointState(self.qpos[:n], self.qvel[:n], self.qacc[:n], self.qeffort)

    def _mobile_state(self):
        n = len(NAMES)
        return self.qpos[n:], self.qvel[n:], *self.robot.get_world_pose()

    def step(self, effort, external):
        torques = effort + external
        if self.mobile is not None:
            n = len(NAMES)
            extra = self.mobile.effort(self.qpos[n:], self.qvel[n:], self.dt)
            torques = np.concatenate((torques, extra))
        self.robot.set_joint_efforts(torques, joint_indices=self.indices)
        self.world.step(render=False)
        qvel = self.robot.get_joint_velocities(joint_indices=self.indices).astype(float)
        self.qacc = (qvel - self.qvel) / self.dt
        self.qvel = qvel
        self.qpos = self.robot.get_joint_positions(joint_indices=self.indices).astype(float)
        self.qeffort = effort.copy()
        self.time += self.dt
        if not np.all(np.isfinite(np.concatenate((self.qpos, self.qvel, self.qacc, torques)))):
            raise RuntimeError("Isaac Sim non-finite state")

    def close(self):
        if self.app is not None:
            atexit.unregister(self.close)
            app, self.app = self.app, None
            try:
                if hasattr(self, "temp"):
                    self.temp.cleanup()
            finally:
                app.close()

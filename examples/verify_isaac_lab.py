"""Run the stock DACH controller in one headless Isaac Lab 2.x scene.

From an Isaac Lab Python environment with the prepared QEMU guest and MJCF,
run `python -m examples.verify_isaac_lab --out results/lab`. CPU PhysX is the
default. This test exercises the native scene loop and two independent finger
targets. It does not load a RoboDojo task or measure a grasp reward.
"""

import argparse
from importlib.metadata import PackageNotFoundError, version
import json
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim import HostTiming, IsaacLabAdapter, JointTrajectory, NAMES, ResetSpec, VMPool
from tron2_sim.backends import MODEL_XML
from tron2_sim.backends.isaac import robot_xml
from tron2_sim.reset import arm_limits
from .embedded_common import FINGERS, add_fingers, weld_head
from .embedded_isaac_lab import run_episode


def _model(xml, source, fixed_head):
    robot_xml(xml, source, mobile=False)
    tree = ET.parse(source)
    root = tree.getroot()
    if root.find("compiler").get("angle") != "radian":
        raise ValueError("expected joint limits in radians")
    joints = {e.get("name"): e.get("range").split() for e in root.findall("worldbody//joint")}
    position, speed = arm_limits([joints[k] for k in NAMES], xml)
    motors = {e.get("joint"): e.get("ctrlrange").split() for e in root.findall("actuator/motor")}
    names = NAMES[:14] if fixed_head else NAMES
    effort = np.array([motors[k] for k in names], dtype=float)
    if fixed_head:
        weld_head(root)
    add_fingers(root)
    tree.write(source, encoding="utf-8", xml_declaration=True)
    return names, position[:len(names)], None if speed is None else speed[:len(names)], effort


ANCHOR = "/joints/rootJoint_base_Link"


def _import_dach(source, prim_path, translation, orientation):
    import omni.kit.commands
    import omni.usd
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    tree = ET.parse(source)
    base = tree.find("worldbody/body[@name='base_Link']")
    base.set("pos", " ".join(map(str, translation)))
    base.set("quat", " ".join(map(str, orientation)))
    tree.write(source, encoding="utf-8", xml_declaration=True)
    ok, importer = omni.kit.commands.execute("MJCFCreateImportConfig")
    if not ok:
        raise RuntimeError("MJCFCreateImportConfig failed")
    importer.set_fix_base(True)
    importer.set_import_inertia_tensor(True)
    importer.set_create_physics_scene(False)
    importer.set_self_collision(False)
    importer.set_import_sites(False)
    importer.set_default_drive_strength(0.)
    ok, _ = omni.kit.commands.execute("MJCFCreateAsset", mjcf_path=str(source),
                                      import_config=importer, prim_path=prim_path)
    if not ok or not stage.GetPrimAtPath(prim_path + "/base_Link").IsValid():
        raise RuntimeError("DACH MJCF import failed")
    # The importer puts the base link at the fixture transform but
    # authors the world side of its weld at the origin.
    anchor = UsdPhysics.FixedJoint.Get(stage, prim_path + ANCHOR)
    if not anchor or not anchor.GetBody1Rel().GetTargets():
        raise RuntimeError("missing DACH world anchor")
    anchor.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, translation)))
    anchor.CreateLocalRot0Attr().Set(Gf.Quatf(*map(float, orientation)))
    # Include the world joint in the articulation. A root API on the
    # rigid link alone leaves a floating base with an external constraint.
    body = stage.GetPrimAtPath(anchor.GetBody1Rel().GetTargets()[0])
    body.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    body.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
    UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
    PhysxSchema.PhysxArticulationAPI.Apply(anchor.GetPrim()).CreateEnabledSelfCollisionsAttr(False)
    return stage.GetPrimAtPath(prim_path)


def _scene(app, source, names, effort):
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import Articulation, ArticulationCfg
    from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
    from isaacsim.core.utils.extensions import enable_extension

    enable_extension("isaacsim.asset.importer.mjcf")
    app.update()
    scene = InteractiveScene(InteractiveSceneCfg(num_envs=1, env_spacing=1., replicate_physics=False))
    _import_dach(source, "/World/TRON2", (0., 0., 0.), (1., 0., 0., 0.))
    drives = {
        "controller": ImplicitActuatorCfg(joint_names_expr=list(names), stiffness=0., damping=0.,
                                          effort_limit_sim=dict(zip(names, abs(effort).max(axis=1).tolist()))),
        "fingers": ImplicitActuatorCfg(joint_names_expr=list(FINGERS), stiffness=4., damping=.2,
                                       effort_limit_sim=1.),
    }
    scene.articulations["robot"] = Articulation(ArticulationCfg(
        prim_path="/World/TRON2", articulation_root_prim_path=ANCHOR, spawn=None, actuators=drives))
    return scene


class _CheckedScene:
    """Check Lab's actuator output buffers immediately after each scene flush."""

    def __init__(self, scene, adapter, fingers):
        self.scene = scene
        self.adapter = adapter
        self.fingers = fingers
        self.flushes = 0
        self.peak = np.zeros(2)

    def finger_targets(self, frame):
        self.desired = (.005, -.005) if frame.step_id < 1500 else (-.005, .005)
        return self.desired

    def write_data_to_sim(self):
        import torch

        self.scene.write_data_to_sim()
        self.adapter.verify_efforts()
        data = self.adapter.articulation.data
        ids = self.adapter.indices.tolist()
        applied = data.applied_torque[0, ids]
        # Implicit actuators estimate applied effort. With zero gains this
        # must equal the staged feedforward command, including its sign.
        if not torch.equal(applied, data.joint_effort_target[0, ids]):
            raise RuntimeError("Lab altered the commanded controller effort")
        targets = data.joint_pos_target[0, self.fingers]
        if not torch.equal(targets, targets.new_tensor(self.desired)):
            raise RuntimeError("controller overwrote a host finger target")
        peak = applied[:14].reshape(2, 7).abs().amax(dim=1).cpu().numpy()
        self.peak = np.maximum(self.peak, peak)
        self.flushes += 1

    def update(self, dt):
        self.scene.update(dt)


def _validate(log, steps, target):
    if (log["host_steps"] != steps or log["flushes"] != steps or log["final"]["step_id"] != steps
            or abs(log["sim_s"] - steps * .001) > 1e-7):
        raise RuntimeError("expected one scene flush and one 1 ms host step per feedback sample")
    if log["final"]["command_seq"] <= log["initial"]["command_seq"]:
        raise RuntimeError("stock controller command stream did not advance")
    if log["motion"]["status"] != "reached" or log["motion"]["published_frames"] < 2:
        raise RuntimeError(f"dual-arm trajectory did not complete: {log['motion']['status']}")
    peak = np.asarray(log["peak_arm_effort_nm"])
    if not np.isfinite(peak).all() or np.any(peak <= 0):
        raise RuntimeError("expected nonzero effort on both arms")
    error = np.abs(np.subtract(log["final"]["q"][:14], target))
    log["max_final_error_rad"] = float(np.max(error))
    if not np.isfinite(error).all() or error.max() > .01:
        raise RuntimeError("final arm error exceeds 0.01 rad")


def _trial(app, args, source, log):
    from isaaclab.sim import SimulationCfg, SimulationContext

    names, position, speed, effort = _model(args.xml.resolve(), source, args.fixed_head)
    timing = HostTiming(mode="realtime")
    sim = SimulationContext(SimulationCfg(dt=timing.dt, device=args.device, render_interval=40))
    scene = _scene(app, source, names, effort)
    sim.reset()
    scene.reset()
    sim.render()
    robot = scene["robot"]
    if not robot.is_fixed_base:
        raise RuntimeError("DACH must be a fixed-base articulation")
    log["fixed_base"] = True
    adapter = IsaacLabAdapter(robot, env_ids=[0], dt=sim.get_physics_dt(), joint_limits=position,
                              effort_limits=effort, velocity_limits=speed,
                              fixed_head=(0., 0.) if args.fixed_head else None,
                              clock=lambda: sim.current_time_step_index * timing.dt)
    fingers = [robot.joint_names.index(k) for k in FINGERS]
    checked = _CheckedScene(scene, adapter, fingers)
    start = np.zeros(14)
    start[[3, 10]] = [-.10, -.08]
    target = start.copy()
    target[[3, 10]] -= [.06, .05]
    path = JointTrajectory.rest_to_rest(start, target, 1.2)
    handle = None

    def action(runtime, frame):
        nonlocal handle
        if frame.step_id == 0:
            log["initial"] = frame.to_dict()
            np.testing.assert_allclose(frame.q[:14], start, atol=1e-5, rtol=0)
        if frame.step_id == 200:
            handle = runtime.submit_trajectory(path, observed=frame)

    steps = 3000
    log.update(device=str(sim.device), controlled=names, target_q=target.tolist(), dt_s=sim.get_physics_dt())
    with VMPool() as pool:
        run = run_episode(pool, sim, checked, adapter, steps=steps, initial=ResetSpec(arm_q=start),
                          action=action, timing=timing, gripper_joint_ids=fingers,
                          gripper_positions=checked.finger_targets)
    log.update(host_steps=int(sim.current_time_step_index - run["start_step"]), flushes=checked.flushes,
               peak_arm_effort_nm=checked.peak.tolist(), render_calls=len(run["renders"]),
               final=run["final"], health=run["health"], wall_s=run["wall_s"], sim_s=run["sim_s"])
    if handle is None or not handle.done():
        raise RuntimeError("missing terminal trajectory result")
    log["motion"] = handle.result().to_dict()
    _validate(log, steps, target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/lab"))
    parser.add_argument("--xml", type=Path, default=MODEL_XML["dach"])
    parser.add_argument("--fixed-head", action="store_true")
    parser.add_argument("--device", default="cpu", help="PhysX device, e.g. cpu or cuda:0")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    report = args.out / "result.json"
    log = dict(status="running", engine="Isaac Lab / PhysX", fixed_head=args.fixed_head)
    report.write_text(json.dumps(log) + "\n")
    app = None
    try:
        from isaaclab.app import AppLauncher

        for package in ("isaaclab", "isaacsim", "torch"):
            try:
                log[package] = version(package)
            except PackageNotFoundError:
                log[package] = "unknown"
        launcher = AppLauncher(headless=True, device=args.device)
        app = launcher.app
        from isaaclab.sim import SimulationContext

        with tempfile.TemporaryDirectory(prefix="tron2-lab-", dir=Path.cwd()) as tmp:
            try:
                _trial(app, args, Path(tmp) / "robot.xml", log)
            finally:
                # Release Lab's callbacks before Kit stops the timeline and
                # destroys the stage. Keep the application as shutdown owner.
                sim = SimulationContext.instance()
                if sim is not None:
                    sim.clear_all_callbacks()
                    SimulationContext.clear_instance()
        log["status"] = "passed"
        print("ISAAC_LAB_PASS", report, flush=True)
    except Exception as exc:
        log.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        if app is not None:
            import omni.kit.app
            import traceback
            traceback.print_exc()
            omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        report.write_text(json.dumps(log, indent=2, allow_nan=False) + "\n")
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()

"""Mani-Sim Arm guest and a floating DAM articulation in Isaac Sim 5.1.

Run from the asset directory. The remote command loop never sets generalized
coordinates after reset and the puck is a free, unactuated rigid body.
"""

import json
import math
import os
import socket
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim import NAMES, JointTrajectory, ResetSpec, VMPool, WristLimit
from tron2_sim.adapters.base import MappedAdapter
from tron2_sim.cabinet import Cabinet
from tron2_sim.mobile import MOBILE_NAMES, MobileBase
from tron2_sim.oem_runtime import PREPARE
from tron2_sim.reset import arm_limits
from tron2_sim.results import CompletionPolicy

JAWS = tuple(f"grasper_{s}_jaw_{j}" for s in ("L", "R") for j in ("left", "right"))
ARMS = ("left", "right")
STROKE = 0.035127666
ROOT = "/World/Robot"
PUCK = "/World/Rack/Puck"


def pose(x):
    return np.r_[x[:3], x[6], x[3:6]].tolist()


class Plant(MappedAdapter):
    def __init__(self, world, runtime):
        from omni.physics import tensors

        self.world = world
        self.sim = tensors.create_simulation_view("numpy")
        self.robot = self.sim.create_articulation_view(ROOT + "/base_Link")
        self.puck = self.sim.create_rigid_body_view(PUCK)
        assert self.robot.count == self.puck.count == 1
        names = list(self.robot.shared_metatype.dof_names)
        print("DOFS", names, flush=True)
        super().__init__(names, 0.001, None, (0.78, 0.0))
        self.ids = np.array([0], np.int32)
        self.mi = [names.index(n) for n in MOBILE_NAMES]
        self.gi = [names.index(n + "_Joint") for n in JAWS]
        self.tau = np.zeros((1, len(names)), np.float32)
        self.q = np.zeros(len(names))
        self.v = np.zeros(len(names))
        self.acc = np.zeros(len(names))
        self.command = np.ones(2)
        self.ref = np.full(2, STROKE)
        self.limit = np.full(2, 17.0)
        self.speed = np.full(2, 0.1)
        self.tick = 0
        self.hold_steps = [0, 0]
        self.table = bool(world.stage.GetPrimAtPath("/World/Rack/Cabinet/side_top"))
        if self.table:
            top = world.stage.GetPrimAtPath("/World/Rack/Cabinet/side_top")
            center = np.array(top.GetAttribute("xformOp:translate").Get())
            dims = np.array(top.GetAttribute("xformOp:scale").Get())
            self.place_center = center + [0, 0, dims[2] / 2 + 0.017]
            self.place_radius = dims[:2] / 2 - 0.034
        self.extracted_by = set()
        self.stable = 0
        self.peak = 0.0
        self.normal = np.zeros(4)
        self.origin = np.array(self.puck.get_transforms()[0, :3], float)
        self.trace = None
        self.sensors = []
        for jaw in JAWS:
            sensor = self.sim.create_rigid_contact_view(
                ROOT + "/" + jaw + "_Link", [PUCK]
            )
            self.sensors.append(sensor)
        root = ET.parse("dam.xml").getroot()
        motors = {
            e.get("joint"): np.fromstring(e.get("ctrlrange"), sep=" ")
            for e in root.findall("actuator/motor")
        }
        limits = {
            e.get("name"): np.fromstring(e.get("range"), sep=" ")
            for e in root.findall("worldbody//joint[@range]")
        }
        self._configure_limits(
            [motors[n] for n in NAMES[:14]], [limits[n] for n in NAMES[:14]]
        )
        self.joint_limits, self.velocity_limits = arm_limits(
            self.joint_limits, runtime / "build/model/xml/robot.xml"
        )
        self.mobile = MobileBase(
            root, np.array([motors[n] for n in MOBILE_NAMES]), self.mobile_state
        )
        self.read()

    def read(self):
        self.q = self.robot.get_dof_positions()[0].astype(float)
        v = self.robot.get_dof_velocities()[0].astype(float)
        self.acc = (v - self.v) / self.dt
        self.v = v
        self.base = pose(self.robot.get_root_transforms()[0])
        self.part = pose(self.puck.get_transforms()[0])

    def mobile_state(self):
        return (
            self.q[self.mi],
            self.v[self.mi],
            np.asarray(self.base[:3]),
            np.asarray(self.base[3:]),
        )

    def set_initial_state(self, spec):
        if self.tick:
            raise ValueError("reset only at startup")
        self.q[self.indices] = self._initial_q(spec, None)
        self.q[self.gi] = STROKE
        self.robot.set_dof_positions(self.q[None, :].astype("f"), self.ids)
        self.robot.set_dof_velocities(np.zeros_like(self.tau), self.ids)
        self.read()
        print("START", self.base, self.part, self.q, flush=True)

    def read_state(self):
        i = self.indices
        return self._state(
            self.q[i], self.v[i], self.acc[i], self.tau[0, i].astype(float)
        )

    def write_effort(self, tau):
        self.tau[0, self.indices] = self._effort(tau)

    _profile_start = None

    def _track_steering(self):
        if self._profile_start is not None:
            applied = np.abs(self.tau[0, self.mi[1:5]])
            np.maximum(self._steering_peak, applied, out=self._steering_peak)
            self._near_limit += applied >= 9.99

    def snapshot(self):
        s = self.mobile.state()
        rise = self.part[2] - self.origin[2]
        margin = 0.34 - self.part[0] - 0.034
        forces = self.normal.reshape(2, 2)
        m = {
            "base_pose": self.base,
            "chassis_pose": s.chassis_pose.tolist(),
            "steering_rad": s.steering.tolist(),
            "wheels_rad_s": s.wheel_speeds.tolist(),
            "lift_m": s.lift,
            "effort": self.tau[0, self.mi].tolist(),
        }
        openings = self.q[self.gi].reshape(2, 2).mean(axis=1) / STROKE
        held = max(self.hold_steps)
        score = {
            "held": held >= 500,
            "hold_s": held * 0.001,
            "hold_s_by_arm": {
                arm: self.hold_steps[i] * 0.001 for i, arm in enumerate(ARMS)
            },
            "clearance_m": margin,
            "final_m": self.part[:3],
            "rise_m": rise,
            "peak_m": self.peak,
            "side_table": self.table,
            "extracted": bool(self.extracted_by),
            "extracted_by": [ARMS[i] for i in sorted(self.extracted_by)],
            "settled_s": self.stable * 0.001,
            "success": self.stable >= 500
            if self.table
            else bool(held >= 500 and margin > 0.01 and rise > 0.02),
        }
        return {
            "step_id": self.tick,
            "steering_profile": None if self._profile_start is None else {
                "start_step": self._profile_start,
                "samples": self.tick - self._profile_start,
                "peak_nm": self._steering_peak.tolist(),
                "near_limit_steps": self._near_limit.tolist(),
            },
            "sim_time_s": self.tick * 0.001,
            "q": self.read_state().positions.tolist(),
            "base_pose": self.base,
            "mobile_q": self.q[self.mi].tolist(),
            "mobile": m,
            "puck": self.part,
            "openings": opensafe(openings),
            "contacts": (forces > 0.01).sum(axis=1).tolist(),
            "pad_forces_n": forces.tolist(),
            "net_jaw_contacts_n": [
                float(np.linalg.norm(s.get_net_contact_forces(self.dt)))
                for s in self.sensors
            ],
            "score": score,
            "arm_effort": self.tau[0, self.indices].tolist(),
            "jaws_m": self.q[self.gi].tolist(),
            "jaw_effort": self.tau[0, self.gi].tolist(),
            "requested_openings": self.command.tolist(),
        }

    def step(self):
        session = self.session
        session.before_step(sim_time_s=self.tick * self.dt)
        self.tau[0, self.mi] = self.mobile.effort(
            self.q[self.mi], self.v[self.mi], self.dt
        )
        self._track_steering()
        self.ref += np.clip(
            STROKE * self.command - self.ref,
            -self.speed * self.dt,
            self.speed * self.dt,
        )
        effort = (
            5200 * (np.repeat(self.ref, 2) - self.q[self.gi]) - 10 * self.v[self.gi]
        )
        bound = np.repeat(self.limit, 2)
        self.tau[0, self.gi] = np.clip(effort, -bound, bound)
        self.robot.set_dof_actuation_forces(self.tau, self.ids)
        self.world.step(render=False)
        self.tick += 1
        self.read()
        if (
            not np.isfinite(self.q).all()
            or self.base[2] < 0.8
            or max(abs(self.v[self.indices])) > 15
        ):
            raise RuntimeError(f"unstable state {self.tick} {self.base} {self.v}")
        frame = session.after_step(sim_time_s=self.tick * self.dt)
        self.normal = np.array(
            [np.linalg.norm(s.get_contact_force_matrix(self.dt)) for s in self.sensors],
            float,
        )
        self._score_step()
        if self.tick % 40 == 0:
            row = self.snapshot()
            row.update(
                command_seq=frame.command_seq, reference_q=list(frame.reference_q)
            )
            self.trace.write(json.dumps(row, allow_nan=False) + "\n")

    def _score_step(self):
        """Count uninterrupted contact on both fingers of the same hand."""
        self.peak = max(self.peak, self.part[2] - self.origin[2])
        x, y, z = self.part[:3]
        for i, pair in enumerate(self.normal.reshape(2, 2)):
            self.hold_steps[i] = self.hold_steps[i] + 1 if min(pair) > 0.01 else 0
            if self.hold_steps[i] >= 500 and x < 0.296 and z - self.origin[2] > 0.02:
                self.extracted_by.add(i)
        if self.table and self.extracted_by:
            vel = self.puck.get_velocities()[0]
            jaws = self.q[self.gi].reshape(2, 2)
            stable = (
                np.all(
                    abs(np.array([x, y]) - self.place_center[:2]) < self.place_radius
                )
                and abs(z - self.place_center[2]) < 0.0015
                and all(
                    self.command[i] > 0.95 and min(jaws[i]) > 0.033
                    for i in self.extracted_by
                )
                and max(self.normal) < 0.01
                and np.linalg.norm(vel[:3]) < 0.005
                and np.linalg.norm(vel[3:]) < 0.1
            )
            self.stable = self.stable + 1 if stable else 0

    def advance(self, n):
        for _ in range(n):
            self.step()

    def execute(self, op, **a):
        motion = None
        if op == "steering_profile":
            if self._profile_start is None:
                self.mobile.profile_steering()
                self._profile_start = self.tick
                self._steering_peak = np.zeros(4)
                self._near_limit = np.zeros(4, dtype=int)
        elif op == "drive":
            vx, vy, wz, lift = (float(a[k]) for k in ("vx", "vy", "wz", "lift"))
            n = a["n"]
            if (
                type(n) is not int
                or not 1 <= n <= 100
                or max(abs(vx), abs(vy), abs(wz)) > 0.3
            ):
                raise ValueError("bad drive command")
            self.mobile.set_lift(lift)
            self.mobile.set_velocity(vx, vy, wz)
            try:
                self.advance(n * 40)
            finally:
                self.mobile.set_velocity(0.0, 0.0, 0.0)
            self.advance(800)
        elif op == "move":
            if a.get("grip") is not None:
                raise ValueError("separate gripping only")
            rt = self.session.runtime
            plan = JointTrajectory(a["q"], a["times"])
            WristLimit().validate_path(plan)
            handle = rt.submit_trajectory(
                plan,
                observed=rt.snapshot(),
                policy=CompletionPolicy(wall_timeout_s=105),
            )
            while not handle.done():
                self.step()
            motion = handle.result().to_dict()
            if not motion["reached"]:
                raise ValueError(str(motion))
        elif op == "gripper":
            i = ARMS.index(a["arm"])
            goal = float(a["opening"])
            if (
                not 0 <= goal <= 1
                or not 0 < a["force"] <= 100
                or not 0 < a["speed"] <= 100
            ):
                raise ValueError("bad grip command")
            self.command[i] = goal
            self.limit[i] = a["force"] * 17.0 / 80
            self.speed[i] = STROKE * a["speed"] / 15
            self.advance(480)
        elif op == "wait":
            if type(a["n"]) is not int or not 1 <= a["n"] <= 200:
                raise ValueError("bad wait duration")
            self.advance(40 * a["n"])
        elif op != "state":
            raise ValueError("unknown operation")
        row = self.snapshot()
        if motion:
            row["motion"] = motion
        return row


def opensafe(values):
    return np.clip(values, 0, 1).tolist()


def serve(plant):
    path = Path(os.getenv("TRON2_ISAAC_SOCKET", "isaac.sock"))
    with socket.socket(socket.AF_UNIX) as server:
        server.bind(str(path))
        path.chmod(0o600)
        server.listen(1)
        server.setblocking(False)
        print("READY", plant.snapshot(), flush=True)
        deadline = time.monotonic() + float(os.getenv("TRON2_IDLE_S", "240"))
        try:
            while time.monotonic() < deadline:
                plant.advance(5)
                try:
                    client, _ = server.accept()
                except BlockingIOError:
                    continue
                with client:
                    client.settimeout(3)
                    req = json.loads(client.makefile("rb").readline(4000000))
                    if req["op"] == "stop":
                        client.sendall(b'{"stopped":true}\n')
                        return
                    try:
                        reply = plant.execute(**req)
                    except ValueError as exc:
                        reply = {"error": str(exc)}
                    print(
                        "COMMAND",
                        req["op"],
                        plant.tick,
                        reply.get("error"),
                        reply.get("score"),
                        flush=True,
                    )
                    client.sendall((json.dumps(reply, allow_nan=False) + "\n").encode())
                    deadline = time.monotonic() + float(
                        os.getenv("TRON2_IDLE_S", "240")
                    )
        finally:
            path.unlink(missing_ok=True)


def validate_puck(stage):
    """Reject assets inconsistent with the Harness before starting the Arm guest."""
    from pxr import UsdGeom, UsdPhysics, UsdShade

    cfg = Cabinet(mass=0.5, friction=0.25)
    prim = stage.GetPrimAtPath(PUCK)
    mass = UsdPhysics.MassAPI(prim).GetMassAttr().Get()
    print("PUCK MASS", mass, flush=True)
    if not math.isclose(mass, cfg.mass, abs_tol=1e-6):
        raise ValueError("expected 500 g")
    if not np.allclose(prim.GetAttribute("xformOp:translate").Get(), cfg.center):
        raise ValueError("unexpected initial puck position")
    for i, (z, radius, height) in enumerate(cfg.part()):
        tier = stage.GetPrimAtPath(f"{PUCK}/Tier{i}")
        shape = UsdGeom.Cylinder(tier)
        actual = [
            *tier.GetAttribute("xformOp:translate").Get(),
            shape.GetRadiusAttr().Get(),
            shape.GetHeightAttr().Get(),
        ]
        mat, _ = UsdShade.MaterialBindingAPI(tier).ComputeBoundMaterial("physics")
        api = UsdPhysics.MaterialAPI(mat.GetPrim())
        friction = [
            api.GetStaticFrictionAttr().Get(),
            api.GetDynamicFrictionAttr().Get(),
        ]
        if not np.allclose(actual, [0, 0, z, radius, height]) or not np.allclose(
            friction, cfg.friction
        ):
            raise ValueError(f"unexpected geometry or friction on tier {i}")


def run():
    from isaacsim.core.api import World
    from pxr import PhysxSchema, UsdPhysics

    world = World(
        stage_units_in_meters=1.0,
        physics_dt=0.001,
        rendering_dt=0.02,
        device="cpu",
        backend="numpy",
    )
    world.get_physics_context().set_solver_type("PGS")
    world.scene.add_default_ground_plane(
        static_friction=1.0, dynamic_friction=1.0, restitution=0.0
    )
    stage = world.stage
    for path, file in [(ROOT, "robot.usdc"), ("/World/Rack", "cabinet.usdc")]:
        stage.DefinePrim(path, "Xform").GetReferences().AddReference(
            str(Path(file).resolve())
        )
    for p in stage.Traverse():
        if p.HasAPI(UsdPhysics.MaterialAPI) and str(p.GetPath()).startswith(
            "/World/Rack/"
        ):
            PhysxSchema.PhysxMaterialAPI.Apply(p).CreateFrictionCombineModeAttr("min")
        if p.HasAPI(UsdPhysics.CollisionAPI):
            c = PhysxSchema.PhysxCollisionAPI.Apply(p)
            c.CreateContactOffsetAttr(0.0005)
            c.CreateRestOffsetAttr(0.0)
    for name in JAWS:
        PhysxSchema.PhysxContactReportAPI.Apply(
            stage.GetPrimAtPath(ROOT + "/" + name + "_Link")
        ).CreateThresholdAttr(0.0)
    validate_puck(stage)
    world.reset()
    runtime = Path(os.environ.get("TRON2_RUNTIME", "tron2-sim/runtime")).resolve()
    plant = Plant(world, runtime)
    with (
        VMPool(runtime=runtime) as pool,
        pool.attach(plant) as session,
        Path("trace.jsonl").open("w", buffering=1) as trace,
    ):
        plant.trace = trace
        plant.session = session
        session.begin_episode(initial=ResetSpec(arm_q=PREPARE, head_q=plant.fixed_head))
        plant.advance(500)
        serve(plant)


if __name__ == "__main__":
    from isaacsim import SimulationApp

    gpu = int(os.getenv("TRON2_ISAAC_GPU", "0"))
    app = SimulationApp(
        {
            "headless": True,
            "active_gpu": gpu,
            "physics_gpu": 0,
            "multi_gpu": False,
            "disable_viewport_updates": True,
            "limit_cpu_threads": 4,
        }
    )
    try:
        run()
    finally:
        app.close()

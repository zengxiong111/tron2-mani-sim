"""Isaac Sim 5.1 PhysX cross-check. Replay fingers only, never the workpiece."""

import json
import os
from pathlib import Path

import numpy as np
from isaacsim import SimulationApp

app = SimulationApp(
    {
        "headless": True,
        "active_gpu": int(os.getenv("CABINET_GPU", "1")),
        "physics_gpu": 0,
        "multi_gpu": False,
    }
)
from isaacsim.core.api import World
from omni.physics import tensors
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade
from scipy.spatial.transform import Rotation, Slerp


def main():
    data = np.load("jaws.npz")
    compliant = os.getenv("JAW_MODE", "effort") == "effort"
    dt = 0.001 if compliant else 0.002
    w = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=0.02)
    stage = w.stage
    stage.DefinePrim("/World/Rack", "Xform").GetReferences().AddReference(
        str(Path("cabinet.usdc").resolve())
    )
    poses = data["poses"]
    times = data["times"]
    material = UsdShade.Material.Define(stage, "/World/Contact")
    friction = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    friction.CreateStaticFrictionAttr(float(data["friction"]))
    friction.CreateDynamicFrictionAttr(float(data["friction"]))
    friction.CreateRestitutionAttr(0.0)
    for i in range(2):
        path = f"/World/Jaw{i}"
        jaw = UsdGeom.Xform.Define(stage, path)
        jaw.AddTranslateOp().Set(Gf.Vec3d(*poses[0, i, :3]))
        jaw.AddOrientOp().Set(Gf.Quatf(*map(float, poses[0, i, 3:])))
        UsdPhysics.RigidBodyAPI.Apply(jaw.GetPrim()).CreateKinematicEnabledAttr(
            not compliant
        )
        if compliant:
            mass = UsdPhysics.MassAPI.Apply(jaw.GetPrim())
            mass.CreateMassAttr(0.12)
            mass.CreateCenterOfMassAttr(Gf.Vec3f(0))
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.00035))
            PhysxSchema.PhysxRigidBodyAPI.Apply(jaw.GetPrim()).CreateDisableGravityAttr(
                True
            )
        mesh = UsdGeom.Mesh.Define(stage, path + "/Hull")
        mesh.CreatePointsAttr(data[f"v{i}"].tolist())
        mesh.CreateFaceVertexCountsAttr([3] * len(data[f"f{i}"]))
        mesh.CreateFaceVertexIndicesAttr(data[f"f{i}"].ravel().tolist())
        mesh.CreateSubdivisionSchemeAttr("none")
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(
            "convexHull"
        )
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(
            material, materialPurpose="physics"
        )
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            col = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            col.CreateContactOffsetAttr(0.0005)
            col.CreateRestOffsetAttr(0.0)
    puck = "/World/Rack/Puck"
    body = PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(puck))
    body.CreateSolverPositionIterationCountAttr(32)
    body.CreateSolverVelocityIterationCountAttr(8)
    w.reset()
    sim = tensors.create_simulation_view("numpy")
    fingers = sim.create_rigid_body_view("/World/Jaw*")
    part = sim.create_rigid_body_view(puck)
    print("COUNTS", fingers.count, part.count, flush=True)
    assert fingers.count == 2 and part.count == 1
    grid = np.arange(times[0], times[-1], dt)
    path = np.empty((len(grid), 2, 7), dtype=np.float32)
    for i in range(2):
        for j in range(3):
            path[:, i, j] = np.interp(grid, times, poses[:, i, j])
        rot = Rotation.from_quat(np.roll(poses[:, i, 3:], -1, axis=1))
        path[:, i, 3:] = Slerp(times, rot)(grid).as_quat()
    idx = np.arange(2, dtype=np.int32)
    assert np.max(abs(fingers.get_transforms()[:, :3] - path[0, :, :3])) < 0.001
    # Use the recorded CLOSE request, not the object trajectory.
    squeeze = np.interp(grid, times, data["close"]) * float(
        os.getenv("JAW_FORCE", "17")
    )
    results = []
    jaw_history = []
    for k, t in enumerate(grid):
        if compliant:
            actual = fingers.get_transforms()
            velocity = fingers.get_velocities()
            force = 12500 * (path[k, :, :3] - actual[:, :3]) - 48 * velocity[:, :3]
            delta = path[k, 1, :3] - path[k, 0, :3]
            force += np.array([delta, -delta]) * squeeze[k] / np.linalg.norm(delta)
            rotation = (
                Rotation.from_quat(path[k, :, 3:])
                * Rotation.from_quat(actual[:, 3:]).inv()
            )
            torque = 50 * rotation.as_rotvec() - 0.20 * velocity[:, 3:]
            fingers.apply_forces_and_torques_at_position(
                force.astype("f"), torque.astype("f"), None, idx, True
            )
        else:
            fingers.set_kinematic_targets(path[k], idx)
        w.step(render=False)
        if k % round(0.04 / dt) == 0:
            jaw_history.append(fingers.get_transforms().tolist())
            row = [float(t), *map(float, part.get_transforms()[0])]
            results.append(row)
            if k % 1000 == 0:
                print("POSE", row[:4], fingers.get_transforms()[0, :3], flush=True)
    xyz = np.array(results)[:, 1:4]
    margin = float(data["front"] - data["radius"] - xyz[-1, 0])
    passed = bool(margin > 0.01 and (xyz[-13:, 2] > xyz[0, 2] + 0.02).all())
    result = {
        "engine": "Isaac Sim 5.1 CPU PhysX",
        "mode": "PD jaws, free part"
        if compliant
        else "measured kinematic jaws, free part",
        "dt": dt,
        "success": passed,
        "clearance_m": margin,
        "rise_m": xyz[-1, 2] - xyz[0, 2],
        "peak_m": xyz[:, 2].max() - xyz[0, 2],
        "final_m": xyz[-1].tolist(),
    }
    print("REPORT", result, flush=True)
    Path("physx.json").write_text(
        json.dumps(
            {"result": result, "rows_t_xyz_xyzw": results, "jaws_xyz_xyzw": jaw_history},
            allow_nan=False,
        )
    )
    w.stop()


try:
    main()
finally:
    app.close()

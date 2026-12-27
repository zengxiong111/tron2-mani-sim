"""Bake a view-only USD replay with measured robot poses and optical cameras.

The companion cabinet.usdc is the physics scene. This layer only visualizes
the recorded Mani-Sim trial. It never drives the PhysX validation.
"""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt
from scipy.spatial.transform import Rotation

from tron2_sim.cabinet import Cabinet
from tron2_sim.oem_dynamics import build_oem_scene


def optical(stage, name, profile):
    cam = UsdGeom.Camera.Define(stage, "/World/Robot/" + name)
    w, h = profile["image_size"]
    K = np.array(profile["camera_matrix"])
    fx, fy = K[0, 0], K[1, 1]
    # One USD camera unit is 1/10 of a stage unit. Explicit calibrated filmback.
    f = 0.025
    cam.CreateFocalLengthAttr(f)
    cam.CreateHorizontalApertureAttr(w * f / fx)
    cam.CreateVerticalApertureAttr(h * f / fy)
    cam.CreateHorizontalApertureOffsetAttr(((w - 1) / 2 - K[0, 2]) * f / fx)
    cam.CreateVerticalApertureOffsetAttr((K[1, 2] - (h - 1) / 2) * f / fy)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.005, 10.0))
    cam.GetPrim().CreateAttribute("tron2:K", Sdf.ValueTypeNames.Matrix3d).Set(
        Gf.Matrix3d(K.tolist())
    )
    cam.GetPrim().CreateAttribute("tron2:resolution", Sdf.ValueTypeNames.Int2).Set(
        Gf.Vec2i(w, h)
    )
    return cam.AddTransformOp()


def bake(folder, trial, dam):
    from tron2_sim.oem_camera import camera_pose_cv, camera_profile

    cfg = Cabinet(**json.loads((trial / "result.json").read_text())["scene"])
    rows = json.loads((trial / "trace.json").read_text())
    a, _ = build_oem_scene(dam_xml=dam, cabinet=cfg)
    m, d = a.model, a.data
    profile = camera_profile(m)
    recorded = json.loads((trial / "camera_profile.json").read_text())
    if profile.get("bundle_sha256") != recorded.get("bundle_sha256"):
        raise ValueError("replay must use the same camera bundle as the trial")
    stage = Usd.Stage.CreateNew(str(folder / "replay.usdc"))
    stage.GetRootLayer().TransferContent(
        Usd.Stage.Open(str(folder / "cabinet.usdc")).Flatten()
    )
    for prim in stage.Traverse():
        for api in (
            UsdPhysics.RigidBodyAPI,
            UsdPhysics.CollisionAPI,
            UsdPhysics.MassAPI,
        ):
            if prim.HasAPI(api):
                prim.RemoveAPI(api)
    UsdGeom.Xform.Define(stage, "/World/Robot")
    stage.SetTimeCodesPerSecond(25)
    stage.SetFramesPerSecond(25)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(len(rows) - 1)
    t, q = UsdGeom.Xformable(stage.GetPrimAtPath("/World/Puck")).GetOrderedXformOps()
    ops = {}
    for g in range(m.ngeom):
        if (
            m.geom_type[g] != mj.mjtGeom.mjGEOM_MESH
            or m.geom_group[g] != 1
            or m.geom_rgba[g, 3] == 0
        ):
            continue
        geom = m.geom(g)
        mesh = m.mesh(geom.dataid[0])
        v = m.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]]
        faces = m.mesh_face[mesh.faceadr[0] : mesh.faceadr[0] + mesh.facenum[0]]
        path = f"/World/Robot/{m.body(geom.bodyid[0]).name}_{g}"
        obj = UsdGeom.Mesh.Define(stage, path)
        obj.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
        obj.CreateFaceVertexCountsAttr(
            Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32))
        )
        obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.flatten()))
        obj.CreateSubdivisionSchemeAttr("none")
        obj.CreateDisplayColorAttr([Gf.Vec3f(*map(float, m.geom_rgba[g, :3]))])
        ops[g] = obj.AddTranslateOp(), obj.AddOrientOp()
    cameras = {name: optical(stage, name, p) for name, p in profile["cameras"].items()}
    print("meshes", len(ops), "samples", len(rows), flush=True)
    assert len(ops) > 30
    for i, row in enumerate(rows):
        d.qpos[:] = row["qpos"]
        mj.mj_forward(m, d)
        np.testing.assert_allclose(
            d.body("red_block").xpos, row["red_block_m"], atol=1e-6
        )
        t.Set(Gf.Vec3d(*row["red_block_m"]), i)
        q.Set(Gf.Quatf(*row["red_block_wxyz"]), i)
        rotations = Rotation.from_matrix(
            d.geom_xmat[list(ops)].reshape(-1, 3, 3)
        ).as_quat()
        for (g, (tr, ori)), quat in zip(ops.items(), rotations):
            tr.Set(Gf.Vec3d(*d.geom_xpos[g]), i)
            ori.Set(Gf.Quatf(*map(float, np.roll(quat, 1))), i)
        for name, op in cameras.items():
            pose = camera_pose_cv(m, d, name) @ np.diag([1.0, -1.0, -1.0, 1.0])
            op.Set(Gf.Matrix4d(pose.T.tolist()), i)
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--trial", type=Path, required=True)
    p.add_argument("--dam-xml", type=Path, required=True)
    args = p.parse_args()
    bake(args.out, args.trial, args.dam_xml)

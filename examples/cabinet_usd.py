"""Export an Isaac-ready cabinet plus optional measured OEM finger trajectories."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from tron2_sim.cabinet import STEEL, Cabinet


def export(folder, cfg):
    folder.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(folder / "cabinet.usdc"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    root = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Xform.Define(stage, "/World/Cabinet")
    cache = {}

    def surface(col):
        if col in cache:
            return cache[col]
        path = "/World/Materials/Finish" + str(len(cache))
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/Shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        from pxr import Sdf

        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*col)
        )
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(
            0.82 if col == STEEL else 0.18
        )
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(
            0.27 if col == STEEL else 0.43
        )
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        phys = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        phys.CreateStaticFrictionAttr(cfg.friction)
        phys.CreateDynamicFrictionAttr(cfg.friction)
        phys.CreateRestitutionAttr(0.0)
        cache[col] = mat
        return mat

    def shape(path, kind, pos, dims, col, yaw=0, solid=True):
        if kind == "box":
            g = UsdGeom.Cube.Define(stage, path)
            g.CreateSizeAttr(1)
        else:
            g = UsdGeom.Cylinder.Define(stage, path)
            g.CreateRadiusAttr(dims[0])
            g.CreateHeightAttr(dims[1])
            g.CreateAxisAttr("Z")
        g.AddTranslateOp().Set(Gf.Vec3d(*pos))
        if yaw:
            g.AddRotateZOp().Set(math.degrees(yaw))
        if kind == "box":
            g.AddScaleOp().Set(Gf.Vec3f(*dims))
        g.CreateDisplayColorAttr([Gf.Vec3f(*col)])
        bind = UsdShade.MaterialBindingAPI.Apply(g.GetPrim())
        bind.Bind(surface(col))
        bind.Bind(surface(col), materialPurpose="physics")
        if solid:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())

    for name, *a in cfg.geometry():
        shape("/World/Cabinet/" + name, *a)
    puck = UsdGeom.Xform.Define(stage, "/World/Puck")
    puck.AddTranslateOp().Set(Gf.Vec3d(*cfg.center))
    puck.AddOrientOp().Set(Gf.Quatf(1))
    UsdPhysics.RigidBodyAPI.Apply(puck.GetPrim())
    UsdPhysics.MassAPI.Apply(puck.GetPrim()).CreateMassAttr(cfg.mass)
    for i, (z, r, h) in enumerate(cfg.part()):
        shape(f"/World/Puck/Tier{i}", "cylinder", (0, 0, z), (r, h), STEEL)
    light = UsdLux.DomeLight.Define(stage, "/World/Sky")
    light.CreateIntensityAttr(450.0)
    cam = UsdGeom.Camera.Define(stage, "/World/Overview")
    cam.AddTransformOp().Set(
        Gf.Matrix4d()
        .SetLookAt(
            Gf.Vec3d(-2.8, -0.88, 1.68), Gf.Vec3d(0.42, 0.38, 0.8), Gf.Vec3d(0, 0, 1)
        )
        .GetInverse()
    )
    cam.CreateFocalLengthAttr(25)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.005, 20))
    stage.GetRootLayer().Save()


def measured_jaws(folder, cfg, trial, dam):
    import mujoco as mj
    from scipy.spatial import ConvexHull
    from scipy.spatial.transform import Rotation

    from tron2_sim.oem_dynamics import build_oem_scene

    a, _ = build_oem_scene(dam_xml=dam, cabinet=cfg)
    m, d = a.model, a.data
    ids = [m.geom(f"grasper_L_jaw_{s}_Link").id for s in ("left", "right")]
    arrays = {}
    for i, g in enumerate(ids):
        mesh = m.mesh(m.geom(g).dataid[0])
        v = m.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]]
        hull = ConvexHull(v)
        faces = hull.simplices.copy()
        for f, normal in zip(faces, hull.equations[:, :3]):
            x, y, z = v[f]
            if np.dot(np.cross(y - x, z - x), normal) < 0:
                f[1], f[2] = f[2], f[1]
        arrays[f"v{i}"] = v.copy()
        arrays[f"f{i}"] = faces
    poses = []
    trace = json.loads((trial / "trace.json").read_text())
    hits = set()
    for row in trace:
        d.qpos[:] = row["qpos"]
        mj.mj_forward(m, d)
        np.testing.assert_allclose(
            d.body("red_block").xpos, row["red_block_m"], atol=1e-6
        )
        for c in d.contact:
            if c.dist < -0.0001:
                g, h = c.geom
                if m.geom_bodyid[h] == 0:
                    g, h = h, g
                if (
                    m.geom_bodyid[g] == 0
                    and m.geom(g).name != "ground"
                    and m.geom_bodyid[h] != m.body("red_block").id
                ):
                    hits.add((m.geom(g).name, m.body(m.geom_bodyid[h]).name))
        q = Rotation.from_matrix(d.geom_xmat[ids].reshape(2, 3, 3)).as_quat()
        poses.append(np.c_[d.geom_xpos[ids], np.roll(q, 1, axis=1)])
    print("cabinet/robot penetrations above 0.1 mm at 40 ms samples", hits)
    np.savez_compressed(
        folder / "jaws.npz",
        close=[1.0 - r["left"]["requested_opening"] for r in trace],
        poses=poses,
        times=[r["sim_time_s"] for r in trace],
        friction=cfg.friction,
        front=cfg.front,
        radius=cfg.diameter / 2,
        **arrays,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--trial", type=Path)
    p.add_argument("--dam-xml", type=Path)
    args = p.parse_args()
    cfg = (
        Cabinet(**json.loads((args.trial / "result.json").read_text())["scene"])
        if args.trial
        else Cabinet()
    )
    export(args.out, cfg)
    if args.trial:
        measured_jaws(args.out, cfg, args.trial, args.dam_xml)

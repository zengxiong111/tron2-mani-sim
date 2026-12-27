"""Standalone Isaac Sim 5.1 RTX replay of measured DAM traces. No running simulator connection."""

import argparse
import json
import os
import sys
from pathlib import Path


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--robot", type=Path, default=Path("robot.usdc"))
    p.add_argument("--cabinet", type=Path, default=Path("cabinet.usdc"))
    p.add_argument("--trace", type=Path, default=Path("trace.jsonl"))
    p.add_argument("--out", type=Path, default=Path("native.png"))
    p.add_argument("--gpu", type=int, default=0)
    p.add_argument("--view", choices=["wide", "detail"], default="wide")
    p.add_argument("--eye", type=float, nargs=3)
    p.add_argument("--target", type=float, nargs=3)
    p.add_argument("--focal", type=float)
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument(
        "--time",
        type=float,
        help="simulation time of still frame, default highest puck",
    )
    p.add_argument("--start", type=float, default=-1.0)
    p.add_argument("--end", type=float, default=float("inf"))
    p.add_argument("--stride", type=int, default=1)
    p.add_argument(
        "--fps", type=float, help="default uses simulation timestamps and stride"
    )
    p.add_argument(
        "--follow",
        action="store_true",
        help="Replay only: interpret eye and target as offsets from the recorded workpiece",
    )
    p.add_argument("--subframes", type=int, default=3)
    return p.parse_args()


ARM = [
    f"{part}_{side}_Joint"
    for side in "LR"
    for part in (
        "proximal_pitch",
        "proximal_roll",
        "proximal_yaw",
        "elbow",
        "wrist_yaw",
        "wrist_pitch",
        "wrist_roll",
    )
]
MOBILE = ["lift_Joint"] + [
    f"{kind}_{corner}_Joint"
    for kind in ("steering", "wheel")
    for corner in ("L_F", "R_F", "L_B", "R_B")
]
JAWS = [f"grasper_{side}_jaw_{jaw}_Joint" for side in "LR" for jaw in ("left", "right")]


def setup_stage(app, opt):
    """Compose the DAM and rack and return a measured-state setter in a private stage."""
    import numpy as np
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom, UsdLux
    from scipy.spatial.transform import Rotation

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    for name, file in [("Robot", opt.robot), ("Rack", opt.cabinet)]:
        x = UsdGeom.Xform.Define(stage, "/World/" + name)
        x.GetPrim().GetReferences().AddReference(str(file))
    for _ in range(4):
        app.update()
    root = "/World/Robot"

    def mat(p, q):
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat(np.asarray(q)[[1, 2, 3, 0]]).as_matrix()
        T[:3, 3] = p
        return T

    def frame(prim, i):
        q = prim.GetAttribute("physics:localRot" + str(i)).Get()
        p = prim.GetAttribute("physics:localPos" + str(i)).Get()
        return mat(p, [q.GetReal(), *q.GetImaginary()])

    # Respect joint axes and local frames of the actual USD, including the four prismatic jaws.
    chain = []
    for prim in stage.GetPrimAtPath(root + "/joints").GetChildren():
        name = prim.GetName()
        if name not in ARM + MOBILE + JAWS:
            continue
        bodies = [
            str(prim.GetRelationship("physics:body" + str(i)).GetTargets()[0])
            for i in (0, 1)
        ]
        axis = np.eye(3)["XYZ".index(prim.GetAttribute("physics:axis").Get())]
        chain.append(
            (
                name,
                *bodies,
                frame(prim, 0),
                np.linalg.inv(frame(prim, 1)),
                axis,
                prim.GetTypeName() == "PhysicsPrismaticJoint",
            )
        )
    assert len(chain) == len(ARM + MOBILE + JAWS), [c[0] for c in chain]
    puck = "/World/Rack/Puck"
    base = root + "/base_Link"
    ops = {}
    for link in [base, puck] + [j[2] for j in chain]:
        x = UsdGeom.Xformable(stage.GetPrimAtPath(link))
        x.ClearXformOpOrder()
        ops[link] = x.AddTransformOp(opSuffix="replay")

    # Stage remains paused. Only replay transforms are authored in memory.
    def apply(row):
        values = dict(
            zip(
                ARM + MOBILE + JAWS,
                row["q"][:14] + row["mobile_q"] + row["jaws_m"],
                strict=True,
            )
        )
        poses = {
            link: mat(row[k][:3], row[k][3:])
            for link, k in ((base, "base_pose"), (puck, "puck"))
        }
        pending = chain[:]
        while pending:
            for j in pending[:]:
                name, parent, link, offset, inv, axis, slide = j
                if parent not in poses:
                    continue
                motion = np.eye(4)
                if slide:
                    motion[:3, 3] = axis * values[name]
                else:
                    motion[:3, :3] = Rotation.from_rotvec(
                        axis * values[name]
                    ).as_matrix()
                poses[link] = poses[parent] @ offset @ motion @ inv
                pending.remove(j)
                break
            else:
                raise RuntimeError("disconnected robot articulation")
        with Sdf.ChangeBlock():
            for path, T in poses.items():
                ops[path].Set(Gf.Matrix4d(T.T.tolist()))

    stage.GetPrimAtPath("/World/Rack/Sky").SetActive(False)
    dome = UsdLux.DomeLight.Define(stage, "/World/Studio")
    dome.CreateIntensityAttr(390.0)
    dome.CreateColorAttr(Gf.Vec3f(0.85, 0.92, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/Key")
    sun.CreateIntensityAttr(1170.0)
    sun.CreateAngleAttr(9.0)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-33.0, -31.0, -10.0))
    floor = UsdGeom.Cube.Define(stage, "/World/Ground")
    floor.CreateSizeAttr(1.0)
    floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.027))
    floor.AddScaleOp().Set(Gf.Vec3f(60.0, 60.0, 0.05))
    floor.CreateDisplayColorAttr([Gf.Vec3f(0.31, 0.36, 0.43)])
    return stage, apply


def run(app, opt, rows):
    import numpy as np
    import omni.replicator.core as rep
    from PIL import Image
    from pxr import Gf, UsdGeom

    stage, apply = setup_stage(app, opt)
    wide = opt.view == "wide"
    eye = opt.eye or ([-1.45, 2.95, 1.78] if wide else [-0.29, 0.91, 1.08])
    target = opt.target or ([0.11, 0.06, 0.82] if wide else [0.37, 0.14, 0.86])
    camera = UsdGeom.Camera.Define(stage, "/World/Recording")
    camera_pose = camera.AddTransformOp()

    def look_at(offset):
        camera_pose.Set(
            Gf.Matrix4d()
            .SetLookAt(
                Gf.Vec3d(*(np.array(eye) + offset)),
                Gf.Vec3d(*(np.array(target) + offset)),
                Gf.Vec3d(0, 0, 1),
            )
            .GetInverse()
        )

    if opt.follow:
        eye = opt.eye or [-0.365, -0.32, 0.23]
        target = opt.target or [0, 0, 0.045]
    look_at(np.array(rows[0]["puck"][:3]) if opt.follow else np.zeros(3))
    camera.CreateFocalLengthAttr(opt.focal or (29.0 if wide else 30.0))
    camera.CreateHorizontalApertureAttr(36.0)
    camera.CreateVerticalApertureAttr(36.0 * opt.height / opt.width)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.005, 250.0))
    apply(rows[0])
    rep.orchestrator.set_capture_on_play(False)
    product = rep.create.render_product("/World/Recording", (opt.width, opt.height))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([product])
    for _ in range(12):
        app.update()

    def capture(row, n):
        apply(row)
        if opt.follow:
            look_at(np.array(row["puck"][:3]))
        rep.orchestrator.step(
            rt_subframes=max(opt.subframes, 6 if not n else 1),
            pause_timeline=True,
            delta_time=0.0,
        )
        image = np.asarray(rgb.get_data())
        if image.shape[:2] != (opt.height, opt.width) or image.dtype != np.uint8:
            raise RuntimeError(f"Unexpected frame {image.shape} {image.dtype}")
        if not n and image[:, :, :3].std() < 2:
            raise RuntimeError("empty image")
        if n % 25 == 0 or n == len(rows) - 1:
            print(
                "FRAME",
                n + 1,
                len(rows),
                row["sim_time_s"],
                image[:, :, :3].mean(),
                flush=True,
            )
        return np.ascontiguousarray(image[:, :, :3])

    if opt.out.suffix.lower() == ".mp4":
        import imageio_ffmpeg as ff

        times = np.array([r["sim_time_s"] for r in rows])
        if len(rows) < 2 or min(np.diff(times)) <= 0:
            raise ValueError("require increasing times")
        fps = opt.fps or (1 / np.median(np.diff(times)))
        print("VIDEO", fps, len(rows), "frames", flush=True)
        writer = ff.write_frames(
            str(opt.out),
            (opt.width, opt.height),
            fps=fps,
            codec="libx264",
            macro_block_size=1,
            quality=None,
            output_params=["-crf", "17", "-threads", "3", "-movflags", "+faststart"],
        )
        writer.send(None)
        try:
            for n, row in enumerate(rows):
                writer.send(capture(row, n))
        finally:
            writer.close()
    else:
        Image.fromarray(capture(rows[0], 0)).save(opt.out)
    print("SAVED", opt.out, flush=True)
    rgb.detach([product])
    product.destroy()


def main():
    opt = arguments()
    lines = opt.trace.read_text().splitlines()
    rows = [json.loads(line) for line in lines if line.strip()]
    rows = [r for r in rows if opt.start <= r["sim_time_s"] <= opt.end][:: opt.stride]
    if not rows:
        raise ValueError("no selected samples")
    if opt.out.suffix.lower() != ".mp4":
        rows = [
            min(rows, key=lambda r: abs(r["sim_time_s"] - opt.time))
            if opt.time is not None
            else max(rows, key=lambda r: r["puck"][2])
        ]
    opt.robot = opt.robot.resolve(strict=True)
    opt.cabinet = opt.cabinet.resolve(strict=True)
    opt.out = opt.out.resolve()
    opt.out.parent.mkdir(parents=True, exist_ok=True)
    os.environ["CUDA_VISIBLE_DEVICES"] = str(opt.gpu)
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "active_gpu": opt.gpu,
            "physics_gpu": 0,
            "multi_gpu": False,
            "disable_viewport_updates": True,
            "limit_cpu_threads": 4,
            "renderer": "RayTracedLighting",
            "width": opt.width,
            "height": opt.height,
        }
    )
    try:
        run(app, opt, rows)
    finally:
        app.close()


if __name__ == "__main__":
    main()

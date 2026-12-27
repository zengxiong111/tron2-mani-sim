"""Measure signed penetration of the OEM arm visual meshes beyond the cabinet entry plane.

Input: measured Isaac q (L7,R7,head) and world base_pose (xyz wxyz).
Reconstruct articulated poses from the USD joints, never commanded targets.
Arm-only: exclude the gripper, including its rigid base merged into wrist_roll.
Depth is max(world X) minus the specified entrance. A negative value is a gap.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

JOINTS = (
    "proximal_pitch",
    "proximal_roll",
    "proximal_yaw",
    "elbow",
    "wrist_yaw",
    "wrist_pitch",
    "wrist_roll",
)
GROUPS = {"forearm": ("elbow", "wrist_yaw"), "wrist": ("wrist_pitch", "wrist_roll")}


def pose(xyz, wxyz):
    mat = np.eye(4)
    mat[:3, :3] = Rotation.from_quat(np.asarray(wxyz)[[1, 2, 3, 0]]).as_matrix()
    mat[:3, 3] = xyz
    return mat


def local_joint(prim, i):
    rot = prim.GetAttribute(f"physics:localRot{i}").Get()
    xyz = prim.GetAttribute(f"physics:localPos{i}").Get()
    return pose(xyz, [rot.GetReal(), *rot.GetImaginary()])


def setup(usd, side):
    stage = Usd.Stage.Open(str(usd))
    if not np.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1):
        raise ValueError("expected a metre stage")
    chain, meshes = [], {}
    parent = "/Robot/base_Link"
    for joint in JOINTS:
        link = f"/Robot/{joint}_{side}_Link"
        prim = stage.GetPrimAtPath(f"/Robot/joints/{joint}_{side}_Joint")
        if (
            str(prim.GetRelationship("physics:body0").GetTargets()[0]) != parent
            or str(prim.GetRelationship("physics:body1").GetTargets()[0]) != link
        ):
            raise ValueError("unexpected USD joint topology")
        parent = link
        axis = prim.GetAttribute("physics:axis").Get()
        chain.append(
            (
                joint,
                local_joint(prim, 0),
                np.eye(3)["XYZ".index(axis)],
                np.linalg.inv(local_joint(prim, 1)),
            )
        )
        if joint not in JOINTS[3:]:
            continue
        # In the DAM export, first visual on wrist_roll is the actual wrist shell.
        # Subsequent visuals are the fixed grasper body and linkage pieces.
        prims = [
            p
            for p in stage.GetPrimAtPath(link).GetChildren()
            if p.GetName().startswith("visual_") and p.IsA(UsdGeom.Mesh)
        ]
        mesh = min(prims, key=lambda p: int(p.GetName().split("_")[-1]))
        transform = np.array(UsdGeom.Xformable(mesh).GetLocalTransformation()).T
        xyz = (
            np.asarray(mesh.GetAttribute("points").Get(), dtype=float)
            @ transform[:3, :3].T
            + transform[:3, 3]
        )
        if joint == "wrist_roll" and not np.isclose(
            xyz[:, 2].min(), -0.0812, atol=0.001
        ):
            raise ValueError("unexpected wrist mesh, check grasper exclusion")
        # Linear support extrema are unchanged by discarding interior vertices.
        vertices = xyz[ConvexHull(xyz).vertices]
        meshes[joint] = vertices
        print(f"{joint}: {mesh.GetPath()}, {len(xyz)} vertices")
    return chain, meshes


def measured_fk(row, chain, side):
    base = row.get("base_pose") or row["mobile"]["base_pose"]
    current = pose(base[:3], base[3:])
    result = {}
    for (name, j0, axis, j1inv), q in zip(
        chain, row["q"][0:7] if side == "L" else row["q"][7:14], strict=True
    ):
        d = np.eye(4)
        d[:3, :3] = Rotation.from_rotvec(axis * q).as_matrix()
        current = current @ j0 @ d @ j1inv
        result[name] = current
    return result


def measure(row, chain, meshes, side, front):
    fk = measured_fk(row, chain, side)
    record = {
        "step_id": row["step_id"],
        "time_s": round(row["sim_time_s"], 6),
        "contacts": row["contacts"][int(side == "R")],
        "held": int(row.get("score", {}).get("held", False)),
    }
    for name, v in meshes.items():
        M = fk[name]
        x = v @ M[0, :3] + M[0, 3]
        peak = M[:3, :3] @ v[x.argmax()] + M[:3, 3]
        record[name + "_mm"] = (x.max() - front) * 1000
        record[name + "_min_mm"] = (x.min() - front) * 1000
        record[name + "_peak_y"] = peak[1]
        record[name + "_peak_z"] = peak[2]
    for name, group in GROUPS.items():
        pick = max(group, key=lambda k: record[k + "_mm"])
        record[name + "_mm"] = record[pick + "_mm"]
        record[name + "_link"] = pick
        record[name + "_min_mm"] = min(record[k + "_min_mm"] for k in group)
    roll = fk["wrist_roll"]
    record["roll_origin_mm"] = (roll[0, 3] - front) * 1000
    quat = Rotation.from_matrix(roll[:3, :3]).as_quat()[[3, 0, 1, 2]]
    for key, val in zip(("w", "x", "y", "z"), quat if quat[0] >= 0 else -quat):
        record["roll_world_q" + key] = val
    off = 4 if side == "L" else 11
    for name, ang in zip(JOINTS[4:], row["q"][off : off + 3]):
        record[name + "_deg"] = np.rad2deg(ang)
    return record


def summarize(records):
    print(
        "part              max_mm  t_peak   step  last_mm  max_held_mm  first_inside_s  deepest_yz_m"
    )
    for part in (*JOINTS[3:], *GROUPS, "roll_origin"):
        key = part + "_mm"
        best = max(records, key=lambda r: r[key])
        link = best.get(part + "_link", part)
        at = next((r["time_s"] for r in records if r[key] > 0), float("nan"))
        max_held = max((r[key] for r in records if r["held"]), default=float("nan"))
        yz = (
            ""
            if part == "roll_origin"
            else f"({best[link + '_peak_y']:.4f}, {best[link + '_peak_z']:.4f})"
        )
        print(
            f"{part:16s}{best[key]:8.2f} {best['time_s']:7.3f} {best['step_id']:6d} {records[-1][key]:8.2f} {max_held:12.2f} {at:14.3f}  {yz}"
        )
    for part in GROUPS:
        positive = [r for r in records if r[part + "_mm"] > 0]
        if not positive:
            continue
        peak = max(positive, key=lambda r: r[part + "_mm"])
        ys = [float(r[r[part + "_link"] + "_peak_y"]) for r in positive]
        zs = [float(r[r[part + "_link"] + "_peak_z"]) for r in positive]
        print(
            f"{part}: x extent at peak [{peak[part + '_min_mm']:.2f}, {peak[part + '_mm']:.2f}] mm, "
            f"{len(positive)} positive samples, deepest vertices Y [{min(ys):.4f}, {max(ys):.4f}] m Z [{min(zs):.4f}, {max(zs):.4f}] m"
        )
    for label, r in (
        ("wrist peak", max(records, key=lambda r: r["wrist_mm"])),
        ("last", records[-1]),
    ):
        print(
            label,
            "joint yaw/pitch/roll deg",
            [round(float(r[name + "_deg"]), 3) for name in JOINTS[4:]],
            "world wrist roll wxyz",
            [round(float(r["roll_world_q" + k]), 6) for k in "wxyz"],
        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("traces", nargs="+", type=Path)
    p.add_argument("--usd", type=Path, default=Path("robot.usdc"))
    p.add_argument(
        "--front",
        type=float,
        default=0.340,
        help="world x of cabinet entrance in metres",
    )
    p.add_argument("--arm", choices=["left", "right"], default="left")
    p.add_argument(
        "--start",
        type=float,
        default=-np.inf,
        help="inclusive start in simulation seconds",
    )
    p.add_argument(
        "--end", type=float, default=np.inf, help="inclusive end in simulation seconds"
    )
    p.add_argument("--csv", type=Path, help="optional per-frame table for all inputs")
    args = p.parse_args()
    side = args.arm[0].upper()
    chain, meshes = setup(args.usd, side)
    output = []
    for path in args.traces:
        rows = (
            [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
            if path.suffix == ".jsonl"
            else json.loads(path.read_text())
        )
        rows = [
            r for r in rows if args.start - 1e-9 <= r["sim_time_s"] <= args.end + 1e-9
        ]
        if not rows:
            print(f"{path.name}: no samples in selected interval")
            continue
        records = [measure(r, chain, meshes, side, args.front) for r in rows]
        print(
            f"\n{path.parent.name}/{path.name} {len(records)} samples, {args.arm}, x={args.front:.4f} m"
        )
        summarize(records)
        output.extend(
            {"trace": path.parent.name + "/" + path.name, **r} for r in records
        )
    if args.csv and output:
        with args.csv.open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(output[0]))
            writer.writeheader()
            writer.writerows(output)


if __name__ == "__main__":
    main()

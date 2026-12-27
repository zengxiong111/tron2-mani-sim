"""Offline evaluation of live optical centers against the open cabinet guard.

Use the matching DAM XML, camera profile and cabinet USD from the same episode.
Only recorded 40 ms samples are evaluated. Signed distances are positive outside
each solid, zero on its surface and negative inside. Camera housings, the rest
of the robot and motion between samples are outside the scope of this check.
"""

import argparse
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

CAMERAS = ("head", "left_wrist", "right_wrist")
PARTS = {"guard": 3, "stile": 2, "hinge": 3}


def guard_boxes(stage):
    """Read all eight oriented cubes in world metres, including parent transforms."""
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    units = UsdGeom.GetStageMetersPerUnit(stage)
    result = {}
    for kind, count in PARTS.items():
        for index in range(count):
            path = f"/World/Cabinet/{kind}{index}"
            cube = UsdGeom.Cube.Get(stage, path)
            if not cube:
                raise ValueError(f"expected cabinet cube {path}")
            world = np.asarray(cache.GetLocalToWorldTransform(cube.GetPrim())).T
            linear = world[:3, :3]
            scales = np.linalg.norm(linear, axis=0)
            size = cube.GetSizeAttr().Get()
            if (
                not np.isfinite(world).all()
                or min(scales) <= 0
                or not np.isfinite(size)
                or size <= 0
            ):
                raise ValueError(f"invalid cube transform or size on {path}")
            axes = linear / scales
            if not np.allclose(axes.T @ axes, np.eye(3), rtol=0, atol=1e-6):
                raise ValueError(f"sheared cabinet cube {path}")
            result[path] = (kind, world[:3, 3] * units, axes, scales * units * size / 2)
    return result


def signed_distance(points, center, axes, half_extents):
    """Exact point to oriented-box SDF. Columns of axes are unit directions."""
    q = np.abs((np.asarray(points) - center) @ axes) - half_extents
    return np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(axis=-1), 0)


def evaluate(rows, profile, root, boxes, *, samples=False):
    if __package__:
        from .native_bridge import camera_specs
    else:
        from native_bridge import camera_specs

    steps, times, centers = [], [], []
    for row in rows:
        step, t = row["step_id"], row["sim_time_s"]
        if type(step) is not int or not np.isfinite(t):
            raise ValueError("invalid sample time or step")
        if steps and (
            step - steps[-1] != 40
            or not np.isclose(t - times[-1], 0.04, rtol=0, atol=1e-7)
        ):
            raise ValueError(
                f"expected consecutive 40 ms samples, got steps {steps[-1]} and {step}"
            )
        specs = camera_specs(row, profile, root, CAMERAS)
        xyz = np.array([specs[name]["T"] for name in CAMERAS])[:, :3, 3]
        if not np.isfinite(xyz).all():
            raise ValueError(f"nonfinite optical center at step {step}")
        centers.append(xyz)
        steps.append(step)
        times.append(t)
    if not steps:
        raise ValueError("empty trace")
    positions = np.array(centers)
    paths = list(boxes)
    distances = (
        np.stack(
            [signed_distance(positions, *box[1:]) for box in boxes.values()], axis=-1
        )
        * 1000
    )
    report = {
        "sample_count": len(steps),
        "sample_period_ms": 40,
        "first_step_id": steps[0],
        "last_step_id": steps[-1],
        "scope": "Sampled optical centers only. Negative mm means inside the named USD cube. No housing or between-sample collision test.",
        "cameras": {},
    }

    def record(i, j, k):
        return {
            "signed_mm": float(distances[i, j, k]),
            "step_id": steps[i],
            "sim_time_s": times[i],
            "prim": paths[k],
            "optical_center_world_m": positions[i, j].tolist(),
        }

    def minimum(j, indices):
        values = distances[:, j, :][:, indices]
        i, column = np.unravel_index(values.argmin(), values.shape)
        return {
            **record(i, j, indices[column]),
            "inside_samples": int(np.sum(np.any(values < 0, axis=1))),
        }

    for j, name in enumerate(CAMERAS):
        report["cameras"][name] = {
            "minimum": minimum(j, list(range(len(paths)))),
            "by_group": {
                kind: minimum(
                    j, [k for k, path in enumerate(paths) if boxes[path][0] == kind]
                )
                for kind in PARTS
            },
        }
        if samples:
            report["cameras"][name]["samples"] = [
                record(i, j, k) for i, k in enumerate(distances[:, j, :].argmin(axis=1))
            ]
    return report


def main():
    from pxr import Usd

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trace", type=Path, help="completed trace.jsonl")
    p.add_argument("--profile", type=Path, default=Path("camera_profile.json"))
    p.add_argument("--cabinet", type=Path, default=Path("cabinet.usdc"))
    p.add_argument(
        "--dam-xml", type=Path, default=Path(os.getenv("DAM_XML", "dam.xml"))
    )
    p.add_argument(
        "--samples",
        action="store_true",
        help="also include nearest cube for every recorded frame",
    )
    args = p.parse_args()
    base = ET.parse(args.dam_xml).find("worldbody/body[@name='base_Link']")
    if base is None:
        p.error("missing DAM base_Link")
    profile = json.loads(args.profile.read_text())
    boxes = guard_boxes(Usd.Stage.Open(str(args.cabinet)))
    with args.trace.open() as stream:
        result = evaluate(
            (json.loads(line) for line in stream if line.strip()),
            profile,
            base,
            boxes,
            samples=args.samples,
        )
    print(json.dumps(result, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()

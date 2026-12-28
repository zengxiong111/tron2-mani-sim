"""Offline visibility and pixel error audit for completed native Isaac runs.

Run with NumPy, SciPy and usd-core installed:
    python validation/isaac_visual_audit.py RUN --cabinet cabinet.usdc --out audit.json

No model, controller or simulator is loaded. The saved physics trace is used only
here, after the episode. Reports omit scene coordinates and raw model responses.
"""

import argparse
import json
from bisect import bisect_left
from pathlib import Path

import numpy as np

CAMERAS = ("head", "left_wrist", "right_wrist")


def cylinders(stage):
    """Return (radius, low z, high z) in metres relative to the traced rigid body."""
    from pxr import UsdGeom

    body = stage.GetPrimAtPath("/World/Puck") or stage.GetPrimAtPath("/World/Rack/Puck")
    if not body:
        raise ValueError("missing puck body in cabinet USD")
    units = UsdGeom.GetStageMetersPerUnit(stage)
    tiers = []
    for child in body.GetChildren():
        if not child.IsA(UsdGeom.Cylinder):
            continue
        cylinder = UsdGeom.Cylinder(child)
        t = np.asarray(cylinder.GetLocalTransformation()).T
        radius = cylinder.GetRadiusAttr().Get() * units
        half = cylinder.GetHeightAttr().Get() * units / 2
        if (
            cylinder.GetAxisAttr().Get() != "Z"
            or not np.allclose(t[:3, :3], np.eye(3))
            or not np.allclose(t[:2, 3], 0)
            or not np.isfinite([radius, half, t[2, 3]]).all()
            or min(radius, half) <= 0
        ):
            raise ValueError("expected coaxial unscaled Z cylinders")
        z = t[2, 3] * units
        tiers.append((radius, z - half, z + half))
    if not tiers:
        raise ValueError("no puck cylinders")
    return tiers


def pose_at(track, steps, step):
    """Interpolate between consecutive 40 ms trace samples, never extrapolate."""
    from scipy.spatial.transform import Rotation

    index = bisect_left(steps, step)
    if index == len(steps) or (index == 0 and steps[0] != step):
        raise ValueError(f"unbracketed frame at step {step}")
    end = steps[index]
    start = end if end == step else steps[index - 1]
    if end - start > 40:
        raise ValueError(f"missing physics samples around step {step}")
    samples = np.asarray([track[start], track[end]], float)
    if samples.shape != (2, 7) or not np.isfinite(samples).all():
        raise ValueError("invalid puck pose")
    # Native physics writes xyz + wxyz. SciPy accepts xyzw.
    a, b = Rotation.from_quat(samples[:, [4, 5, 6, 3]])
    fraction = (step - start) / (end - start) if start != end else 0.0
    shift = samples[1, :3] - samples[0, :3]
    rotation = (a.inv() * b).as_rotvec()
    bracket = {
        "steps": end - start,
        "shift_mm": 1000 * np.linalg.norm(shift),
        "angle_deg": np.degrees(np.linalg.norm(rotation)),
    }
    return (
        samples[0, :3] + fraction * shift,
        (a * Rotation.from_rotvec(fraction * rotation)).as_matrix(),
        bracket,
    )


def intersections(origin, directions, tiers):
    """Intersect each ray with radial and axial intervals of every cylinder.

    Directions use optical Z = 1 before the rigid transformation. The nearest
    positive entry parameter therefore matches distance_to_image_plane in metres.
    """
    dx, dy, dz = directions.T
    ox, oy, oz = origin
    a = dx * dx + dy * dy
    b = dx * ox + dy * oy
    radial = ox * ox + oy * oy
    best = np.full(len(dx), np.inf)
    axial = a < 1e-18
    flat = np.abs(dz) < 1e-12
    with np.errstate(divide="ignore", invalid="ignore"):
        for radius, low, high in tiers:
            disc = b * b - a * (radial - radius * radius)
            hit = disc >= 0
            root = np.sqrt(np.maximum(disc, 0))
            enter, leave = (-b - root) / a, (-b + root) / a
            hit[axial] = radial <= radius * radius
            enter[axial], leave[axial] = -np.inf, np.inf
            z1, z2 = (low - oz) / dz, (high - oz) / dz
            hit[flat] &= low <= oz <= high
            z1[flat], z2[flat] = -np.inf, np.inf
            near = np.maximum(enter, np.minimum(z1, z2))
            far = np.minimum(leave, np.maximum(z1, z2))
            valid = hit & (far >= near) & (near > 0)
            best[valid] = np.minimum(best[valid], near[valid])
    return best


def _sample(pixel, length, principal, focal, render_focal):
    # The native RTX worker overscans a square-pixel sensor and samples nearest
    # neighbours. Outside the image extend the same grid to measure clipping.
    extent = max(abs(principal), abs(length - 1 - principal)) * render_focal / focal
    middle = (np.floor(2 * extent) + 2) / 2
    offset = (pixel - principal) * render_focal / focal
    return (np.rint(offset + middle) - middle) / render_focal


def _footprint(shape, k, origin, axes, tiers):
    """Bound work with projected rims, then test exact rays including the caps."""
    height, width = shape
    angle = np.linspace(0, 2 * np.pi, 192, endpoint=False)
    rims = np.vstack(
        [
            np.column_stack(
                (r * np.cos(angle), r * np.sin(angle), np.full_like(angle, z))
            )
            for r, low, high in tiers
            for z in (low, high)
        ]
    )
    camera = (rims - origin) @ axes
    if camera[:, 2].max() <= 0:
        return np.empty((0, 2), int), np.empty(0)
    if camera[:, 2].min() <= 0:
        raise ValueError("puck straddles the camera plane")
    uvz = camera @ k.T
    xy = uvz[:, :2] / uvz[:, 2:]
    low = np.floor(xy.min(0) - 2).astype(int)
    high = np.ceil(xy.max(0) + 2).astype(int)
    if np.prod(high - low + 1) > 5_000_000:
        raise ValueError("puck too close to project reliably")
    x, y = np.meshgrid(np.arange(low[0], high[0] + 1), np.arange(low[1], high[1] + 1))
    u, v = x.ravel(), y.ravel()
    focal = max(k[0, 0], k[1, 1])
    rays = np.column_stack(
        (
            _sample(u, width, k[0, 2], k[0, 0], focal),
            _sample(v, height, k[1, 2], k[1, 1], focal),
            np.ones_like(u),
        )
    )
    z = intersections(origin, rays @ axes.T, tiers)
    hit = np.isfinite(z)
    return np.column_stack((u[hit], v[hit])), z[hit]


def _size(pixels):
    return (np.ptp(pixels, axis=0) + 1).tolist() if len(pixels) else [0, 0]


def selections(event):
    """Keep model selections separate from the RGB-D estimate and legacy candidates."""
    out = {name: [] for name in CAMERAS}
    action = event.get("action")
    if isinstance(action, dict) and {"camera", "x1000", "y1000"} <= action.keys():
        out[action["camera"]].append(
            {"kind": "model_pixel", "norm1000": [action["x1000"], action["y1000"]]}
        )
    visual = event.get("visual")
    if visual:
        out[visual["camera"]].append(
            {
                "kind": "visual",
                "xy": visual["pixel"],
                "world": visual["world"],
                "confidence": visual.get("confidence"),
            }
        )
    for name, det in event.get("disks", []):
        out[name].append(
            {"kind": "geometric_candidate", "xy": det["pixel"], "world": det.get("xyz")}
        )
    return out


def _score_point(point, depth, k, origin, axes, tiers, visible, top_world):
    h, w = depth.shape
    if "norm1000" in point:
        xy = np.asarray(point["norm1000"], float) * [w - 1, h - 1] / 1000
    else:
        xy = np.asarray(point["xy"], float)
    if xy.shape != (2,) or not np.isfinite(xy).all():
        raise ValueError("expected two finite pixel coordinates")
    u, v = (round(x) for x in xy)
    nearest = np.linalg.norm(visible - [u, v], axis=1).min() if len(visible) else None
    top_z = max(high for _, _, high in tiers)

    def error(z):
        uvz = k @ axes.T @ ([0.0, 0.0, z] - origin)
        return np.linalg.norm(uvz[:2] / uvz[2] - [u, v]) if uvz[2] > 0 else None

    item = {
        "kind": point["kind"],
        "hit_visible": bool(nearest == 0),
        "to_nearest_visible_px": nearest,
        "to_body_center_px": error(0),
        "to_top_center_px": error(top_z),
    }
    if point.get("confidence") is not None:
        item["confidence"] = float(point["confidence"])
    if point.get("world") is not None:
        estimate = np.asarray(point["world"], float)
        if estimate.shape != (3,) or not np.isfinite(estimate).all():
            raise ValueError("invalid visual estimate")
        item["estimated_top_to_true_top_mm"] = 1000 * np.linalg.norm(
            estimate - top_world
        )
    if 0 <= u < w and 0 <= v < h and np.isfinite(depth[v, u]) and depth[v, u] > 0:
        # Match the online action: nearest integer sample, then the recorded K.
        local = origin + depth[v, u] * (axes @ np.linalg.solve(k, [u, v, 1]))
        radial = np.linalg.norm(local[:2])
        distance = min(
            np.hypot(max(0, radial - r), max(0, low - local[2], local[2] - high))
            for r, low, high in tiers
        )
        item["depth_point_to_solid_mm"] = 1000 * distance
        item["depth_point_to_top_center_mm"] = 1000 * np.linalg.norm(
            local - [0, 0, top_z]
        )
    return item


def evaluate(depth, k, t, center, rotation, tiers, points=(), tolerance_mm=2.0):
    """Score one optical-Z frame. All transforms and depths are in metres."""
    if (
        depth.ndim != 2
        or k.shape != (3, 3)
        or t.shape != (4, 4)
        or not np.isfinite(k).all()
        or not np.isfinite(t).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or k[0, 1]
        or k[1, 0]
        or not np.allclose(k[2], [0, 0, 1])
        or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
        or np.linalg.det(t[:3, :3]) <= 0
        or not np.allclose(t[3], [0, 0, 0, 1])
        or not np.isfinite(tolerance_mm)
        or tolerance_mm <= 0
    ):
        raise ValueError("invalid camera, depth shape or tolerance")
    h, w = depth.shape
    origin = rotation.T @ (t[:3, 3] - center)
    axes = rotation.T @ t[:3, :3]
    full, z = _footprint(depth.shape, k, origin, axes, tiers)
    inside = ((full >= 0) & (full < [w, h])).all(axis=1)
    inframe = full[inside]
    measured = depth[inframe[:, 1], inframe[:, 0]]
    valid = np.isfinite(measured) & (measured > 0)
    delta = 1000 * (measured - z[inside])
    visible = inframe[valid & (np.abs(delta) <= tolerance_mm)]
    closer = int(np.count_nonzero(valid & (delta < -tolerance_mm)))
    top_world = center + rotation[:, 2] * max(hi for _, _, hi in tiers)
    return {
        "full_wh": _size(full),
        "inframe_wh": _size(inframe),
        "visible_wh": _size(visible),
        "full_px": len(full),
        "inframe_px": len(inframe),
        "visible_px": len(visible),
        "outside_frame_px": len(full) - len(inframe),
        "closer_px": closer,
        "farther_px": int(np.count_nonzero(valid & (delta > tolerance_mm))),
        "invalid_px": int(np.count_nonzero(~valid)),
        "clipped_fraction": 1 - len(inframe) / len(full) if len(full) else None,
        "closer_fraction_inframe": closer / len(inframe) if len(inframe) else None,
        "visible_fraction_inframe": len(visible) / len(inframe)
        if len(inframe)
        else None,
        "visible_fraction_image": len(visible) / (w * h),
        "selections": [
            _score_point(p, depth, k, origin, axes, tiers, visible, top_world)
            for p in points
        ],
    }


def summarize(frames):
    summary = {}
    for name in CAMERAS:
        views = [f[name] for f in frames]
        stats = {}
        for view in views:
            for p in view["selections"]:
                group = stats.setdefault(p["kind"], {"total": 0, "hits": 0})
                group["total"] += 1
                group["hits"] += int(p["hit_visible"])
                for field, value in p.items():
                    if value is not None and field.endswith(("_px", "_mm")):
                        group.setdefault(field, []).append(value)
        for group in stats.values():
            for field, values in list(group.items()):
                if isinstance(values, list):
                    group[field] = {
                        "n": len(values),
                        "median": float(np.median(values)),
                        "max": float(max(values)),
                    }
        summary[name] = {
            "frames_with_any_support": sum(v["visible_px"] > 0 for v in views),
            "median_visible_px": float(np.median([v["visible_px"] for v in views])),
            "selection_stats": stats,
        }
    return summary


def audit(run, cabinet, trace, *, tolerance_mm=2.0, extra=()):
    from pxr import Usd

    tiers = cylinders(Usd.Stage.Open(str(cabinet)))
    track = {}
    with trace.open() as stream:
        for row in map(json.loads, stream):
            step = row["step_id"]
            if track and step <= next(reversed(track)):
                raise ValueError("physics steps must increase")
            track[step] = row["puck"]
    steps = list(track)
    events = json.loads((run / "events.json").read_text())
    files = sorted(
        (p for p in (run / "frames").glob("*.json") if p.stem.isdigit()),
        key=lambda p: int(p.stem),
    )
    if not files or len(files) not in (len(events), len(events) + 1):
        raise ValueError(
            "expected one capture per event and an optional final observation"
        )
    extras = {}
    for point in extra:
        index = point["frame"]
        if index < 0 or index >= len(files):
            raise ValueError("external selection references missing frame")
        extras.setdefault(index, []).append(point)
    frames = []
    for index, path in enumerate(files):
        step = json.loads(path.read_text())["step_id"]
        event = events[index] if index < len(events) else {}
        if index != int(path.stem) or (event and event["step_id"] != step):
            raise ValueError(f"event/frame mismatch at {index}")
        center, rotation, bracket = pose_at(track, steps, step)
        points = selections(event)
        for p in extras.get(index, []):
            points[p["camera"]].append(dict(p, kind="external_selection"))
        record = {"frame": index, "step_id": step, "bracket": bracket}
        for name in CAMERAS:
            with np.load(
                path.with_name(f"{path.stem}-{name}.npz"), allow_pickle=False
            ) as f:
                if f["step_id"].item() != step:
                    raise ValueError(f"unsynchronized {name} at {index}")
                record[name] = evaluate(
                    f["depth"],
                    f["K"],
                    f["T"],
                    center,
                    rotation,
                    tiers,
                    points[name],
                    tolerance_mm,
                )
        frames.append(record)
    return {
        "method": "USD cylinder rays and measured optical Z. Linear translation and spherical rotation interpolation.",
        "limits": "Depth agreement estimates visibility. Closer returns may indicate occlusion. Edges, tessellation and trace interpolation can change counts. Only model_pixel is a model selection.",
        "tolerance_mm": tolerance_mm,
        "frame_count": len(frames),
        "event_count": len(events),
        "max_bracket_shift_mm": max(f["bracket"]["shift_mm"] for f in frames),
        "max_bracket_angle_deg": max(f["bracket"]["angle_deg"] for f in frames),
        "summary": summarize(frames),
        "frames": frames,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "run", type=Path, help="Completed run containing frames/ and events.json"
    )
    parser.add_argument(
        "--cabinet", type=Path, required=True, help="Matching cabinet USD"
    )
    parser.add_argument(
        "--trace", type=Path, help="Defaults to trace.jsonl or episode.jsonl in the run"
    )
    parser.add_argument(
        "--points",
        type=Path,
        help="Optional JSON array of {frame,camera,xy:[u,v]} or {frame,camera,norm1000:[x,y]}",
    )
    parser.add_argument("--tolerance-mm", type=float, default=2.0)
    parser.add_argument("--out", type=Path, help="Write JSON here instead of stdout")
    args = parser.parse_args()
    trace = args.trace or args.run / "trace.jsonl"
    if not args.trace and not trace.exists():
        trace = args.run / "episode.jsonl"
    extra = json.loads(args.points.read_text()) if args.points else ()
    report = audit(
        args.run, args.cabinet, trace, tolerance_mm=args.tolerance_mm, extra=extra
    )
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(text + "\n")
    else:
        print(text)


if __name__ == "__main__":
    main()

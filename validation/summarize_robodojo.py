"""Summarize eight fresh Kit pickup runs in command-line order.

    python validation/summarize_robodojo.py results/repeat{1..8}/result.json --out summary.json

Only the launcher can observe is_episode_end(). Here we cross-check its terminal
record, controller result and samples. A missing or invalid file keeps its slot
and fails the command. A completed episode with zero reward is valid evidence.
"""

import argparse
import json
import math
from pathlib import Path
import re

import numpy as np


LAYOUT = "Assets/Eval_Layout/RoboDojo/arx_x5/0/general_pickup_0.json"
LAYOUT_SHA = "7d8ff4adb75e08ac7c7bdb0f8a0429cd7fedd6c9138a074d9f143c0fb8761ddd"
VERSIONS = ("robodojo_revision", "assets_revision", "isaacsim", "isaaclab", "torch", "device")


class InvalidRun(ValueError):
    pass


def require(ok, reason):
    if not ok:
        raise InvalidRun(reason)


def array(data, *shape):
    a = np.asarray(data)
    require(a.shape == shape and a.dtype.kind in "fiu" and np.isfinite(a).all(), "invalid numeric sample")
    return a.astype(float)


def parse_run(d):
    require(d["integration"] == "passed", "integration failed or unfinished")
    require(d["mode"] == "pickup" and d["task"] == "general_pickup" and d["robot"] == "DACH_TRON2A"
            and d["layout"] == LAYOUT and d["layout_sha256"] == LAYOUT_SHA and d["cameras"] is False
            and d["dt_s"] == .001 and d["fixed_base"] is True, "unexpected configuration")
    versions = {key: d[key] for key in VERSIONS}
    for key, value in versions.items():
        pattern = r"[0-9a-f]{40}" if key.endswith("revision") else r"[a-zA-Z0-9.+:_-]+"
        require(re.fullmatch(pattern, value) and value != "unknown", "invalid version or device")
    base, rot = array(d["base_xyz"], 3), array(d["base_wxyz"], 4)
    root = array(d["root_xyz"], 3)
    require(np.allclose(root, base, atol=.001, rtol=0) and abs(np.linalg.norm(rot) - 1.) < 1e-5,
            "base pose mismatch")
    objects, target = d["initial_objects"], d["target"]
    require(d["rigid_count"] == len(objects) == 9 and target in objects
            and re.fullmatch(r"scissor_[0-9_]+", target), "invalid object set")
    poses = array([objects[name] for name in sorted(objects)], 9, 7)
    require(np.allclose(np.linalg.norm(poses[:, 3:], axis=1), 1., atol=1e-4), "invalid orientation")
    ep, motion, samples = d["episode"], d["motion_at_end"], d["samples"]
    first, last = ep["initial"], ep["final"]
    uid, steps = first["episode_id"], ep["physics_steps"]
    require(type(uid) is int and uid > 0 and uid == last["episode_id"] == motion["episode_id"]
            == ep["health"]["episode_id"], "episode identity mismatch")
    require(ep["task"] == d["task"] and ep["target"] == target, "task or target changed")
    require(first["step_id"] == 0 and first["sim_time_s"] == 0 and last["step_id"] == steps
            and type(steps) is int and 0 < steps <= 8000 and steps % 40 == 0
            and math.isclose(last["sim_time_s"], steps * .001)
            and ep["actions"] == len(samples) == steps // 40
            and [s["step"] for s in samples] == list(range(0, steps, 40)), "inconsistent step counts")
    require(motion["operation"] == "servo_j" and motion["target_group"] == 0
            and motion["published_frames"] >= 2 and last["command_seq"] > first["command_seq"],
            "missing left-arm ServoJ feedback")
    stopped = motion["status"] == "reset" and motion["reason"] == "episode_ended"
    reached = motion["status"] == "reached"
    require((stopped or reached) and motion["reached"] is reached, "unexpected motion termination")
    q0, dq0 = array(first["q"], 16), array(first["dq"], 16)
    q = array([s["q"] for s in samples], len(samples), 7)
    xyz = array([s["scissors_xyz"] for s in samples], len(samples), 3)
    grip0 = array(samples[0]["sliders_m"], 2)
    require(np.array_equal(q[0], q0[:7]) and np.array_equal(xyz[0], objects[target][:3])
            and np.array_equal(xyz[0], d["target_xyz"]) and xyz[0, 2] == ep["initial_z_m"],
            "initial frame mismatch")
    lift, other, reward = array([ep["lift_m"], d["other_rise_m"], ep["reward"]], 3).tolist()
    rises = array([s["max_other_rise_m"] for s in samples], len(samples))
    require(other >= rises.max(), "unreported distractor lift")
    require(ep["done"] is True and ep["truncated"] is False and type(ep["success"]) is bool
            and reward == float(ep["success"]) and (not ep["success"] or lift > .1),
            "inconsistent terminal result")
    filtered = ep["success"] and other <= .05
    require(d["pickup_passed"] is filtered, "inconsistent additional pickup filter")
    row = dict(episode_id=uid, actions=ep["actions"], sim_s=round(steps * .001, 3),
               lift_m=lift, other_rise_m=other, task_reward=reward, pickup_passed=filtered,
               motion_end="reset/episode_ended" if stopped else "reached")
    signature = (versions, d["base_xyz"], d["base_wxyz"], d["joints"], target, sorted(objects))
    return signature, row, (root, poses, q0, dq0, grip0, q, xyz)


def compare(records):
    # Every validated trace starts at zero and advances by exactly 40 steps.
    count = min(len(record[-1]) for record in records)
    roots, poses, q0, dq0, grip0, q, xyz = (
        np.stack([a[:count] if i >= 5 else a for a in column])
        for i, column in enumerate(zip(*records))
    )

    def distance(x):
        return float(np.linalg.norm(x - x[0], axis=-1).max())

    def deviation(x):
        return float(np.abs(x - x[0]).max())

    quat = poses[:, :, 3:]
    quat /= np.linalg.norm(quat, axis=-1, keepdims=True)
    # q and -q describe the same pose. Chord length is stable near zero.
    chord = np.minimum(np.linalg.norm(quat - quat[0], axis=-1), np.linalg.norm(quat + quat[0], axis=-1))
    return dict(initial_root_m=distance(roots), initial_object_m=distance(poses[:, :, :3]),
                initial_object_angle_rad=4 * math.asin(chord.max() / 2), initial_q_rad=deviation(q0),
                initial_dq_rad_s=deviation(dq0), initial_slider_m=deviation(grip0),
                common_frames=count, common_last_step=(count - 1) * 40,
                left_arm_rad=deviation(q), scissors_m=distance(xyz))


def summarize(files):
    require(len(files) == 8, "expected eight files")
    rows, seen, records = [], set(), []
    reference = None
    for index, path in enumerate(files, 1):
        row = dict(run=index)
        rows.append(row)
        try:
            signature, metrics, data = parse_run(json.loads(Path(path).read_text()))
            require(metrics["episode_id"] not in seen, "duplicate episode_id")
            if not records:
                reference = signature
            require(signature == reference, "configuration or object identities changed")
            seen.add(metrics["episode_id"])
            records.append(data)
            row.update(metrics)
        except InvalidRun as exc:
            row["invalid"] = str(exc)
        except (OSError, ValueError, TypeError, IndexError, KeyError, OverflowError):
            row["invalid"] = "unreadable or malformed report"
    result = dict(status="complete" if len(records) == 8 else "invalid", attempted=len(rows),
                  valid=len(records), task_successes=sum(r.get("task_reward") == 1. for r in rows),
                  filtered_successes=sum(r.get("pickup_passed", False) for r in rows), runs=rows)
    if records:
        result.update(layout_sha256=LAYOUT_SHA, versions=reference[0], target=reference[4],
                      fixed_base=True, rigid_count=9, command="left ServoJ", sample_hz=25,
                      reference_run=next(r["run"] for r in rows if "invalid" not in r),
                      max_differences_from_reference=compare(records))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs=8)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = summarize(args.files)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    if report["status"] != "complete":
        raise SystemExit(1)

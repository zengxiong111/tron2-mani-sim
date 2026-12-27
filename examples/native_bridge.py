"""Live sensor bridge. Keep PhysX object transforms and verdict on the simulator host."""

import json
import socket
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

JOINTS = [
    f"{j}_{side}_Joint"
    for side in "LR"
    for j in (
        "proximal_pitch",
        "proximal_roll",
        "proximal_yaw",
        "elbow",
        "wrist_yaw",
        "wrist_pitch",
        "wrist_roll",
    )
]
JOINTS += ["head_pitch_Joint", "head_yaw_Joint"]


def transform(xyz, quat):
    T = np.eye(4)
    T[:3, 3] = xyz
    T[:3, :3] = Rotation.from_quat(np.roll(quat, -1)).as_matrix()
    return T


def camera_specs(row, profile, root, names):
    """Forward kinematics at one PhysX sample, with calibration only on optical chains."""
    joints = dict(zip(JOINTS, row["q"], strict=True))
    base = transform(row["base_pose"][:3], row["base_pose"][3:])
    specs = {}
    for name in names:
        cam = profile["cameras"][name]
        correction = cam["joint_compensation"] or {}
        target = cam["parent_link"]
        branch = root.find(f".//body[@name='{target}']")
        if branch is None:
            raise ValueError("camera parent missing")
        T = base.copy()
        parent = root
        while branch is not parent:
            body = next(b for b in parent.findall("body") if branch in b.iter("body"))
            T = T @ transform(
                np.fromstring(body.get("pos", "0 0 0"), sep=" "),
                np.fromstring(body.get("quat", "1 0 0 0"), sep=" "),
            )
            j = body.find("joint")
            if j is not None:
                key = j.get("name")
                angle = joints[key] + (
                    correction["offset_rad"]
                    if key == correction.get("joint_name")
                    else 0.0
                )
                axis = np.fromstring(j.get("axis"), sep=" ")
                if np.any(np.fromstring(j.get("pos", "0 0 0"), sep=" ")):
                    raise ValueError("unexpected nonzero origin")
                T[:3, :3] = (
                    T[:3, :3]
                    @ Rotation.from_rotvec(
                        angle * axis / np.linalg.norm(axis)
                    ).as_matrix()
                )
            parent = body
        specs[name] = {
            "T": (T @ cam["T_parent_camera_cv"]).tolist(),
            "K": cam["camera_matrix"],
            "w": cam["image_size"][0],
            "h": cam["image_size"][1],
        }
    return specs


def exchange(path, req):
    with socket.socket(socket.AF_UNIX) as sock:
        sock.settimeout(180)
        sock.connect(str(path))
        sock.sendall(json.dumps(req, allow_nan=False).encode() + b"\n")
        with sock.makefile("rb") as f:
            result = json.loads(f.readline(16000000))
    if "error" in result:
        raise RuntimeError(result["error"])
    return result


def handle(req, profile, root):
    op = req["op"]
    if op not in {"capture", "state", "move", "drive", "gripper", "wait"}:
        raise ValueError("unknown sensor or motor operation")
    r = exchange("isaac.sock", {"op": "state"} if op == "capture" else req)
    out = {
        k: r[k]
        for k in (
            "q",
            "base_pose",
            "mobile_q",
            "mobile",
            "step_id",
            "sim_time_s",
            "openings",
            "jaws_m",
            "net_jaw_contacts_n",
            "requested_openings",
        )
    }
    if "motion" in r:
        out["motion"] = {
            k: r["motion"][k] for k in ("reached", "status", "joint_error_rad")
        }
    if op == "capture":
        cams = camera_specs(r, profile, root, req["names"])
        payload = {
            k: r[k] for k in ("q", "base_pose", "mobile_q", "step_id", "jaws_m", "puck")
        }
        response = exchange("vision.sock", dict(payload, cameras=cams))
        if (
            response["step_id"] != r["step_id"]
            or response["frames"].keys() != cams.keys()
        ):
            raise ValueError("missing or mismatched exposure")
        out["frames"] = {
            name: {**cams[name], **f} for name, f in response["frames"].items()
        }
    return out


def main():
    profile = json.loads(Path("camera_profile.json").read_text())
    root = ET.parse("dam.xml").find("worldbody/body[@name='base_Link']")
    for line in sys.stdin:
        try:
            result = handle(json.loads(line), profile, root)
        except (
            ValueError,
            KeyError,
            TypeError,
            OSError,
            RuntimeError,
            IndexError,
        ) as exc:
            result = {"error": repr(exc)}
        print(json.dumps(result, separators=(",", ":"), allow_nan=False), flush=True)


if __name__ == "__main__":
    main()

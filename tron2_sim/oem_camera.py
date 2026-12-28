"""TRON2 deployment calibration for rectified RGB-D, without importing the SDK.

MuJoCo supplies the arm FK. Calibration is data only: no Python code from the
calibration checkout is executed. The same mount correction is used for the
render and its optical pose. Encoder values and the physical scene stay intact.
"""

import hashlib
import json
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from .protocol import NAMES

_CONVENTION = (
    "T_parent_camera_cv maps OpenCV optical frame (+x right, +y down, +z forward)"
    " to parent_link in meters"
)
_MOUNTS = {
    "head": ("d455_depth", "head_pitch_Link"),
    "left_wrist": ("d405_left", "wrist_roll_L_Link"),
    "right_wrist": ("d405_right", "wrist_roll_R_Link"),
}
_PROFILE = "tron2_camera_profile"


def _resolve(calibration):
    selected = (
        calibration
        if calibration is not None
        else os.environ.get("TRON2_CAMERA_BUNDLE")
    )
    if selected is not None:
        if selected == "nominal":
            return None
        return Path(selected).expanduser()
    for folder in (
        "tron2_camera_calibration",
        ".local/share/tron2/active",
    ):
        path = (
            Path.home()
            / folder
            / "sp_vision/data/final_calibration_20261209/calibration_bundle.json"
        )
        if path.is_file():
            return path
    return None


def _entry(directory, name, entry):
    from .observation import _rigid_transform

    sensor, parent = _MOUNTS[name]
    intr = json.loads((directory / entry["intrinsics_file"]).read_bytes())
    ext = json.loads((directory / entry["extrinsics_file"]).read_bytes())
    if any(source["passed"] is not True for source in (entry["metrics"], intr, ext)):
        raise ValueError(f"unverified {name} calibration")
    size = entry["image_size"]
    K = np.asarray(entry["camera_matrix"], dtype=float)
    distortion = np.asarray(entry["distortion"], dtype=float).ravel()
    if (
        len(size) != 2
        or any(type(n) is not int or n < 1 for n in size)
        or K.shape != (3, 3)
        or not np.isfinite(K).all()
        or min(K[0, 0], K[1, 1]) <= 0
        or K[0, 1] != 0
        or K[1, 0] != 0
        or not np.allclose(K[2], [0, 0, 1])
        or distortion.size not in (4, 5, 8, 12, 14)
        or not np.isfinite(distortion).all()
        or intr["image_size"] != size
        or not np.array_equal(intr["camera_matrix"], K)
        or not np.array_equal(np.ravel(intr["distortion"]), distortion)
    ):
        raise ValueError(f"inconsistent {name} intrinsics")
    T = _rigid_transform(entry["T_parent_camera_cv"], name)
    correction = entry.get("joint_compensation")
    if name == "head":
        kind, link, mount = (
            "sp_vision_pitch_camera_extrinsics",
            "pitch_link",
            "T_pitch_camera",
        )
        if correction is not None or set(ext["head_joint_names"]) != set(NAMES[14:]):
            raise ValueError("unexpected head joint profile")
    else:
        kind, link, mount = (
            f"sp_vision_{name}_extrinsics",
            "mount_link",
            "T_wrist_roll_camera",
        )
        if (
            ext.get("joint_compensation") != correction
            or ext["camera_frame"] != intr["camera_frame"]
        ):
            raise ValueError(f"inconsistent {name} FK profile")
        if correction is not None:
            joint, offset = correction["joint_name"], correction["offset_rad"]
            joints = NAMES[:7] if name == "left_wrist" else NAMES[7:14]
            if (
                joint not in joints
                or type(offset) not in (int, float)
                or not math.isfinite(offset)
            ):
                raise ValueError(f"invalid {name} joint compensation")
            correction = {"joint_name": joint, "offset_rad": offset}
    if (
        entry["parent_link"] != parent
        or ext[link] != parent
        or ext["kind"] != kind
        or not np.array_equal(ext[mount], T)
    ):
        raise ValueError(f"inconsistent {name} camera mount")
    return {
        "name": sensor,
        "source": "deployment_bundle",
        "image_size": size,
        "camera_matrix": K.tolist(),
        "T_parent_camera_cv": T.tolist(),
        "parent_link": parent,
        "joint_compensation": correction,
    }


def load_camera_bundle(bundle):
    """Validate the deployment v1 export against all six measured source JSON files.

    Like the deployment observer, output rectified images using the original K.
    Raw distortion coefficients are validated but never applied to rectified pixels.
    """
    path = Path(bundle).expanduser()
    raw = path.read_bytes()
    doc = json.loads(raw)
    if (
        not isinstance(doc, dict)
        or doc.get("schema_version") != 1
        or doc.get("frame_convention") != _CONVENTION
        or not isinstance(doc.get("robot_accid"), str)
        or not doc["robot_accid"]
    ):
        raise ValueError("invalid TRON2 camera calibration bundle")
    try:
        cameras = {
            name: _entry(path.parent, name, doc["cameras"][name]) for name in _MOUNTS
        }
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError("incomplete camera calibration") from exc
    return {
        "source": "deployment_bundle",
        "bundle_sha256": hashlib.sha256(raw).hexdigest(),
        "cameras": cameras,
    }


def configure_cameras(tree, calibration):
    """Override nominal mounts when a bundle exists. Invalid explicit paths fail closed."""
    path = _resolve(calibration)
    if path is None:
        return
    profile = load_camera_bundle(path)
    # The solid CAD head cover does not model a lens aperture. Reserve group
    # 3 for this visual mesh so only its own camera can see through it.
    for geom in tree.findall(".//body[@name='head_pitch_Link']/geom[@class='visual']"):
        geom.set("group", "3")
    # A centered overscan covers each measured rectified image, including
    # off-axis principal points and non-square pixels. Resample only once.
    width = height = 0
    for info in profile["cameras"].values():
        w, h = info["image_size"]
        K = np.asarray(info["camera_matrix"])
        f = max(K[0, 0], K[1, 1])
        width = max(
            width, math.ceil(2 * max(K[0, 2], w - 1 - K[0, 2]) * f / K[0, 0]) + 2
        )
        height = max(
            height, math.ceil(2 * max(K[1, 2], h - 1 - K[1, 2]) * f / K[1, 1]) + 2
        )
    profile["render_size"] = [width, height]
    for info in profile["cameras"].values():
        name = info["name"]
        cam = tree.find(f".//camera[@name='{name}']")
        T = np.asarray(info["T_parent_camera_cv"])
        K = np.asarray(info["camera_matrix"])
        cam.set("pos", " ".join(map(str, T[:3, 3])))
        cam.set("xyaxes", " ".join(map(str, np.r_[T[:3, 0], -T[:3, 1]])))
        cam.set(
            "fovy",
            str(math.degrees(2 * math.atan(height / (2 * max(K[0, 0], K[1, 1]))))),
        )
    custom = tree.find("custom")
    if custom is None:
        custom = ET.SubElement(tree, "custom")
    ET.SubElement(
        custom, "text", name=_PROFILE, data=json.dumps(profile, separators=(",", ":"))
    )
    return profile


def measured_profile(model):
    """Read only the selected numeric camera profile from a compiled MuJoCo model."""
    import mujoco as mj

    i = mj.mj_name2id(model, mj.mjtObj.mjOBJ_TEXT, _PROFILE)
    if i < 0:
        return None
    start = model.text_adr[i]
    return json.loads(model.text_data[start : start + model.text_size[i] - 1])


def camera_profile(model, *, width=640, height=480):
    """Return the harness profile. Width and height apply only to nominal cameras."""
    import mujoco as mj

    profile = measured_profile(model)
    if profile is not None:
        return profile
    cameras = {}
    for name, (sensor, parent) in _MOUNTS.items():
        i = model.camera(sensor).id
        f = height / (2 * math.tan(math.radians(model.cam_fovy[i]) / 2))
        K = [[f, 0.0, (width - 1) / 2], [0.0, f, (height - 1) / 2], [0.0, 0.0, 1.0]]
        matrix = np.empty(9)
        mj.mju_quat2Mat(matrix, model.cam_quat[i])
        T = np.eye(4)
        T[:3, :3] = matrix.reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
        T[:3, 3] = model.cam_pos[i]
        source = (
            "V2.8.7 DACH robot.xml"
            if name == "head"
            else "nominal D405 optical axis through LimX stereo aperture"
        )
        cameras[name] = {
            "name": sensor,
            "parent_link": parent,
            "image_size": [width, height],
            "camera_matrix": K,
            "T_parent_camera_cv": T.tolist(),
            "source": source,
            "joint_compensation": None,
        }
    return {"source": "simulation_defaults", "bundle_sha256": None, "cameras": cameras}


def _correct_pose(model, data, T, correction):
    if correction:
        # Adding an upstream revolute-joint offset rotates its entire
        # downstream chain about the current world-space joint anchor.
        j = model.joint(correction["joint_name"]).id
        x, y, z = data.xaxis[j]
        skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
        a = correction["offset_rad"]
        R = np.eye(3) + math.sin(a) * skew + (1 - math.cos(a)) * (skew @ skew)
        T[:3, :3] = R @ T[:3, :3]
        T[:3, 3] = data.xanchor[j] + R @ (T[:3, 3] - data.xanchor[j])
    return T


def camera_pose_cv(model, data, name):
    """Return T_world_camera_cv after FK, including any measured joint compensation."""
    if data.model is not model or name not in _MOUNTS:
        raise ValueError("expected matching model, data and deployment camera name")
    info = camera_profile(model)["cameras"][name]
    link = data.body(info["parent_link"])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = link.xmat.reshape(3, 3), link.xpos
    return _correct_pose(
        model, data, T @ info["T_parent_camera_cv"], info["joint_compensation"]
    )

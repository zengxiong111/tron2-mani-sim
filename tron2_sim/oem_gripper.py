"""Offline LimX DACH grasper geometry for Fast-RUA-TRON2 pose replay.

Uses the deployment repository's robot_grasper.xml, mesh manifest and STL files
as external assets. No controller or SDK. The prescribed linkage reproduces
the collision preview, not soft contact, motor effort or encoder calibration.
"""

import hashlib
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from .motion import finite_values
from .protocol import NAMES

DEFAULT_ROOT = Path(
    os.environ.get(
        "TRON2_OEM_ROOT",
        Path(__file__).resolve().parents[1] / "runtime/build/oem/DACH_TRON2A",
    )
)
# bcTiann/Fast-RUA-TRON2 67b8b5f, LimX tron2-robot-description 9939c22.
_MANIFEST_SHA256 = "bdf2cc82011e3d2e8be8e19eadf97340dbcd092fd7b05746f4e2520c13f761d8"
_ARMS = {"left": "L", "right": "R"}
_WRIST_TO_TCP = np.array([-0.0338, 0.0, -0.2125])
_OFFSETS_MM = (30, 42)
_OPEN_RAD = 0.72


def _verified_xml(root):
    manifest = (root / "mujoco_meshes.json").read_bytes()
    if hashlib.sha256(manifest).hexdigest() != _MANIFEST_SHA256:
        raise ValueError("expected the pinned Fast-RUA-TRON2 mujoco_meshes.json")
    info = json.loads(manifest)
    xml = root / "xml/robot_grasper.xml"
    if (
        hashlib.sha256(xml.read_bytes()).hexdigest()
        != info["upstream"]["robot_xml_sha256"]
    ):
        raise ValueError("robot_grasper.xml checksum mismatch")
    for name, entry in info["meshes"].items():
        path = root / "meshes" / name
        if (
            path.stat().st_size != entry["size_bytes"]
            or hashlib.sha256(path.read_bytes()).hexdigest() != entry["sha256"]
        ):
            raise ValueError(f"{name} size or checksum mismatch")
    return xml


def _site(body, name, pos):
    ET.SubElement(
        body,
        "site",
        name=name,
        pos=" ".join(map(str, pos)),
        size=".001",
        rgba="0 0 0 0",
    )


def _add_tabletop(tree):
    """Static preview at the model's initial base pose. Blocks cannot be lifted."""
    world = tree.find("worldbody")
    base = world.find("body[@name='base_Link']")
    top = float(base.get("pos").split()[2]) - 0.48
    ET.SubElement(
        world,
        "geom",
        name="table",
        type="box",
        group="1",
        size=".33 .55 .02",
        pos=f".50 0 {top - 0.02}",
        rgba=".59 .48 .35 1",
    )
    for name, y, color in (
        ("red_block", 0.14, ".91 .045 .025 1"),
        ("blue_block", -0.14, ".025 .15 .93 1"),
    ):
        ET.SubElement(
            world,
            "geom",
            name=name,
            type="box",
            group="1",
            size=".02 .02 .02",
            pos=f".47 {y} {top + 0.02}",
            rgba=color,
        )


def load_oem_model(
    root=DEFAULT_ROOT, *, cameras=False, tabletop=False, calibration=None
):
    """Verify the local DACH_TRON2A directory and return a MuJoCo MjModel.

    Preserve the original floating base, joint order, four-bar constraints,
    inertias and collision meshes. Optional cameras use a deployment bundle
    when available. Pass calibration="nominal" for stock head and illustrative
    wrist mounts, or a path to select a measured bundle explicitly.
    The optional table and two fixed blocks are for static previews only.
    """
    if calibration is not None and not cameras:
        raise ValueError("calibration requires cameras=True")
    return _compile(_model_tree(root, cameras, tabletop, calibration), cameras)


def _model_tree(root, cameras, tabletop, calibration=None):
    xml = _verified_xml(Path(root))
    tree = ET.parse(xml).getroot()
    tree.find("compiler").set("meshdir", str((xml.parent / "../meshes").resolve()))
    for arm, side in _ARMS.items():
        wrist = tree.find(f".//body[@name='wrist_roll_{side}_Link']")
        _site(wrist, f"sdk_tcp_{arm}", _WRIST_TO_TCP)
        for offset in _OFFSETS_MM:
            _site(
                wrist, f"grasp{offset}_{arm}", _WRIST_TO_TCP - [0.0, 0.0, offset / 1000]
            )
        # Center of each distal sample row in deployment self_collision.py.
        for finger, sign in (("left", -1), ("right", 1)):
            jaw = wrist.find(f".//body[@name='grasper_{side}_jaw_{finger}_Link']")
            _site(jaw, f"tip_{arm}_{finger}", [0.0, sign * 0.007, -0.0666])
    if tabletop:
        _add_tabletop(tree)
    if cameras:
        # V2.8.7 robot.xml: head_pitch -> d455_Link -> d455_depth.
        head = tree.find(".//body[@name='head_pitch_Link']")
        ET.SubElement(
            head,
            "camera",
            name="d455_depth",
            pos=".05745 .0175 .0444",
            xyaxes="0 -1 0 0 0 1",
            fovy="70.840779",
        )
        # Approximate each lens by the deployment preview's nominal D405
        # housing center. Aim at grasp30, with image right along wrist -Y.
        # The real optical transforms must come from device calibration.
        center = np.array([0.073195, 0.0, -0.089676])
        forward = _WRIST_TO_TCP - [0.0, 0.0, 0.03] - center
        right = np.array([0.0, -1.0, 0.0])
        up = np.cross(right, forward)
        for arm, side in _ARMS.items():
            wrist = tree.find(f".//body[@name='wrist_roll_{side}_Link']")
            ET.SubElement(
                wrist,
                "camera",
                name=f"d405_{arm}",
                fovy="60",
                pos=" ".join(map(str, center)),
                xyaxes=" ".join(map(str, np.r_[right, up])),
            )
        from .oem_camera import configure_cameras

        configure_cameras(tree, calibration)
        # Exclude overlaid collision proxies and mocap axes from camera images.
        # Physical contact properties and the underlying visual meshes stay intact.
        for geom in tree.findall("worldbody//geom"):
            if geom.get("class") == "collision" or geom.get("name", "").startswith(
                "target_"
            ):
                geom.set("rgba", "0 0 0 0")
    return tree


def _compile(tree, cameras):
    import mujoco as mj

    model = mj.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    width, height = 640, 480
    if cameras:
        from .oem_camera import measured_profile

        profile = measured_profile(model)
        if profile:
            width, height = profile["render_size"]
        # The floor expands the default near plane to 20 cm, past the jaws.
        model.vis.map.znear = 0.005 / model.stat.extent
        model.vis.map.zfar = 10.0 / model.stat.extent
    model.vis.global_.offwidth = max(640, width, model.vis.global_.offwidth)
    model.vis.global_.offheight = max(480, height, model.vis.global_.offheight)
    return model


def set_oem_pose(model, data, q16, openings):
    """Replay measured NAMES-order radians and (left, right) openings in [0, 1].

    Preserves the base pose. Updates FK and contacts without advancing time.
    This is for stand-alone kinematic snapshots, not a physics control loop.
    """
    import mujoco as mj

    if data.model is not model:
        raise ValueError("expected data belonging to this model")
    q = finite_values(q16, len(NAMES), "q16")
    gaps = finite_values(openings, 2, "openings")
    if not all(0 <= value <= 1 for value in gaps):
        raise ValueError("openings must be in [0, 1]")
    # Dynamic scenes may weld both head links at their configured angles.
    fixed_head = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, NAMES[14]) < 0
    names = NAMES[:14] if fixed_head else NAMES
    for name, value in zip(names, q):
        data.joint(name).qpos[0] = value
    _initialize_linkages(model, data, gaps)


def _initialize_linkages(model, data, gaps):
    import mujoco as mj

    for side, opening in zip(_ARMS.values(), gaps):
        data.joint(f"grasper_base_{side}_Joint").qpos[0] = 0.0
        angle = _OPEN_RAD * opening
        for joint in (
            "drive",
            "bar_left",
            "bar_right",
            "crank_right",
            "tip_left",
            "tip_right",
        ):
            data.joint(f"grasper_{side}_{joint}_Joint").qpos[0] = (
                -angle if joint.startswith("tip_") else angle
            )
    # Keep the OEM nut and jaw reference sensors consistent with each drive.
    for i in np.flatnonzero(model.eq_type == mj.mjtEq.mjEQ_JOINT):
        dst, src = model.jnt_qposadr[[model.eq_obj1id[i], model.eq_obj2id[i]]]
        data.qpos[dst] = np.polynomial.polynomial.polyval(
            data.qpos[src], model.eq_data[i, :5]
        )
    mj.mj_forward(model, data)


def measure_gripper(data, arm, *, grasp_offset_mm=30):
    """Return JSON-ready poses in base_Link metres after set_oem_pose.

    jaw_poses maps left/right fingers to [x,y,z,qw,qx,qy,qz]. tips_m uses
    that order. tip_gap_m is the distance between the two preview markers.
    mesh_gap_m is MuJoCo's signed convex collision distance. Neither distance
    represents a measured hardware encoder width or a grasp verdict.
    """
    import mujoco as mj

    if (
        arm not in _ARMS
        or type(grasp_offset_mm) is not int
        or grasp_offset_mm not in _OFFSETS_MM
    ):
        raise ValueError("expected left/right and a 30 or 42 mm grasp offset")
    model, side = data.model, _ARMS[arm]
    base = data.body("base_Link")
    R = base.xmat.reshape(3, 3).T

    def point(node):
        return R @ (node.xpos - base.xpos)

    def quaternion(node):
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, (R @ node.xmat.reshape(3, 3)).ravel())
        return quat.tolist()

    tips, geoms, jaws = [], [], {}
    for finger in ("left", "right"):
        jaw = data.body(f"grasper_{side}_jaw_{finger}_Link")
        jaws[finger] = point(jaw).tolist() + quaternion(jaw)
        tips.append(point(data.site(f"tip_{arm}_{finger}")))
        (geom,) = np.flatnonzero(
            (model.geom_bodyid == jaw.id) & (model.geom_contype != 0)
        )
        geoms.append(geom)
    sdk = data.site(f"sdk_tcp_{arm}")
    return {
        "opening": float(data.joint(f"grasper_{side}_drive_Joint").qpos[0] / _OPEN_RAD),
        "sdk_tcp_m": point(sdk).tolist(),
        "quaternion_wxyz": quaternion(sdk),
        "grasp_offset_mm": grasp_offset_mm,
        "grasp_m": point(data.site(f"grasp{grasp_offset_mm}_{arm}")).tolist(),
        "jaw_poses": jaws,
        "tips_m": np.asarray(tips).tolist(),
        "tip_gap_m": float(np.linalg.norm(tips[0] - tips[1])),
        "mesh_gap_m": mj.mj_geomDistance(model, data, *geoms, 0.2, None),
    }

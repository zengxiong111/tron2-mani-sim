"""Mount LimX wrist CAD and the deployment collision volumes on TRON2."""

import math
import os
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

# limxdynamics/tron2-robot-description 0b68a82, DACH robot_grasper.urdf.
# Each *_cam.STL is the complete wrist in the wrist_roll link frame. Only
# these two connected components are absent from the deployment MJCF.
# Face ranges are valid ONLY for the byte-identical binary STLs below.
_PARTS = {
    "L": (
        "f64792ca92b2626a17735b7534e1ee586dcbf2e7b59e12a1a57c0a6b5648fff1",
        slice(14956, 15908),
        slice(15908, 17416),
    ),
    "R": (
        "6b7ec55e9eb01f5733c9cf63a94eef18dbff7a93ee29fa4822cc3f7126164954",
        slice(27614, 28566),
        slice(26106, 27614),
    ),
}
_CENTER = np.array([0.073195, 0.0, -0.089676])
_C, _S = math.cos(math.radians(15)), math.sin(math.radians(15))
_MOUNT = np.array([[_C, 0, _S], [0, 1, 0], [-_S, 0, _C]])
# Calibrated optical origin -> housing centre in OpenCV axes (metres).
_OFFSET = np.array([0.009, 0.0, -0.0078])
_PLATE = np.array([0.04245, 0.0, -0.07625])


def _meshes(tree, dam_xml):
    override = os.getenv("TRON2_DACH_MESHES")
    choices = [Path(tree.find("compiler").get("meshdir"))]
    dam = dam_xml or os.getenv("DAM_XML")
    if dam:
        choices.insert(
            0, Path(dam).resolve().parent.parent.parent / "DACH_TRON2A/meshes"
        )
    if override:
        choices = [Path(override).expanduser()]
    for folder in choices:
        files = {s: folder / f"wrist_roll_{s}_Link_cam.STL" for s in _PARTS}
        if override or any(path.exists() for path in files.values()):
            return files
    return {}


def _numbers(array):
    return " ".join(map(str, np.ravel(array)))


def _axes(rot):
    return _numbers(rot[:, :2].T)


def _visual_mesh(tree, name, faces):
    # Keep the triangle winding. Inlining avoids derived files in the stock
    # asset directory, which may be mounted read-only.
    v, f = np.unique(faces.reshape(-1, 3), axis=0, return_inverse=True)
    ET.SubElement(
        tree.find("asset"), "mesh", name=name, vertex=_numbers(v), face=_numbers(f)
    )
    return {"mesh": name}


def add_wrist_hardware(tree, profile, dam_xml=None):
    """Use the same rigid, zero-added-mass wrist geometry for IK and physics."""
    files = _meshes(tree, dam_xml)
    cameras = profile["cameras"] if profile else {}
    for arm, side, sign in (("left", "L", 1), ("right", "R", -1)):
        wrist = tree.find(f".//body[@name='wrist_roll_{side}_Link']")
        # The two 10 mm apertures are at y = +/-9 mm in CAD. The rectified
        # images have opposite roll. Neither the pixels nor FK are flipped.
        cv_in_case = np.array([[0, sign, 0], [sign, 0, 0], [0, 0, -1]])
        if cameras:
            info = cameras[arm + "_wrist"]
            if info["parent_link"] != wrist.get("name"):
                raise ValueError(f"wrong {arm} wrist camera parent")
            T = np.asarray(info["T_parent_camera_cv"])
            rot = T[:3, :3]
            center = T[:3, 3] + rot @ _OFFSET
            case_rot = rot @ cv_in_case.T
        else:
            center = _CENTER
            case_rot = _MOUNT
            rot = case_rot @ cv_in_case
            cam = wrist.find(f"camera[@name='d405_{arm}']")
            cam.set("pos", _numbers(center - rot @ _OFFSET))
            cam.set("xyaxes", _axes(rot @ np.diag([1, -1, -1])))

        # Fast-RUA-TRON2 self_collision._add_wrist_hardware. The wrist's
        # measured encoder correction is applied only by the optical FK.
        box = {
            "type": "box",
            "size": ".021 .021 .0115",
            "pos": _numbers(center),
            "xyaxes": _axes(rot if cameras else case_rot),
        }
        plate = {"type": "box", "size": ".05225 .0225 .00705", "pos": _numbers(_PLATE)}
        for key, shape in (("D405", box), ("plate", plate)):
            ET.SubElement(
                wrist,
                "geom",
                {
                    "class": "collision",
                    "density": "0",
                    "rgba": "0 0 0 0",
                    "name": f"{key}_{side}",
                    **shape,
                },
            )

        housing, bracket = f"d405_housing_{side}", f"d405_bracket_{side}"
        if files:
            digest, body_faces, plate_faces = _PARTS[side]
            raw = files[side].read_bytes()
            if sha256(raw).hexdigest() != digest:
                raise ValueError(f"unexpected LimX D405 mesh: {files[side]}")
            stl = np.frombuffer(
                raw,
                dtype=[
                    ("normal", "<f4", 3),
                    ("v", "<f4", (3, 3)),
                    ("attribute", "<u2"),
                ],
                offset=84,
            )
            # Undo the nominal factory pose once before applying measured FK.
            local = (stl["v"][body_faces] - _CENTER) @ _MOUNT
            box = _visual_mesh(tree, housing, local)
            box.update(pos=_numbers(center), xyaxes=_axes(case_rot))
            plate = _visual_mesh(tree, bracket, stl["v"][plate_faces])
        for name, shape, color in (
            (housing, box, ".78 .8 .83 1"),
            (bracket, plate, ".16 .18 .22 1"),
        ):
            ET.SubElement(
                wrist, "geom", {"class": "visual", "name": name, "rgba": color, **shape}
            )
        if files:
            # Dark glass in the two existing CAD recesses. No new contacts.
            for i, y in enumerate((-0.009, 0.009)):
                ET.SubElement(
                    wrist,
                    "geom",
                    {
                        "class": "visual",
                        "name": f"d405_glass_{side}_{i}",
                        "type": "cylinder",
                        "size": ".0048 .0003",
                        "rgba": ".015 .028 .055 1",
                        "pos": _numbers(center + case_rot @ [0, y, -0.0105]),
                        "xyaxes": _axes(case_rot),
                    },
                )

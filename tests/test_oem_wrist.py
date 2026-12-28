"""Offline wrist optics and deployment collision checks without device data."""

import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim.oem_wrist import add_wrist_hardware


def _tree(folder):
    tree = ET.Element("mujoco")
    ET.SubElement(tree, "compiler", meshdir=str(folder))
    ET.SubElement(tree, "asset")
    world = ET.SubElement(tree, "worldbody")
    for arm, side in (("left", "L"), ("right", "R")):
        body = ET.SubElement(world, "body", name=f"wrist_roll_{side}_Link")
        ET.SubElement(body, "camera", name=f"d405_{arm}")
    return tree


class WristTests(unittest.TestCase):
    def test_deployment_boxes_in_wrist_frame(self):
        cameras = {}
        for sign, arm, side in ((1, "left", "L"), (-1, "right", "R")):
            T = np.eye(4)
            T[:3, :3] = [[0, 0, 1], [sign, 0, 0], [0, sign, 0]]
            T[:3, 3] = [0.08, sign * 0.006, -0.091]
            cameras[arm + "_wrist"] = {
                "parent_link": f"wrist_roll_{side}_Link",
                "T_parent_camera_cv": T.tolist(),
            }
        with (
            TemporaryDirectory() as folder,
            patch.dict(os.environ, TRON2_DACH_MESHES="", DAM_XML=""),
        ):
            tree = _tree(folder)
            add_wrist_hardware(tree, {"cameras": cameras})
        for arm, side in (("left", "L"), ("right", "R")):
            wrist = tree.find(f".//body[@name='wrist_roll_{side}_Link']")
            case = wrist.find(f"geom[@name='D405_{side}']")
            plate = wrist.find(f"geom[@name='plate_{side}']")
            for geom in (case, plate):
                self.assertEqual(geom.get("class"), "collision")
                self.assertEqual(geom.get("type"), "box")
                self.assertEqual(geom.get("density"), "0")
            T = np.array(cameras[arm + "_wrist"]["T_parent_camera_cv"])
            np.testing.assert_allclose(
                np.fromstring(case.get("pos"), sep=" "),
                (T @ [0.009, 0, -0.0078, 1])[:3],
            )
            np.testing.assert_allclose(
                np.fromstring(case.get("xyaxes"), sep=" "), T[:3, :2].T.ravel()
            )
            np.testing.assert_allclose(
                np.fromstring(plate.get("pos"), sep=" "), [0.04245, 0, -0.07625]
            )
            for geom, size in (
                (case, [0.042, 0.042, 0.023]),
                (plate, [0.1045, 0.045, 0.0141]),
            ):
                np.testing.assert_allclose(
                    2 * np.fromstring(geom.get("size"), sep=" "), size
                )
            self.assertEqual(len(wrist.findall("geom[@class='visual']")), 2)

    def test_partial_or_unverified_cad_cannot_select_face_ranges(self):
        with (
            TemporaryDirectory() as folder,
            patch.dict(os.environ, TRON2_DACH_MESHES=folder),
        ):
            with self.assertRaises(FileNotFoundError):
                add_wrist_hardware(_tree(folder), None)
            (Path(folder) / "wrist_roll_L_Link_cam.STL").write_bytes(bytes(84))
            with self.assertRaisesRegex(ValueError, "unexpected LimX"):
                add_wrist_hardware(_tree(folder), None)

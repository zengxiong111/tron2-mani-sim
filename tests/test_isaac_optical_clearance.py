"""Offline guard clearance using synthetic cameras and a private in-memory USD stage."""

import unittest
from importlib.util import find_spec
from xml.etree import ElementTree as ET

import numpy as np

from examples.isaac_optical_clearance import (
    PARTS,
    evaluate,
    guard_boxes,
    signed_distance,
)


class GeometryTests(unittest.TestCase):
    def test_faces_corners_and_interior_of_rotated_box(self):
        axes = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        center = np.array([3.0, -2.0, 1.0])
        points = center + np.array(
            [[0, 0, 0], [0, 1, 0], [0, -0.75, 0], [5, 5, 0], [5, 5, 15]]
        )
        np.testing.assert_allclose(
            signed_distance(points, center, axes, [1, 2, 3]), [-1, 0, -0.25, 5, 13]
        )

    @unittest.skipUnless(find_spec("pxr"), "requires usd-core")
    def test_parent_rotation_and_stage_units(self):
        from pxr import Usd, UsdGeom

        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        parent = UsdGeom.Xform.Define(stage, "/World/Cabinet")
        parent.AddTranslateOp().Set((100.0, 0.0, 0.0))
        parent.AddRotateZOp().Set(90.0)
        for kind, count in PARTS.items():
            for i in range(count):
                box = UsdGeom.Cube.Define(stage, f"/World/Cabinet/{kind}{i}")
                box.CreateSizeAttr(2.0)
                box.AddTranslateOp().Set((50.0, 0.0, 0.0))
                box.AddScaleOp().Set((2.0, 10.0, 5.0))
        UsdGeom.Cube.Define(stage, "/World/Cabinet/side_top")
        boxes = guard_boxes(stage)
        self.assertEqual(len(boxes), 8)
        kind, center, axes, half = boxes["/World/Cabinet/guard1"]
        self.assertEqual(kind, "guard")
        np.testing.assert_allclose(center, [1, 0.5, 0])
        np.testing.assert_allclose(half, [0.02, 0.1, 0.05])
        self.assertAlmostEqual(signed_distance([1, 0.53, 0], center, axes, half), 0.01)
        stage.RemovePrim("/World/Cabinet/hinge2")
        with self.assertRaisesRegex(ValueError, "hinge2"):
            guard_boxes(stage)


@unittest.skipUnless(find_spec("scipy"), "requires camera bridge SciPy dependency")
class TraceTests(unittest.TestCase):
    def setUp(self):
        self.root = ET.fromstring(
            '<body name="base_Link"><body name="camera_mount"/></body>'
        )
        self.profile = {"cameras": {}}
        for name, offset in (("head", 3.0), ("left_wrist", 0.0), ("right_wrist", -1.0)):
            mount = np.eye(4)
            mount[0, 3] = offset
            self.profile["cameras"][name] = {
                "parent_link": "camera_mount",
                "joint_compensation": None,
                "T_parent_camera_cv": mount.tolist(),
                "image_size": [64, 48],
                "camera_matrix": np.eye(3).tolist(),
            }
        self.boxes = {
            "/World/Cabinet/" + kind + "0": (
                kind,
                np.array([x, 0, 0]),
                np.eye(3),
                np.array([0.01, 0.03, 0.03]),
            )
            for kind, x in (("guard", 0.3), ("stile", 1.0), ("hinge", 2.0))
        }
        self.rows = [
            {
                "step_id": step,
                "sim_time_s": step / 1000,
                "q": [0.0] * 16,
                "base_pose": [x, 0, 0, 1, 0, 0, 0],
            }
            for step, x in ((40, 0.28), (80, 0.298), (120, 0.301), (160, 0.32))
        ]

    def test_minimum_identifies_sample_and_prim(self):
        result = evaluate(self.rows, self.profile, self.root, self.boxes, samples=True)
        self.assertEqual(result["sample_count"], 4)
        left = result["cameras"]["left_wrist"]
        peak = left["minimum"]
        self.assertEqual((peak["step_id"], peak["sim_time_s"]), (120, 0.12))
        self.assertEqual(peak["prim"], "/World/Cabinet/guard0")
        self.assertEqual(peak["inside_samples"], 2)
        self.assertAlmostEqual(peak["signed_mm"], -9)
        self.assertEqual(left["by_group"]["stile"]["inside_samples"], 0)
        np.testing.assert_allclose(
            [r["signed_mm"] for r in left["samples"]], [10, -8, -9, 10]
        )
        for name in ("head", "right_wrist"):
            self.assertGreater(result["cameras"][name]["minimum"]["signed_mm"], 0)

    def test_missing_or_irregular_samples_are_not_silently_interpolated(self):
        for rows in ([], self.rows[::2], self.rows[::-1]):
            with self.assertRaises(ValueError):
                evaluate(rows, self.profile, self.root, self.boxes)


if __name__ == "__main__":
    unittest.main()

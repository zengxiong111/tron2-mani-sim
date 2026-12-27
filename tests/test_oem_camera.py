"""Synthetic, non-device calibration. Never depend on or serialize local robot measurements."""

import json
import os
import unittest
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim.observation import CAMERAS, MuJoCoRGBD
from tron2_sim.oem_camera import (
    _CONVENTION,
    _resolve,
    camera_pose_cv,
    camera_profile,
    configure_cameras,
    load_camera_bundle,
)
from tron2_sim.oem_gripper import _compile


def _bundle(root):
    path = root / "calibration_bundle.json"
    cameras = {}
    for i, (name, parent) in enumerate(
        (
            ("head", "head_pitch_Link"),
            ("left_wrist", "wrist_roll_L_Link"),
            ("right_wrist", "wrist_roll_R_Link"),
        )
    ):
        correction = (
            {"joint_name": "proximal_roll_L_Joint", "offset_rad": 0.12}
            if i == 1
            else None
        )
        T = np.eye(4)
        T[:3, 3] = [0.02 * i, 0.01, 0.03]
        intr = {
            "image_size": [64 + 2 * i, 48],
            "camera_matrix": [[55.0, 0.0, 29.0], [0.0, 48.0, 21.0], [0.0, 0.0, 1.0]],
            "distortion": [0.03, 0.0, 0.0, 0.0, 0.0],
        }
        if i == 0:
            ext = {
                "kind": "sp_vision_pitch_camera_extrinsics",
                "pitch_link": parent,
                "head_joint_names": ["head_pitch_Joint", "head_yaw_Joint"],
                "T_pitch_camera": T.tolist(),
            }
        else:
            ext = {
                "kind": f"sp_vision_{name}_extrinsics",
                "mount_link": parent,
                "camera_frame": name,
                "T_wrist_roll_camera": T.tolist(),
                "joint_compensation": correction,
            }
        (root / f"{name}_intr.json").write_text(
            json.dumps(dict(intr, passed=True, camera_frame=name))
        )
        (root / f"{name}_ext.json").write_text(json.dumps(dict(ext, passed=True)))
        cameras[name] = dict(
            intr,
            intrinsics_file=f"{name}_intr.json",
            extrinsics_file=f"{name}_ext.json",
            parent_link=parent,
            T_parent_camera_cv=T.tolist(),
            metrics={"passed": True},
            joint_compensation=correction,
        )
    path.write_text(
        json.dumps(
            {
                "schema_version": 1,
                "frame_convention": _CONVENTION,
                "robot_accid": "synthetic-id",
                "cameras": cameras,
            }
        )
    )
    return path


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.path = _bundle(self.root)

    def test_validation_and_source_disagreement(self):
        profile = load_camera_bundle(self.path)
        self.assertEqual(profile["source"], "deployment_bundle")
        self.assertNotIn("synthetic-id", json.dumps(profile))
        doc = json.loads(self.path.read_text())
        for key, value in (
            ("parent_link", "head_pitch_Link"),
            ("joint_compensation", None),
            ("metrics", {"passed": False}),
            ("T_parent_camera_cv", np.zeros((4, 4)).tolist()),
            ("image_size", [80, 60]),
            ("distortion", [0.0] * 5),
        ):
            altered = json.loads(json.dumps(doc))
            altered["cameras"]["left_wrist"][key] = value
            self.path.write_text(json.dumps(altered))
            with self.subTest(field=key), self.assertRaises(ValueError):
                load_camera_bundle(self.path)

    def test_explicit_selection_overrides_discovery(self):
        with (
            patch.object(Path, "home", return_value=self.root),
            patch.dict(os.environ, clear=True),
        ):
            self.assertIsNone(_resolve(None))
            local = (
                self.root
                / "tron2_camera_calibration/sp_vision/data/final_calibration_20261209"
            )
            local.mkdir(parents=True)
            found = _bundle(local)
            self.assertEqual(_resolve(None), found)
            os.environ["TRON2_CAMERA_BUNDLE"] = "nominal"
            self.assertIsNone(_resolve(None))
            self.assertEqual(_resolve(self.path), self.path)
            os.environ["TRON2_CAMERA_BUNDLE"] = str(self.root / "invalid.json")
            self.assertIsNone(_resolve("nominal"))
            with self.assertRaises(FileNotFoundError):
                configure_cameras(None, None)

    @unittest.skipUnless(find_spec("mujoco"), "requires optional MuJoCo")
    def test_corrected_camera_matches_independent_fk_and_render_on_private_copy(self):
        import mujoco as mj

        tree = ET.fromstring("""
        <mujoco><worldbody>
          <body name="head_pitch_Link"><camera name="d455_depth"/></body>
          <body pos=".1 0 0">
            <joint name="proximal_roll_L_Joint" axis="1 0 0"/>
            <geom type="sphere" size=".01"/>
            <body name="wrist_roll_L_Link" pos="0 .2 -.3">
              <site name="left_tcp"/><camera name="d405_left"/>
            </body>
          </body>
          <body name="wrist_roll_R_Link"><site name="right_tcp"/><camera name="d405_right"/></body>
        </worldbody></mujoco>""")
        configure_cameras(tree, self.path)
        m = _compile(tree, True)
        d, corrected = mj.MjData(m), mj.MjData(m)
        d.qpos[0] = 0.1
        corrected.qpos[0] = 0.1 + 0.12
        mj.mj_forward(m, d)
        mj.mj_forward(m, corrected)
        before = d.cam_xpos.copy()
        expected = corrected.camera("d405_left")
        T = camera_pose_cv(m, d, "left_wrist")
        np.testing.assert_allclose(T[:3, 3], expected.xpos, atol=1e-12)
        np.testing.assert_allclose(
            T[:3, :3], expected.xmat.reshape(3, 3) * [1.0, -1.0, -1.0], atol=1e-12
        )
        captured = {}

        class Renderer:
            depth = False

            def __init__(self, model, width, height):
                self.shape = (height, width)

            def update_scene(self, data, camera, scene_option):
                captured[camera] = (
                    data.camera(camera).xpos.copy(),
                    scene_option.geomgroup[3],
                )

            def render(self):
                if self.depth:
                    return np.full(self.shape, 9.99977)
                return np.zeros((*self.shape, 3), dtype=np.uint8)

            def enable_depth_rendering(self):
                self.depth = True

            def disable_depth_rendering(self):
                self.depth = False

            def close(self):
                pass

        with (
            patch.object(mj, "Renderer", Renderer),
            MuJoCoRGBD(m, joints=("proximal_roll_L_Joint",)) as rig,
        ):
            obs = rig.try_capture(
                d, episode_id=1, step_id=1, left_gripper={}, right_gripper={}
            ).result(timeout=2)
        np.testing.assert_array_equal(d.cam_xpos, before)
        np.testing.assert_allclose(obs.joint_positions, [0.1])
        np.testing.assert_allclose(
            obs.left_tcp[:3, 3], d.site("left_tcp").xpos, atol=1e-12
        )
        profile = camera_profile(m)
        for name, spec in profile["cameras"].items():
            frame = obs.cameras[spec["name"]]
            np.testing.assert_allclose(frame.K, spec["camera_matrix"])
            np.testing.assert_allclose(
                frame.T_world_camera, camera_pose_cv(m, d, name), atol=1e-12
            )
            np.testing.assert_allclose(
                captured[spec["name"]][0], frame.T_world_camera[:3, 3]
            )
            self.assertEqual(captured[spec["name"]][1], name != "head")
            self.assertEqual(frame.rgb.shape[:2], tuple(reversed(spec["image_size"])))
            self.assertTrue(np.isnan(frame.depth_m).all())
        self.assertEqual(set(captured), set(CAMERAS))

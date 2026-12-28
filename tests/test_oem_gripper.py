"""Kinematic parity with the deployed DACH four-bar collision preview."""

import json
import unittest
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from tron2_sim.oem_gripper import (
    DEFAULT_ROOT,
    load_oem_model,
    measure_gripper,
    set_oem_pose,
)
from tron2_sim.protocol import NAMES


@unittest.skipUnless(find_spec("mujoco"), "requires optional MuJoCo Python package")
class AssetTests(unittest.TestCase):
    def test_unrecognized_manifest_rejected_before_compilation(self):
        with TemporaryDirectory() as folder:
            (Path(folder) / "mujoco_meshes.json").write_text("{}")
            with self.assertRaisesRegex(ValueError, "pinned"):
                load_oem_model(folder)


@unittest.skipUnless(
    find_spec("mujoco") and (DEFAULT_ROOT / "mujoco_meshes.json").is_file(),
    "requires locally prepared OEM DACH_TRON2A assets and MuJoCo",
)
class GrasperTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_oem_model(cameras=True, calibration="nominal")

    def setUp(self):
        import mujoco as mj

        self.data = mj.MjData(self.model)

    def test_mesh_integrity(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for name in ("mujoco_meshes.json", "xml"):
                (root / name).symlink_to((DEFAULT_ROOT / name).resolve())
            (root / "meshes").mkdir()
            # Corrupt one same-size copy without modifying the original assets.
            for path in (DEFAULT_ROOT / "meshes").glob("*.STL"):
                target = root / "meshes" / path.name
                if path.name == "grasper_L_jaw_left_Link.STL":
                    target.write_bytes(bytes(path.stat().st_size))
                else:
                    target.symlink_to(path.resolve())
            with self.assertRaisesRegex(ValueError, "grasper_L_jaw_left_Link.STL"):
                load_oem_model(root)

    def test_fixed_table_and_blocks_in_initial_base_frame(self):
        import mujoco as mj

        m = load_oem_model(cameras=True, tabletop=True, calibration="nominal")
        d = mj.MjData(m)
        set_oem_pose(m, d, np.zeros(16), [1.0, 1.0])
        origin = d.body("base_Link").xpos
        for name, position in (
            ("table", [0.50, 0.0, -0.50]),
            ("red_block", [0.47, 0.14, -0.46]),
            ("blue_block", [0.47, -0.14, -0.46]),
        ):
            geom = m.geom(name)
            self.assertEqual(m.geom_bodyid[geom.id], 0)
            self.assertEqual(m.geom_group[geom.id], 1)
            self.assertTrue(m.geom_contype[geom.id] and m.geom_conaffinity[geom.id])
            np.testing.assert_allclose(d.geom(name).xpos - origin, position)
            np.testing.assert_allclose(
                geom.size, [0.33, 0.55, 0.02] if name == "table" else [0.02] * 3
            )
        self.assertEqual(m.geom("target_left_origin").rgba[3], 0.0)
        self.assertEqual(m.ngeom, self.model.ngeom + 3)

    def test_opening_sweep_and_linkage(self):
        import mujoco as mj

        d = self.data
        stock = [
            self.model.mesh(i).name
            for i in range(self.model.nmesh)
            if not self.model.mesh(i).name.startswith("d405_")
        ]
        self.assertEqual(len(stock), 40)
        # Independent mesh distances, distinct from encoder and preview tip spacing.
        gaps = [7.788, 25.428, 43.402, 61.132, 78.043]
        for i, left in enumerate(np.linspace(0.0, 1.0, len(gaps))):
            set_oem_pose(self.model, d, np.zeros(16), [left, 1 - left])
            self.assertEqual(d.time, 0.0)
            residual = d.efc_pos[d.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY]
            self.assertEqual(len(residual), 20)
            np.testing.assert_allclose(residual, 0.0, atol=1e-12)
            for arm, value, index in (("left", left, i), ("right", 1 - left, -1 - i)):
                state = measure_gripper(d, arm)
                json.dumps(state, allow_nan=False)
                self.assertAlmostEqual(state["opening"], value)
                self.assertAlmostEqual(
                    state["mesh_gap_m"] * 1000, gaps[index], delta=0.01
                )
                # At zero wrist rotation the distal points separate along local Y.
                theta = 0.72 * value
                y = 0.0275 - 0.01401 * np.cos(theta) + 0.048 * np.sin(theta) - 0.007
                self.assertAlmostEqual(state["tip_gap_m"], 2 * y)
                tips = np.array(state["tips_m"])
                np.testing.assert_allclose(
                    tips[0] - tips[1], [0.0, 2 * y, 0.0], atol=1e-12
                )
                for pose in state["jaw_poses"].values():
                    np.testing.assert_allclose(
                        pose[3:], [1.0, 0.0, 0.0, 0.0], atol=1e-12
                    )

    def test_tcp_offsets_follow_wrist_in_a_transformed_base(self):
        d = self.data
        q = np.array(
            [
                0.1,
                0.25,
                0.08,
                -1.57,
                0.236,
                0.1,
                -0.1,
                0.2,
                -0.25,
                -0.08,
                -1.57,
                -0.236,
                -0.1,
                0.2,
                0.75,
                0.05,
            ]
        )
        d.qpos[:7] = [1.0, 2.0, 0.5, 0.5, 0.5, 0.5, 0.5]
        set_oem_pose(self.model, d, q, [0.4, 0.8])
        np.testing.assert_allclose([d.joint(name).qpos[0] for name in NAMES], q)
        base = d.body("base_Link")
        for arm, side in (("left", "L"), ("right", "R")):
            wrist = d.body(f"wrist_roll_{side}_Link")
            R = base.xmat.reshape(3, 3).T
            p = R @ (wrist.xpos - base.xpos)
            rotation = R @ wrist.xmat.reshape(3, 3)
            tcp = p + rotation @ [-0.0338, 0.0, -0.2125]
            for offset in (30, 42):
                state = measure_gripper(d, arm, grasp_offset_mm=offset)
                np.testing.assert_allclose(state["sdk_tcp_m"], tcp, atol=1e-12)
                np.testing.assert_allclose(
                    state["grasp_m"], tcp - rotation[:, 2] * offset / 1000, atol=1e-12
                )
                tips = np.array(state["tips_m"])
                np.testing.assert_allclose(
                    tips[0] - tips[1], rotation[:, 1] * state["tip_gap_m"], atol=1e-12
                )

    def test_camera_mounts_and_input_checks(self):
        m, d = self.model, self.data
        self.assertGreaterEqual(m.vis.global_.offwidth, 640)
        self.assertGreaterEqual(m.vis.global_.offheight, 480)
        for name, parent in (
            ("d455_depth", "head_pitch_Link"),
            ("d405_left", "wrist_roll_L_Link"),
            ("d405_right", "wrist_roll_R_Link"),
        ):
            self.assertEqual(m.cam_bodyid[m.camera(name).id], m.body(parent).id)
        set_oem_pose(m, d, np.zeros(16), [1.0, 1.0])
        # Factory stereo pair. Optical centers lie 3.7 mm behind opposite
        # openings in the face, with a common +15 degree housing inclination.
        for arm, side, sign in (("left", "L", 1), ("right", "R", -1)):
            camera = d.camera(f"d405_{arm}")
            body = d.body(f"wrist_roll_{side}_Link")
            R = body.xmat.reshape(3, 3).T
            forward = -R @ camera.xmat.reshape(3, 3)[:, 2]
            np.testing.assert_allclose(
                forward, [-np.sin(np.pi / 12), 0, -np.cos(np.pi / 12)], atol=1e-12
            )
            optical = R @ (camera.xpos - body.xpos)
            center = R @ (d.geom("D405_" + side).xpos - body.xpos)
            np.testing.assert_allclose(
                optical - center - 0.0078 * forward, [0, -sign * 0.009, 0], atol=1e-12
            )
            self.assertGreater(m.vis.map.znear * m.stat.extent, 0.0037)
        before = d.qpos.copy()
        for q, values in (
            ([0.0] * 14, (0.0, 1.0)),
            ([np.nan] * 16, (0.0, 1.0)),
            ([0.1] * 16, (0.0, 1.1)),
            ([0.1] * 16, (False, 1.0)),
        ):
            with self.assertRaises(ValueError):
                set_oem_pose(m, d, q, values)
            np.testing.assert_array_equal(d.qpos, before)
        with self.assertRaises(ValueError):
            measure_gripper(d, "left", grasp_offset_mm=45)

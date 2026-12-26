"""Offline, torque-only contact checks. No VM, hardware SDK or recorded object trajectory."""

import unittest
from importlib.util import find_spec

import numpy as np

from tron2_sim.oem_dynamics import build_oem_scene
from tron2_sim.oem_gripper import DEFAULT_ROOT, set_oem_pose
from tron2_sim.reset import ResetSpec

# Left grasp30 near [.4711, .1406, -.45] and [.4711, .1406, -.34] in base_Link.
_DOWN = np.array(
    [
        -1.30039223,
        0.19359325,
        -2.24846292,
        -0.91750178,
        0.66305704,
        0.50487034,
        -0.74753898,
    ]
)
_UP = np.array(
    [
        -1.54172568,
        0.28417068,
        -2.18990418,
        -1.21957904,
        0.65074245,
        0.68724827,
        -0.85254806,
    ]
)
_RIGHT = np.array(
    [0.008999, -0.269, 0.02069998, -1.5567001, -0.254, -0.02309972, 0.06469989]
)


@unittest.skipUnless(
    find_spec("mujoco") and (DEFAULT_ROOT / "mujoco_meshes.json").is_file(),
    "requires locally prepared OEM DACH_TRON2A assets and MuJoCo",
)
class DynamicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.adapter, cls.grippers = build_oem_scene()

    def setUp(self):
        import mujoco as mj

        a = self.adapter
        self.m, self.d = a.model, a.data
        mj.mj_resetData(self.m, self.d)
        a.set_initial_state(ResetSpec(np.r_[_DOWN, _RIGHT], head_q=(0.78, 0.0)))
        set_oem_pose(self.m, self.d, a.read_state().positions, [1.0, 1.0])
        self.grippers.reset()

    def test_protocol_and_preview(self):
        import mujoco as mj

        a, m, d = self.adapter, self.m, self.d
        np.testing.assert_allclose(
            a.read_state().positions, np.r_[_DOWN, _RIGHT, 0.78, 0.0]
        )
        self.assertEqual(m.jnt_type[m.joint("red_block").id], mj.mjtJoint.mjJNT_FREE)
        self.assertFalse(np.any(m.eq_type == mj.mjtEq.mjEQ_WELD))
        self.assertEqual(m.body("base_Link").dofnum[0], 0)
        np.testing.assert_allclose(
            d.body("red_block").xpos - d.body("base_Link").xpos, [0.47, 0.14, -0.46]
        )
        copy = mj.MjData(m)
        before = copy.joint("red_block").qpos.copy()
        set_oem_pose(m, copy, np.r_[_UP, _RIGHT, 0.78, 0.0], [0.5, 0.5])
        np.testing.assert_array_equal(copy.joint("red_block").qpos, before)
        np.testing.assert_allclose(
            copy.camera("d455_depth").xmat, d.camera("d455_depth").xmat
        )
        self.assertGreater(
            copy.site("grasp30_left").xpos[2] - d.site("grasp30_left").xpos[2], 0.10
        )

    def test_command_validation_and_control_ownership(self):
        a, d, g = self.adapter, self.d, self.grippers
        for invalid in ({"speed": True}, {"force": 101}, {"speed": -1}, {"force": 1.5}):
            with self.assertRaises(ValueError):
                g.command("left", 0.0, **invalid)
        for value in (-1, np.inf, False):
            with self.assertRaises(ValueError):
                g.command("right", value)
        q = d.qpos.copy()
        a.write_effort(np.r_[np.ones(14), 0.0, 0.0])
        g.command("left", 0.0, force=5)
        g.command("right", 0.0, speed=0)
        for _ in range(10):
            g.apply()
        self.assertAlmostEqual(d.actuator("grasper_L_drive_Joint_ctrl").ctrl[0], -0.1)
        self.assertEqual(d.actuator("grasper_R_drive_Joint_ctrl").ctrl[0], 0.0)
        np.testing.assert_array_equal(d.ctrl[a.act], 1.0)
        np.testing.assert_array_equal(d.qpos, q)
        self.assertEqual(d.time, 0.0)

    def test_contact_count_does_not_identify_the_target(self):
        # Probe on scratch data without integrating these intersecting poses.
        # First both jaws touch the table alone. Then tilt the wrist so a
        # single jaw contacts both the table and cube. Count fingers, not pairs.
        g = self.grippers
        self.assertEqual(g.state("left")["contacts"], 0)
        low = np.array(
            [
                -1.26551875,
                0.17898699,
                -2.24950981,
                -0.86840369,
                0.65887083,
                0.48017714,
                -0.7422977,
            ]
        )
        for tilt, expected in ((0.0, 2), (0.08, 1)):
            pose = np.r_[low, _RIGHT, 0.78, 0.0]
            pose[6] += tilt
            set_oem_pose(self.m, self.d, pose, [1.0, 1.0])
            self.assertEqual(g.state("left")["contacts"], expected)
            self.assertEqual(g.state("right")["contacts"], 0)
            if tilt == 0.0:
                self.assertEqual(g.pad_forces_n("left"), (0.0, 0.0))

    def _advance(self, steps, lift=False, raised=False):
        """Local arm PD substitute to isolate contact physics from controller transport."""
        import mujoco as mj

        a, d = self.adapter, self.d
        kp = np.tile([900.0, 900.0, 550.0, 550.0, 200.0, 150.0, 100.0], 2)
        kd = np.tile([40.0, 40.0, 15.0, 16.0, 5.0, 4.0, 3.0], 2)
        for i in range(steps):
            u = i / steps if lift else float(raised)
            q = np.r_[_DOWN + (_UP - _DOWN) * u * u * (3 - 2 * u), _RIGHT]
            tau = kp * (q - d.qpos[a.qi]) - kd * d.qvel[a.vi] + d.qfrc_bias[a.vi]
            a.write_effort(np.clip(np.r_[tau, 0.0, 0.0], *a.limits.T))
            self.grippers.apply()
            mj.mj_step(self.m, d)
            mj.mj_forward(self.m, d)
        self.assertFalse(d.warning.number.any())
        return d.body("red_block").xpos[2]

    def test_pinches_then_releases_free_cube(self):
        g = self.grippers
        z = self._advance(200)
        g.command("left", 0.0)
        self._advance(500)
        self.assertGreater(min(g.pad_forces_n("left")), 0.5)
        self.assertEqual(g.state("left")["contacts"], 2)
        self.assertIsNone(g.state("left")["holding"])
        self._advance(800, lift=True)
        held = self._advance(1000, raised=True)
        self.assertGreater(held - z, 0.09)
        self.assertGreater(min(g.pad_forces_n("left")), 0.5)
        self.assertEqual(g.pad_forces_n("right"), (0.0, 0.0))
        g.command("left", 1.0)
        dropped = self._advance(700, raised=True)
        self.assertEqual(g.pad_forces_n("left"), (0.0, 0.0))
        self.assertAlmostEqual(dropped, z, delta=0.001)

    def test_open_hand_does_not_lift_cube(self):
        z = self._advance(700)
        self._advance(800, lift=True)
        self.assertAlmostEqual(self._advance(1000, raised=True), z, delta=0.001)
        self.assertEqual(self.grippers.pad_forces_n("left"), (0.0, 0.0))

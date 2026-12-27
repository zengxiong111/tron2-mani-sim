"""DAM scene and motor ownership checks without running a guest."""

import os
import unittest
from importlib.util import find_spec
from pathlib import Path

import numpy as np

from tron2_sim.oem_dynamics import build_oem_scene
from tron2_sim.oem_gripper import DEFAULT_ROOT
from tron2_sim.oem_runtime import OEMRuntime

XML = Path(
    os.environ.get("DAM_XML", DEFAULT_ROOT.parents[1] / "DAM_TRON2A/xml/robot.xml")
)


class MobileGuardTests(unittest.TestCase):
    def test_drive_rejects_invalid_commands_before_enqueue(self):
        runtime = OEMRuntime.__new__(OEMRuntime)
        runtime._drive = object()
        for speed, n in [
            (0.31, 10),
            (float("nan"), 5),
            (0.1, 0),
            (0.1, True),
            (0.1, 101),
        ]:
            with self.assertRaises(ValueError):
                runtime.drive(speed, 0, 0, 0, n)
        runtime._drive = None
        with self.assertRaises(ValueError):
            runtime.drive(0.1, 0, 0, 0, 1)


@unittest.skipUnless(
    find_spec("mujoco")
    and XML.is_file()
    and (DEFAULT_ROOT / "mujoco_meshes.json").exists(),
    "requires DAM XML, OEM grasper meshes and MuJoCo",
)
class MobileSceneTests(unittest.TestCase):
    def test_independent_control_and_mirrored_scene(self):
        adapter, hands = build_oem_scene(dam_xml=XML, mirror=True)
        d = adapter.data
        drive = adapter.drive
        self.assertEqual(len(drive.act), 9)
        self.assertTrue(set(adapter.act).isdisjoint(drive.act))
        self.assertLess(d.body("red_block").xpos[1], 0)
        self.assertAlmostEqual(d.body("base_Link").xpos[0], -0.16)
        q = d.qpos.copy()
        hands.apply()
        before = d.ctrl.copy()
        drive.controller.set_velocity(0.1, 0, 0)
        drive.controller.set_lift(0.05)
        drive.apply()
        np.testing.assert_array_equal(q, d.qpos)
        np.testing.assert_array_equal(before[adapter.act], d.ctrl[adapter.act])
        self.assertTrue(all(d.ctrl[drive.act[5:]] > 0))
        self.assertLess(d.ctrl[drive.act[0]], 0)

"""Real MuJoCo contact tests. No controller firmware or GL context needed."""

from importlib.util import find_spec
import unittest
from xml.etree import ElementTree as ET

import numpy as np

from examples.contact_pickup import run
from tron2_sim.contact_scene import ContactScene
from tron2_sim.gripper import MuJoCoParallelGripper, add_parallel_gripper


@unittest.skipUnless(find_spec("mujoco"), "requires optional MuJoCo Python package")
class GripperTests(unittest.TestCase):
    def test_pickup_release_empty_and_uncommanded_drop(self):
        result = run()
        self.assertTrue(all(result["checks"].values()), result["checks"])
        stages = result["stages"]
        self.assertGreater(stages["slip"]["object_pose"][2], stages["dropped"]["object_pose"][2] + .10)
        self.assertFalse(stages["slip"]["gripper"]["holding"])
        self.assertTrue(stages["lifted"]["gripper"]["blocked"])
        self.assertAlmostEqual(stages["lifted"]["gripper"]["width_m"], .044, delta=.001)
        self.assertEqual(stages["empty"]["contact"], {})
        self.assertEqual(stages["dropped"]["contact"], {})

    def test_commands_target_only_finger_drives_and_validate_before_writing(self):
        scene = ContactScene()
        g, d = scene.gripper, scene.data
        d.ctrl[:2] = [.12, .09]
        initial = d.time
        g.set_opening(.25)
        expected = [.12, .09, .03, .03]
        np.testing.assert_allclose(d.ctrl, expected)
        state = g.get_state()
        self.assertEqual(state["opening"], 1.)
        self.assertEqual(state["target_opening"], .25)
        for value in (-.1, 1.1, np.nan, np.inf):
            with self.assertRaises(ValueError):
                g.set_opening(value)
        np.testing.assert_allclose(d.ctrl, expected)
        self.assertEqual(d.time, initial)
        with self.assertRaisesRegex(ValueError, "share a model"):
            MuJoCoParallelGripper(ContactScene().model, d)

    def test_feedback_requires_sustained_pressure_and_clears_on_reset(self):
        scene = ContactScene()
        g = scene.gripper
        for _ in range(35):
            g.close()
            scene.step()
            self.assertFalse(g.is_holding())
        for _ in range(200):
            g.close()
            scene.step()
        self.assertTrue(g.is_holding())
        # Anonymous tactile estimates are separate from object labels.
        self.assertNotIn("target", g.get_state())
        contact = g.get_contact()
        self.assertEqual(contact["target"], g.get_state()["pad_forces_n"])
        contact.clear()
        self.assertIn("target", g.get_contact())
        scene.reset()
        self.assertFalse(g.is_holding())
        self.assertFalse(g.get_state()["dropped"])
        self.assertEqual(g.get_contact(), {})

    def test_single_finger_obstruction_is_blocked_without_a_grasp(self):
        import mujoco as mj

        root = ET.fromstring("""
            <mujoco><option timestep=".001"/><worldbody>
              <geom type="box" pos="-.02 0 -.045" size=".002 .010 .015"/>
              <body name="wrist"/>
            </worldbody></mujoco>""")
        add_parallel_gripper(root, root.find(".//body"), name="left")
        model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mj.MjData(model)
        g = MuJoCoParallelGripper(model, data, name="left")
        g.close()
        for _ in range(250):
            mj.mj_step(model, data)
            g.update()
        state = g.get_state()
        self.assertTrue(state["blocked"])
        self.assertFalse(state["holding"])
        self.assertFalse(state["dropped"])
        self.assertGreater(state["pad_forces_n"][0], 1.)
        self.assertEqual(state["pad_forces_n"][1], 0.)

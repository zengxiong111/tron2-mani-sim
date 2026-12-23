"""Offline checks for the live acceptance runner's failure conditions."""

from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from xml.etree import ElementTree as ET

import numpy as np

from examples.verify_isaac_lab import _CheckedScene, _validate
from tron2_sim.backends.lab_model import FINGERS, prepare_model
from tron2_sim.protocol import NAMES


class LabVerificationTests(unittest.TestCase):
    def test_prepared_model_keeps_limits_and_separates_finger_drives(self):
        root = ET.fromstring(
            '<mujoco><compiler angle="radian"/><worldbody><body name="base_Link">'
            '<joint type="free"/><body name="wrist_roll_L_Link"/><body name="wrist_roll_R_Link"/>'
            '</body></worldbody><actuator/></mujoco>'
        )
        for i, key in enumerate(NAMES):
            ET.SubElement(root.find("worldbody/body"), "joint", name=key, range=f"-1 {i+1}")
            ET.SubElement(root.find("actuator"), "motor", joint=key, ctrlrange=f"-10 {i+10}")
        with TemporaryDirectory() as tmp:
            xml = Path(tmp) / "original.xml"
            ET.ElementTree(root).write(xml)
            source = Path(tmp) / "import.xml"
            for fixed, n in ((False, 16), (True, 14)):
                names, pos, _, tau = prepare_model(xml, source, fixed)
                self.assertEqual(names, NAMES[:n])
                np.testing.assert_array_equal(pos[:, 1], np.arange(n) + 1)
                np.testing.assert_array_equal(tau[:, 1], np.arange(n) + 10)
                imported = ET.parse(source)
                self.assertEqual({j.get("name") for j in imported.findall("worldbody//joint")},
                                 set(names + FINGERS))
                self.assertEqual({m.get("joint") for m in imported.findall("actuator/motor")},
                                 set(names + FINGERS))

    def test_preparation_cannot_rewrite_the_original(self):
        with TemporaryDirectory() as tmp:
            model = Path(tmp) / "robot.xml"
            model.write_text("<mujoco/>")
            with self.assertRaisesRegex(ValueError, "private output"):
                prepare_model(model, model)
            self.assertEqual(model.read_text(), "<mujoco/>")

    def test_acceptance_requires_motion_commands_pushes_and_host_clock(self):
        target = np.zeros(14)
        log = dict(initial=dict(command_seq=10), final=dict(command_seq=75, step_id=3000, q=target.tolist()),
                   host_steps=3000, flushes=3000, sim_s=3., peak_arm_effort_nm=[1., 2.],
                   motion=dict(status="reached", published_frames=48))
        _validate(log, 3000, target)
        for change in (dict(host_steps=3001), dict(flushes=2999), dict(sim_s=2.99),
                       dict(motion=dict(status="reset")), dict(peak_arm_effort_nm=[1., 0.]),
                       dict(final=dict(log["final"], command_seq=10)),
                       dict(final=dict(log["final"], q=[.02] * 14))):
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                _validate(dict(log, **change), 3000, target)

    @unittest.skipUnless(find_spec("torch"), "requires PyTorch")
    def test_flush_detects_actuator_transform_and_overwritten_finger_targets(self):
        if __package__:
            from .test_isaac_lab import Articulation, bind
        else:
            from test_isaac_lab import Articulation, bind
        robot = Articulation()
        adapter = bind(robot, env_ids=(0,))
        adapter.read_state()
        adapter.write_effort(np.arange(16.))
        scene = SimpleNamespace(write_data_to_sim=lambda: None)
        checked = _CheckedScene(scene, adapter, [7, 15])
        data = robot.data
        data.applied_torque.copy_(data.joint_effort_target)
        desired = checked.finger_targets(SimpleNamespace(step_id=0))
        with self.assertRaisesRegex(RuntimeError, "finger target"):
            checked.write_data_to_sim()
        data.joint_pos_target[0, [7, 15]] = data.joint_pos_target.new_tensor(desired)
        checked.write_data_to_sim()
        np.testing.assert_array_equal(checked.peak, [6., 13.])
        data.applied_torque[0, 1] = 0.
        with self.assertRaisesRegex(RuntimeError, "altered"):
            checked.write_data_to_sim()
        self.assertEqual(checked.flushes, 1)

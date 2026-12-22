"""Episode reset validation on both standalone backends."""

from importlib.util import find_spec
import unittest
from unittest.mock import Mock

import numpy as np

from tron2_sim import ResetSpec
from tron2_sim.backends import MODEL_XML, create_plant
from tron2_sim.backends.isaac import IsaacPlant


class ResetTests(unittest.TestCase):
    def test_validate_before_mutation(self):
        for value in ([0.] * 13, [0.] * 16, [np.nan] * 14, [True] * 14):
            with self.assertRaises(ValueError):
                ResetSpec(value)
        with self.assertRaises(ValueError):
            ResetSpec([0.] * 14, arm_dq=[.1] * 14)
        with self.assertRaises(ValueError):
            ResetSpec([0.] * 14, head_q=[0.])
        original = [0.] * 14
        spec = ResetSpec(original, seed=42)
        original[6] = 20.
        self.assertEqual(spec.arm_q[6], 0.)
        self.assertEqual(spec.arm_dq, (0.,) * 14)
        for invalid in [ResetSpec(original), ResetSpec(spec.arm_q, head_q=[0., -4.])]:
            with self.assertRaisesRegex(ValueError, "outside"):
                invalid.validate(np.tile([-1., 1.], (16, 1)))

    def test_isaac_initial(self):
        plant = IsaacPlant.__new__(IsaacPlant)
        plant.soft_reset = False
        plant.indices = np.arange(16)[::-1]
        plant.world, plant.robot, plant.mobile = Mock(), Mock(), None
        plant.joint_limits = np.tile([-1., 1.], (16, 1))
        with self.assertRaises(ValueError):
            plant.reset(initial=ResetSpec([3.] * 14))
        plant.world.reset.assert_not_called()
        q = np.linspace(-.4, .4, 16)
        plant.robot.get_joint_positions.return_value = q
        plant.reset(initial=ResetSpec(q[:14], head_q=q[14:]))
        plant.world.reset.assert_called_once_with(soft=False)
        call = plant.robot.set_joint_positions.call_args
        np.testing.assert_allclose(call.args[0], q)
        np.testing.assert_array_equal(call.kwargs["joint_indices"], plant.indices)
        for vector in plant.state().arrays()[1:]:
            np.testing.assert_array_equal(vector, np.zeros(16))
        self.assertEqual(plant.time, 0.)

    def test_soft_reset_requires_an_active_world(self):
        plant = IsaacPlant.__new__(IsaacPlant)
        plant.soft_reset = True
        plant.world = Mock()
        plant._initialize_state = Mock()
        for active in (True, False):
            plant.world.is_playing.return_value = active
            plant.reset()
            plant.world.reset.assert_called_with(soft=active)
        self.assertEqual(plant._initialize_state.call_count, 2)

    @unittest.skipUnless(find_spec("mujoco") and MODEL_XML["dach"].is_file(), "prepared MuJoCo DACH model")
    def test_mujoco_nondefault_pose_and_residuals(self):
        plant = create_plant("mujoco")
        self.addCleanup(plant.close)
        default = plant.state().positions.copy()
        q = default.copy()
        q[[3, 6, 10, 13, 14, 15]] = [-.3, .12, -.5, -.15, .1, -.25]
        plant.data.qvel[:] = .2
        plant.data.ctrl[:] = .3
        plant.data.xfrc_applied[:] = .4
        plant.data.qfrc_applied[:] = .5
        plant.reset(initial=ResetSpec(q[:14], head_q=q[14:]))
        np.testing.assert_array_equal(plant.state().positions, q)
        for a in [plant.data.ctrl, plant.data.qvel, plant.data.xfrc_applied, plant.data.qfrc_applied]:
            np.testing.assert_array_equal(a, 0.)
        bad = q.copy()
        bad[8] = 1.  # Right roll, valid only on the opposite side.
        with self.assertRaises(ValueError):
            plant.reset(initial=ResetSpec(bad[:14]))
        np.testing.assert_array_equal(plant.state().positions, q)
        plant.reset()
        np.testing.assert_array_equal(plant.state().positions, default)

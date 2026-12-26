"""Checks independent of the controller, simulator or hardware."""

import unittest

import numpy as np

from tron2_sim.deployment import parallel_grip, pose_matrix, sdk_grasp_point


class DeploymentTests(unittest.TestCase):
    def test_local_negative_z_not_base_negative_z(self):
        a = 2**-.5
        pose = [.1, .2, -.3, a, 0, a, 0]
        np.testing.assert_allclose(sdk_grasp_point(pose, offset_mm=30), [.07, .2, -.3])
        np.testing.assert_allclose(sdk_grasp_point(pose, offset_mm=42), [.058, .2, -.3])
        np.testing.assert_allclose(pose_matrix(pose) @ [0, 0, 1, 1], [1.1, .2, -.3, 1])
        for invalid in (pose[:6], pose[:3] + [0] * 4, pose[:3] + [1.01, 0, 0, 0], [np.nan] * 7):
            with self.assertRaises(ValueError):
                pose_matrix(invalid)
        with self.assertRaises(ValueError):
            sdk_grasp_point(pose, offset_mm=.03)

    def test_encoder_does_not_prove_contact(self):
        self.assertIsNone(parallel_grip([0., 0.])["holding"])
        self.assertIs(parallel_grip([.01, .01], requested_opening=1)["holding"], False)
        for travel, gap in (([0, 0], .08), ([.028, .029], .023), ([.040001, .04], 0.)):
            result = parallel_grip(travel, requested_opening=0)
            self.assertAlmostEqual(result["opening"], gap / .08)
            self.assertAlmostEqual(result["width_m"], gap)
            self.assertIsNone(result["holding"])
        for travel in ([.05, 0], [0, -.001], [0], [True, False], [0, np.nan]):
            with self.assertRaises(ValueError):
                parallel_grip(travel)
        for goal in (-1, 2, np.inf, True):
            with self.assertRaises(ValueError):
                parallel_grip([0, 0], requested_opening=goal)

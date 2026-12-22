"""Completion uses new simulator and FK samples, never elapsed wall time alone."""

from dataclasses import replace
import json
import math
import unittest

import numpy as np

from tron2_sim.results import (
    CompletionDetector, CompletionPolicy, FeedbackSnapshot, MotionResult, angular_error,
)

POSE = (.3, 0., .6, 1., 0., 0., 0.)
ZERO = (0.,) * 16


def frame(step, **fields):
    base = FeedbackSnapshot(1, step, step * .1, step * 100_000_000, ZERO, ZERO, ZERO, step,
                            POSE * 2, 20 + step, 0., 30 + step, ZERO)
    return replace(base, **fields)


def observed(detector, step, **fields):
    f = frame(step, **fields)
    return detector.update(f, now_ns=f.host_rx_ns)


class CompletionTests(unittest.TestCase):
    def test_move_requires_new_feedback_and_reference(self):
        goal = (.05,) + (0.,) * 6
        detector = CompletionDetector("move_j", 0, goal, frame(0))
        for i in range(1, 7):
            self.assertFalse(observed(detector, i, reference_q=goal * 2))
        self.assertAlmostEqual(detector.errors["joint_error_rad"], .05)
        for i in range(7, 13):
            self.assertFalse(observed(detector, i, q=goal + ZERO[7:]))
        for i in range(13, 17):
            self.assertFalse(observed(detector, i, q=goal + ZERO[7:], reference_q=goal * 2))
        self.assertTrue(observed(detector, 18, q=goal + ZERO[7:], reference_q=goal * 2))

    def test_zero_distance_requires_new_samples(self):
        detector = CompletionDetector("servo_j", 2, ZERO[:14], frame(0))
        for i in range(5):
            self.assertFalse(observed(detector, i))
        self.assertTrue(observed(detector, 5))
        immediate = CompletionDetector("servo_j", 1, ZERO[:7], frame(3), CompletionPolicy(settle_s=0))
        self.assertFalse(observed(immediate, 3))
        self.assertTrue(observed(immediate, 4))

    def test_repeated_joint_stale_frame_and_speed_reset_window(self):
        detector = CompletionDetector("servo_j", 1, ZERO[:7], frame(0))
        for i in range(1, 10):
            self.assertFalse(observed(detector, i, joint_seq=1))
        # A long gap invalidates the previous measurement even after refresh.
        self.assertFalse(observed(detector, 10))
        self.assertFalse(observed(detector, 11))
        self.assertFalse(observed(detector, 12))
        self.assertFalse(observed(detector, 13, dq=ZERO[:13] + (.05, 0., 0.)))
        for i in range(14, 18):
            self.assertFalse(observed(detector, i))
        stale = frame(18)
        self.assertFalse(detector.update(stale, now_ns=stale.host_rx_ns + 251_000_000))
        self.assertIsNone(detector.errors["joint_error_rad"])
        self.assertFalse(observed(detector, 21))
        with self.assertRaisesRegex(ValueError, "different episode"):
            observed(detector, 22, episode_id=2)

    def test_cartesian_quaternion_and_both_arms(self):
        other = (.3, 0., .6, -1., 0., 0., 0.)
        self.assertEqual(angular_error(POSE, other), 0)
        rotated = POSE[:3] + (math.cos(.1), math.sin(.1), 0., 0.)
        detector = CompletionDetector("move_p", 2, POSE * 2, frame(0))
        for i in range(1, 7):
            self.assertFalse(observed(detector, i, ee_pose=other + rotated))
        np.testing.assert_allclose(detector.errors["rotation_error_rad"], (0., .2))
        displaced = (.31, .01, .6) + POSE[3:]
        for i in range(7, 13):
            self.assertFalse(observed(detector, i, ee_pose=displaced + other))
        np.testing.assert_allclose(detector.errors["position_error_m"], (math.sqrt(2) * .01, 0.))
        for i in range(13, 17):
            self.assertFalse(observed(detector, i, ee_pose=other * 2))
        self.assertTrue(observed(detector, 18, ee_pose=other * 2))

    def test_fk_must_refresh_independently_of_joints(self):
        initial = frame(0, ee_pose=None, fk_age_ms=None)
        detector = CompletionDetector("move_l", 1, POSE, initial)
        for i in range(1, 5):
            self.assertFalse(observed(detector, i, ee_pose=None, fk_age_ms=None, fk_seq=20))
        for i in range(5, 11):
            self.assertFalse(observed(detector, i, fk_seq=21))
        for i in range(11, 15):
            self.assertFalse(observed(detector, i))
        self.assertFalse(observed(detector, 15, fk_seq=32))  # counter rollback
        for i in range(16, 20):
            self.assertFalse(observed(detector, i))
        self.assertFalse(observed(detector, 20, fk_age_ms=251.))
        for i in range(21, 25):
            self.assertFalse(observed(detector, i))
        self.assertTrue(observed(detector, 26))

    def test_reject_stale_fk_at_dispatch(self):
        detector = CompletionDetector("move_l", 0, POSE, frame(2), CompletionPolicy(settle_s=0))
        self.assertFalse(observed(detector, 3, fk_age_ms=150.))
        self.assertTrue(observed(detector, 4, fk_age_ms=25.))

    def test_policy_result_and_snapshot(self):
        for kwargs in ({"settle_s": -.1}, {"wall_timeout_s": 0}, {"rot_tol_rad": np.nan}):
            with self.assertRaises(ValueError):
                CompletionPolicy(**kwargs)
        data = np.zeros(16)
        snap = frame(1, q=data)
        data[0] = 2
        self.assertEqual(snap.q[0], 0)
        json.dumps(snap.to_dict(), allow_nan=False)
        with self.assertRaises(ValueError):
            MotionResult(1, "one", "servo_j", 2, "timeout", reached=True)
        for status in ("reached", "rejected", "blocked", "timeout", "cancelled", "reset", "controller_fault"):
            result = MotionResult(1, "one", "servo_j", 2, status, reached=status == "reached",
                                  actual_q=snap.q, diagnostics={"errors": np.array([.1, np.nan])})
            report = json.loads(json.dumps(result.to_dict(), allow_nan=False))
            self.assertEqual(report["status"], status)
            self.assertIsNone(report["diagnostics"]["errors"][1])

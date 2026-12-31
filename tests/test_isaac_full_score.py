"""Exercise the private 1 ms cabinet evaluator without Kit or a controller VM."""

import json
import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from examples.isaac_full import ARMS, STROKE, Plant


def fixture():
    p = Plant.__new__(Plant)
    p.origin = np.array([0.47, 0.14, 0.747])
    p.part = [0.27, 0.14, 0.777, 1, 0, 0, 0]
    p.place_center = np.array([0.15, 0.65, 0.747])
    p.place_radius = np.array([0.10, 0.10])
    p.table = True
    p.hold_steps = [0, 0]
    p.extracted_by = set()
    p.stable = p.tick = 0
    p.peak = 0.0
    p.normal = np.zeros(4)
    p.command = np.ones(2)
    p.q = np.full(4, STROKE)
    p.gi = [0, 1, 2, 3]
    p.velocity = np.zeros((1, 6))
    p.puck = SimpleNamespace(get_velocities=lambda: p.velocity)
    # Only the immutable snapshot fields are needed to check the RPC boundary.
    p.base = [0, 0, 0, 1, 0, 0, 0]
    p.tau = np.zeros((1, 4))
    p.mi = p.indices = p.sensors = []
    p.read_state = lambda: SimpleNamespace(positions=np.zeros(16))
    p.mobile = SimpleNamespace(
        state=lambda: SimpleNamespace(
            chassis_pose=np.array(p.base),
            steering=np.zeros(4),
            wheel_speeds=np.zeros(4),
            lift=0.0,
        )
    )
    return p


def advance(p, n):
    for _ in range(n):
        p.tick += 1
        p._score_step()
    return p.snapshot()["score"]


class CabinetScoreTests(unittest.TestCase):
    def test_profile_counts_transient_torque_limit_between_trace_samples(self):
        p = fixture()
        p.mi = list(range(9))
        p.q = np.full(9, STROKE)
        p.tau = np.zeros((1, 9), dtype=np.float32)
        p.mobile.profile_steering = lambda: None
        self.assertIsNone(p.snapshot()["steering_profile"])
        p.execute("steering_profile")
        for tick in range(40):
            p.tau[0, 1:5] = [1, 2, 3, 4] if tick != 7 else [-10, 5, 0, 9.99]
            p._track_steering()
            p.tick += 1
        # A repeated enable request must not discard earlier peaks.
        profile = p.execute("steering_profile")["steering_profile"]
        self.assertEqual(profile["start_step"], 0)
        self.assertEqual(profile["samples"], 40)
        np.testing.assert_allclose(profile["peak_nm"], [10, 5, 3, 9.99])
        self.assertEqual(profile["near_limit_steps"], [1, 0, 0, 1])

    def test_either_arm_can_extract_and_must_release_for_half_a_second(self):
        for i, arm in enumerate(ARMS):
            with self.subTest(arm=arm):
                p = fixture()
                p.normal.reshape(2, 2)[i] = 1.0
                p.command[i] = 0
                self.assertFalse(advance(p, 499)["extracted"])
                score = advance(p, 1)
                self.assertTrue(score["held"])
                self.assertEqual(score["hold_s"], 0.5)
                self.assertEqual(score["hold_s_by_arm"][arm], 0.5)
                self.assertEqual(score["extracted_by"], [arm])
                self.assertFalse(score["success"])
                p.part[:3] = p.place_center.tolist()
                p.normal[:] = 0
                self.assertEqual(advance(p, 500)["settled_s"], 0)
                p.command[i] = 1
                p.q[2 * i] = 0.02
                self.assertEqual(advance(p, 1)["settled_s"], 0)
                p.q[:] = STROKE
                self.assertFalse(advance(p, 499)["success"])
                p.normal[2 * (1 - i)] = 1.0
                self.assertEqual(advance(p, 1)["settled_s"], 0)
                p.normal[:] = 0
                self.assertTrue(advance(p, 500)["success"])
                p.velocity[0, 0] = 0.02
                self.assertFalse(advance(p, 1)["success"])

    def test_interleaved_hands_and_split_contacts_do_not_accumulate(self):
        p = fixture()
        for forces in ([1, 1, 0, 0], [0, 0, 1, 1], [1, 1, 0, 0]):
            p.normal[:] = forces
            self.assertFalse(advance(p, 300)["held"])
        p.normal[:] = [1, 0, 0, 1]
        self.assertFalse(advance(p, 500)["extracted"])
        p.part[:3] = p.place_center.tolist()
        p.normal[:] = 0
        self.assertFalse(advance(p, 500)["success"])

    def test_hold_only_scene_requires_both_clearance_and_lift(self):
        p = fixture()
        p.table = False
        p.normal[:] = [0, 0, 1, 1]
        p.part[0] = 0.35
        self.assertFalse(advance(p, 500)["success"])
        p.part[:3] = [0.27, 0.14, 0.747]
        self.assertFalse(advance(p, 1)["success"])
        p.part[2] += 0.03
        self.assertTrue(advance(p, 1)["success"])

    @unittest.skipUnless(find_spec("scipy"), "bridge requires SciPy")
    def test_only_physics_trace_receives_hand_specific_metrics(self):
        from examples import native_bridge as bridge

        p = fixture()
        p.normal[:] = [0, 0, 1, 1]
        advance(p, 500)
        private = json.loads(json.dumps(p.snapshot(), allow_nan=False))
        with patch.object(bridge, "exchange", return_value=private):
            public = bridge.handle({"op": "state"}, {}, None)
        self.assertFalse(private["score"].keys() & public.keys())
        self.assertFalse({"score", "contacts", "pad_forces_n", "puck"} & public.keys())

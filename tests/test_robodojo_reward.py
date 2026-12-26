"""Reward replay checks. Set ROBODOJO_ROOT to run against the pinned checkout."""

import json
import os
from pathlib import Path
import tempfile
import unittest

from examples import verify_robodojo_reward as replay


class RewardReplayTests(unittest.TestCase):
    def test_reject_modified_checkout_before_import(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / replay.TASK
            path.parent.mkdir(parents=True)
            path.write_text("raise AssertionError()\n")
            with self.assertRaisesRegex(ValueError, replay.FAST_RUA):
                replay.load_reward(Path(tmp))

    def test_layout_uses_measured_poses_by_identity(self):
        layout = replay._Layout()
        sample = json.loads(replay.DEFAULT_EPISODE.read_text())["lift"]
        layout.update(sample)
        target = layout.get_instance_name("target", 0)
        self.assertEqual(layout.get_instance_pose(target, 0)[0][2], sample["object_pose"][2])
        self.assertEqual(len(layout.get_layout_records(0, "Rigid")), 2)
        self.assertFalse(layout.get_layout_records(0, "Garment"))
        with self.assertRaises(KeyError):
            layout.get_instance_name("missing", 0)
        for bad in ([1., 2., 3.], [float("nan")] * 7):
            with self.assertRaisesRegex(ValueError, "distractor_pose"):
                layout.update(dict(sample, distractor_pose=bad))

    def test_reject_bad_trace_alignment(self):
        episode = json.loads(replay.DEFAULT_EPISODE.read_text())
        trace, start = episode["trace"], episode["start"]
        with self.assertRaisesRegex(ValueError, "after step 400"):
            replay._trace_report(None, start, trace[:10])
        with self.assertRaisesRegex(ValueError, "consecutive"):
            replay._trace_report(None, start, trace[:10] + trace[11:])
        trace[9]["object_pose"][0] += 1.
        with self.assertRaisesRegex(ValueError, "does not match start"):
            replay._trace_report(None, start, trace)

    @unittest.skipUnless(os.getenv("ROBODOJO_ROOT"), "requires RoboDojo and reward dependencies")
    def test_general_pickup_reward(self):
        api = replay.load_reward(Path(os.environ["ROBODOJO_ROOT"]))
        episode = json.loads(replay.DEFAULT_EPISODE.read_text())
        episode["reward"] = 0  # Do not copy the local label.
        result = replay.verify(api, episode)
        self.assertEqual(result["status"], "passed")
        self.assertEqual(result["sequential_rewards"], dict(grasp=0., lift=1., release=1.))
        self.assertEqual(result["release_only_reward"], 0.)
        self.assertEqual(result["synthetic_controls"]["exact"]["reward"], 0.)
        self.assertEqual(result["synthetic_controls"]["wrong_object"]["reward"], 0.)
        expected = {replay.FAST_RUA: 1., replay.UPDATED: 0.}[api[0]]
        self.assertEqual(result["synthetic_controls"]["both_lifted"]["reward"], expected)
        self.assertEqual(result["synthetic_wrong_then_target_rewards"], [0., expected])
        self.assertEqual(result["trace"]["first_hit_step"], 6080)
        self.assertEqual(result["trace"]["evaluated_frames"], 142)
        self.assertAlmostEqual(result["trace"]["first_hit_rise_m"], .10601609)
        for frame in episode["trace"][10:]:
            frame["object_pose"] = episode["start"]["object_pose"]
        episode["trace"].append(dict(episode["lift"], step=8440, sim_s=8.44))
        failed = replay.verify(api, episode)
        self.assertEqual(failed["status"], "failed")
        self.assertEqual(failed["trace"]["evaluated_frames"], 200)
        self.assertIsNone(failed["trace"]["first_hit_step"])
        del episode["trace"]
        episode["lift"] = episode["grasp"]
        self.assertEqual(replay.verify(api, episode)["status"], "failed")

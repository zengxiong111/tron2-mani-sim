"""Small synthetic records for the eight-run report reader."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from validation.summarize_robodojo import LAYOUT, LAYOUT_SHA, summarize


def trial(uid, count=59):
    target = "scissor_0_1"
    objects = {f"other_{n}": [0., 0., 0., 1., 0., 0., 0.] for n in range(8)}
    objects[target] = [0., 0., .77, 1., 0., 0., 0.]
    samples = [dict(step=k * 40, q=[0.] * 7, scissors_xyz=[0., 0., .77],
                    sliders_m=[0., 0.], max_other_rise_m=0.) for k in range(count)]
    episode = dict(task="general_pickup", target=target, initial_z_m=.77, lift_m=.101,
                   done=True, success=True, truncated=False, reward=1., actions=count,
                   physics_steps=40 * count, health=dict(episode_id=uid),
                   initial=dict(episode_id=uid, step_id=0, sim_time_s=0., command_seq=1,
                                q=[0.] * 16, dq=[0.] * 16),
                   final=dict(episode_id=uid, step_id=40 * count, sim_time_s=.04 * count, command_seq=10))
    motion = dict(episode_id=uid, operation="servo_j", target_group=0, published_frames=5,
                  status="reset", reason="episode_ended", reached=False)
    return dict(integration="passed", mode="pickup", task="general_pickup", robot="DACH_TRON2A",
                layout=LAYOUT, layout_sha256=LAYOUT_SHA, cameras=False, dt_s=.001, fixed_base=True,
                robodojo_revision="a"*40, assets_revision="b"*40, isaaclab="0.47.2", isaacsim="5.1",
                torch="2.7+cu128", device="cpu", joints=["grip_a", "grip_b"], base_xyz=[0.] * 3,
                root_xyz=[0.] * 3, base_wxyz=[1., 0., 0., 0.], initial_objects=objects,
                rigid_count=9, target=target, target_xyz=objects[target][:3], samples=samples,
                episode=episode, motion_at_end=motion, other_rise_m=0., pickup_passed=True)


class SummaryTests(unittest.TestCase):
    def setUp(self):
        self.data = [trial(uid) for uid in range(8, 0, -1)]

    def summarize(self):
        with TemporaryDirectory() as tmp:
            files = [Path(tmp) / f"run{i}.json" for i in range(8)]
            for path, record in zip(files, self.data):
                if record is not None:
                    path.write_text(json.dumps(record))
            report = summarize(files)
            self.assertNotIn(tmp, json.dumps(report, allow_nan=False))
            return report

    def test_common_samples_first_run_and_sign_equivalent_quaternion(self):
        self.data[-1] = trial(1, count=58)
        self.data[0]["samples"][-1]["q"][0] = 1.  # Outside the common interval.
        changed = self.data[1]
        changed["initial_objects"]["other_0"][3] = -1.
        changed["initial_objects"]["other_1"][0] = .002
        changed["samples"][7]["q"][3] = -.04
        changed["samples"][5]["scissors_xyz"][:2] = [.003, .004]
        report = self.summarize()
        self.assertEqual(report["status"], "complete")
        self.assertEqual([r["episode_id"] for r in report["runs"]], list(range(8, 0, -1)))
        self.assertEqual(report["runs"][0]["motion_end"], "reset/episode_ended")
        diff = report["max_differences_from_reference"]
        self.assertEqual(diff["common_frames"], 58)
        self.assertEqual(diff["initial_object_angle_rad"], 0.)
        self.assertEqual(diff["initial_object_m"], .002)
        self.assertAlmostEqual(diff["left_arm_rad"], .04)
        self.assertAlmostEqual(diff["scissors_m"], .005)

    def test_zero_reward_and_extra_filter_are_distinct(self):
        self.data[0].update(other_rise_m=.05001, pickup_passed=False)
        self.data[1].update(other_rise_m=.05)
        self.data[2]["episode"].update(success=False, reward=0., lift_m=.03)
        self.data[2]["motion_at_end"].update(status="reached", reached=True, reason=None)
        self.data[2]["pickup_passed"] = False
        self.data[3]["initial_objects"]["other_1"][3:] = [math.cos(.05), 0., math.sin(.05), 0.]
        report = self.summarize()
        self.assertEqual((report["valid"], report["task_successes"], report["filtered_successes"]), (8, 7, 6))
        self.assertAlmostEqual(report["max_differences_from_reference"]["initial_object_angle_rad"], .1)
        self.assertEqual(report["runs"][2]["motion_end"], "reached")

    def test_unusable_reports_keep_their_slots_without_leaking_host_paths(self):
        self.data[0] = dict(integration="failed", error="/private/host/log")
        self.data[1] = None
        self.data[3] = self.data[2]
        self.data[4]["episode"]["done"] = False
        self.data[5]["motion_at_end"]["reason"] = "unexpected"
        self.data[6]["samples"][0]["q"][0] = .001
        self.data[7]["samples"][2]["step"] = 79
        report = self.summarize()
        self.assertEqual(report["status"], "invalid")
        self.assertEqual((report["attempted"], report["valid"], report["reference_run"]), (8, 1, 3))
        self.assertEqual([r["run"] for r in report["runs"] if "invalid" in r], [1, 2, 4, 5, 6, 7, 8])
        self.assertNotIn("/private", json.dumps(report))

    def test_mixed_environments_and_inconsistent_controller_evidence(self):
        self.data[1]["layout_sha256"] = "f" * 64
        self.data[2]["isaacsim"] = "4.5"
        self.data[3]["initial_objects"]["renamed"] = self.data[3]["initial_objects"].pop("other_0")
        self.data[4]["fixed_base"] = False
        self.data[5]["motion_at_end"]["target_group"] = 1
        self.data[6]["episode"]["lift_m"] = .10
        self.data[7]["samples"][1]["max_other_rise_m"] = .06
        self.assertEqual(self.summarize()["valid"], 1)

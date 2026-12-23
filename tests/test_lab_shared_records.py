"""Recheck the recorded Isaac Lab host clock and per-controller generations."""

import json
import unittest
from pathlib import Path

import numpy as np

from examples.verify_isaac_lab_shared import _can_retry, _check_episodes, _spec
from tron2_sim import NAMES
from tron2_sim.backends.lab_shared import check_bases

DATA = Path(__file__).resolve().parents[1] / "validation/artifacts/shared-lab-20261223"


def record(tag):
    return json.loads((DATA / f"{tag}.json").read_text())


class LabRecords(unittest.TestCase):
    def check_reset(self, log, n, selected):
        self.assertEqual(log["status"], "passed")
        self.assertEqual(log["engine"], "Isaac Lab / PhysX")
        self.assertEqual(log["num_envs"], n)
        self.assertEqual(log["instances"], n)
        self.assertEqual(log["reset_env"], selected)
        self.assertTrue(log["fixed_base"])
        self.assertTrue(log["reset_isolated"])
        self.assertEqual(log["dt_s"], 0.001)
        self.assertEqual(log["flushes"], log["host_steps"])
        self.assertAlmostEqual(
            check_bases(log["bases_m"], n), log["min_base_spacing_m"]
        )
        self.assertGreater(log["reset_write_and_readback_s"], 0)
        self.assertGreater(min(log["peak_effort_nm"]), 0)
        self.assertGreater(log["max_joint_change_after_reset"][selected], 1e-7)
        fields = (
            "joint_pos",
            "joint_vel",
            "joint_pos_target",
            "joint_vel_target",
            "joint_effort_target",
            "physx_q",
            "physx_dq",
        )
        self.assertEqual(log["peer_max_abs_change"], dict.fromkeys(fields, 0.0))
        target = np.zeros(18)
        indices = [log["joint_names"].index(name) for name in NAMES[:14]]
        target[indices] = _spec(selected, True).arm_q
        np.testing.assert_allclose(log["selected_q_after"], target, rtol=0, atol=1e-6)
        self.assertGreater(np.max(np.abs(target - log["selected_q_before"])), 0.01)

    def test_effort_only(self):
        for n, row in ((4, 1), (8, 3), (16, 15)):
            with self.subTest(n=n):
                log = record(f"shared{n}")
                self.check_reset(log, n, row)
                self.assertEqual(log["controller"], "test efforts")
                phase = log["requested_steps_per_phase"]
                self.assertEqual(log["host_steps"], 2 * phase)
                self.assertEqual(log["reset_host_step"], log["host_start"] + phase)
                self.assertGreater(min(log["max_joint_change_after_reset"]), 1e-7)

    def test_stock_controllers(self):
        for n, row, tag in (
            (2, 0, "shared2"),
            (4, 3, "stock4"),
            (8, 7, "stock8"),
            (16, 15, "stock16-60hz-single"),
            (16, 6, "stock16-60hz-row6-retry"),
        ):
            with self.subTest(n=n):
                log = record(tag)
                self.check_reset(log, n, row)
                self.assertEqual(log["controller"], "V2.8.7 QEMU")
                if n == 16:
                    self.assertEqual(log["guest_vcpus"], 1)
                    self.assertEqual(log["activation_parallelism"], 8)
                    self.assertEqual(log["boot_parallelism"], 6)
                self.assertLessEqual(log["max_arm_drift_rad"], 0.01)
                before, after = log["before_reset"], log["after_reset"]
                self.assertEqual(set(before), {str(i) for i in range(n)})
                self.assertEqual(set(after), set(before))
                key = str(row)
                self.assertGreater(after[key]["setup_s"], 0)
                since_reset = (
                    log["host_start"] + log["host_steps"] - log["reset_host_step"]
                )
                if n == 2:
                    recovered = log["after_recovery"]
                    elapsed = recovered["1"]["steps"] - after["1"]["steps"]
                    _check_episodes(after, recovered, key, elapsed)
                    since_reset -= elapsed
                self.assertGreaterEqual(since_reset, log["requested_steps_per_phase"])
                _check_episodes(before, after, key, since_reset)

    def test_delayed_exchange_preserves_the_other_episode(self):
        log = record("shared2")
        self.assertEqual(log["injected_delay_s"], 0.35)
        fault = log["fault"]
        self.assertEqual(fault["0"]["state"], "fault")
        self.assertIn("stale motor command", fault["0"]["error"])
        self.assertEqual(fault["1"]["state"], "ready")
        old, live = log["after_reset"]["1"], fault["1"]
        self.assertEqual(live["episode_id"], old["episode_id"])
        self.assertEqual(live["generation"], old["generation"])
        self.assertGreater(live["exchanges"], old["exchanges"])
        self.assertEqual(live["steps"] - old["steps"], log["steps_during_stall"])
        self.assertGreater(log["steps_during_stall"], 0)
        self.assertEqual(log["after_recovery"]["0"]["generation"], 3)

    def test_failed_16_way_trials_do_not_count_as_complete_resets(self):
        for path in DATA.glob("stock16-*.json"):
            log = record(path.stem)
            if log["status"] == "passed":
                continue
            with self.subTest(trial=path.stem):
                self.assertEqual(log["status"], "failed")
                self.assertFalse(log.get("reset_isolated"))
                self.assertIn("ControllerFault", log["error"])
        startup = record("stock16-60hz-row6")
        self.assertNotIn("reset_host_step", startup)
        self.assertTrue(_can_retry(startup["unexpected_fault"]["8"]))
        active = record("stock16-300hz-retry")
        self.assertFalse(any(active["peer_max_abs_change"].values()))
        self.assertGreater(active["fault_at_step"], active["reset_host_step"])
        self.assertEqual(active["unexpected_fault"]["15"]["state"], "starting")
        self.assertFalse(_can_retry(active["unexpected_fault"]["10"]))

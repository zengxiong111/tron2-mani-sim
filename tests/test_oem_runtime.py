"""Offline guard tests and an opt-in local QEMU/MuJoCo integration test."""

import json
import os
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from unittest.mock import Mock

import numpy as np

from tron2_sim.oem_runtime import PREPARE, OEMRuntime, _hold_steps
from tron2_sim.trajectory import JointTrajectory


class RuntimeGuardTests(unittest.TestCase):
    def test_hold_requires_unbroken_bilateral_contact_and_lift(self):
        held = 0
        for _ in range(500):
            held = _hold_steps(held, 0.06, (0.1, 0.1))
        self.assertEqual(held, 500)
        for rise, forces in (
            (0.059, (1.0, 1.0)),
            (0.07, (0.0, 0.1)),
            (0.07, (0.1, 0.0)),
            (0.07, (0.1, np.nan)),
        ):
            with self.subTest(rise=rise, forces=forces):
                self.assertEqual(_hold_steps(held, rise, forces), 0)

    def test_background_failure_keeps_original_cause(self):
        driver = OEMRuntime.__new__(OEMRuntime)
        driver._stop = Event()
        driver._worker = Mock()
        driver._worker.is_alive.return_value = False
        driver._error = OSError("motor socket closed")
        for method in (driver.close, lambda: driver._call(None)):
            with self.assertRaisesRegex(RuntimeError, "motor socket closed") as caught:
                method()
            self.assertIs(caught.exception.__cause__, driver._error)

    def test_shutdown_timeout_aborts_only_owned_guest(self):
        driver = OEMRuntime.__new__(OEMRuntime)
        driver._stop = Event()
        driver._worker = Mock()
        driver._error = None
        guest = Mock()
        driver._pool = Mock(_workers=[guest])
        with self.assertRaisesRegex(TimeoutError, "aborted"):
            driver.close()
        guest.abort.assert_called_once_with()

    def test_invalid_command_never_enqueued(self):
        driver = OEMRuntime.__new__(OEMRuntime)
        driver._call = Mock()
        path = JointTrajectory.rest_to_rest(PREPARE, PREPARE, 1.0)
        for grip in (
            ("left", True),
            ("left", 1.01),
            ("unknown", 0.5),
            ("right", np.nan),
        ):
            with self.assertRaises(ValueError):
                driver.move(path, grip=grip)
        with self.assertRaisesRegex(ValueError, "dual-arm"):
            driver.move(
                JointTrajectory.rest_to_rest(PREPARE, PREPARE, 1.0, target_group=0)
            )
        wrist = list(PREPARE)
        wrist[5:7] = (0.9, 0.8)
        with self.assertRaisesRegex(ValueError, "WRIST"):
            driver.move(JointTrajectory.rest_to_rest(PREPARE, wrist, 1.0))
        for n in (True, 0, 201):
            with self.assertRaises(ValueError):
                driver.wait(n)
        driver._call.assert_not_called()


@unittest.skipUnless(
    os.environ.get("TRON2_RUN_OEM_VM") == "1", "requires prepared OEM assets and QEMU"
)
class RuntimeGuestTests(unittest.TestCase):
    def test_firmware_feedback_servo_grip_and_private_copy(self):
        import mujoco as mj

        with TemporaryDirectory() as tmp:
            trace = Path(tmp) / "feedback.jsonl"
            with OEMRuntime(trace_path=trace) as driver:
                data = mj.MjData(driver.model)
                initial = driver.snapshot(data)
                self.assertAlmostEqual(initial["sim_time_s"], data.time)
                np.testing.assert_allclose(
                    initial["q"][:14], PREPARE, atol=0.002, rtol=0.0
                )
                np.testing.assert_allclose(
                    data.body("red_block").xpos - data.body("base_Link").xpos,
                    initial["red_block_m"],
                    atol=1e-8,
                )
                data.qpos[:] = np.nan  # Must never feed back into the host.
                time.sleep(0.25)
                start = driver.wait(1)
                self.assertGreater(start["step_id"], initial["step_id"] + 40)
                self.assertGreater(start["command_seq"], initial["command_seq"])
                self.assertGreater(max(map(abs, start["effort"])), 0.01)
                q = np.array(start["q"][:14])
                target = q.copy()
                target[3] += 0.04
                path = JointTrajectory.rest_to_rest(q, target, 0.5)
                with self.assertRaisesRegex(ValueError, "START"):
                    driver.move(
                        JointTrajectory.rest_to_rest(target, q, 0.5), grip=("left", 0.2)
                    )
                self.assertEqual(driver.snapshot()["left"]["requested_opening"], 1.0)
                move = driver.move(path, grip=("right", 0.8))
                self.assertTrue(move["motion"]["reached"])
                self.assertGreater(move["motion"]["published_frames"], 2)
                np.testing.assert_allclose(move["q"][:14], target, atol=0.01, rtol=0.0)
                self.assertAlmostEqual(move["openings"][1], 0.8, delta=0.01)
                closed = driver.gripper("left", 0.0)
                self.assertLess(closed["openings"][0], 0.01)
                self.assertEqual(closed["continuous_hold_s"], 0.0)
                self.assertGreater(driver.gripper("left", 1.0)["openings"][0], 0.99)
            with self.assertRaises(RuntimeError):
                driver.snapshot()
            rows = [json.loads(line) for line in trace.read_text().splitlines()]
            self.assertEqual(len(rows), len(driver.trace))
            self.assertEqual(
                [r["step_id"] for r in rows],
                list(range(40, rows[-1]["step_id"] + 1, 40)),
            )
            self.assertTrue(all(r["episode_id"] == initial["episode_id"] for r in rows))

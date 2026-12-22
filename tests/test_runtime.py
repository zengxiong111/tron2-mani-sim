"""Thread ownership, action generations, measured results and live control."""

from concurrent.futures import ThreadPoolExecutor
import json
import os
import threading
import time
import unittest
from unittest.mock import Mock

import numpy as np

from tron2_sim import (
    CompletionPolicy, ControllerFault, ControlRejected, ControlRuntime, EESample, JointState,
    JointTrajectory, MotorCommand, MotorFeedback, ResetSpec, VMPool,
)
from tron2_sim.backends import create_plant


POSE = (0., 0., 0., 1., 0., 0., 0.)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.client = Mock()
        self.client.move_j.return_value = {"success": 1}
        self.client.get_ee_sample.side_effect = lambda: EESample(2, time.monotonic_ns(), (POSE, POSE))
        self.q = np.zeros(16)
        self.state = JointState(self.q, np.zeros(16), np.zeros(16), np.zeros(16))
        self.fb = MotorFeedback(MotorCommand(1, self.q, *[np.zeros(16) for _ in range(4)]),
                                1, 1, POSE[:3], POSE[:3], .2)
        self.rt = ControlRuntime(self.client, self.state, self.fb, joint_limits=np.tile([-2., 2.], (16, 1)))
        self.addCleanup(self.rt._io.shutdown)
        self.addCleanup(self.rt._close)

    def tick(self, step):
        self.rt._exchange(self.fb)
        self.rt._advance(self.state, step, step * .01)

    def test_nonblocking_busy_and_caller_timeout(self):
        gate, started = threading.Event(), threading.Event()

        def delayed(*args, **kwargs):
            started.set()
            gate.wait(2)
            return {"success": 1}

        self.client.move_j.side_effect = delayed
        handle = self.rt.submit_move_j([0.] * 14, duration=1, policy=CompletionPolicy(settle_s=.02))
        with self.assertRaisesRegex(RuntimeError, "physics thread"):
            handle.result(.01)
        self.tick(1)
        self.assertTrue(started.wait(1))
        self.assertEqual(self.rt.cancel(handle.action_id).status, "UNSUPPORTED")
        with self.assertRaisesRegex(RuntimeError, "BUSY"):
            self.rt.hold()
        with self.assertRaisesRegex(RuntimeError, "BUSY"):
            self.rt.submit_move_j([0.] * 14, duration=1)
        with ThreadPoolExecutor(1) as pool:
            with self.assertRaises(TimeoutError):
                pool.submit(handle.result, .005).result(1)
        for step in range(2, 8):
            self.tick(step)
        self.assertFalse(handle.done())
        gate.set()
        self.rt._action.future.result(1)
        for step in range(8, 15):
            self.tick(step)
        self.assertTrue(handle.result().reached)
        self.assertTrue(handle.result().accepted)
        self.assertIsNone(self.rt.health().active_action_id)
        self.client.move_j.assert_called_once()

    def test_inference_failure_and_reset_while_pending(self):
        pending = self.rt.submit_move_l(POSE, duration=1, target_group=0)
        self.rt.inference_failed(ValueError("model unavailable"))
        self.tick(1)
        self.assertEqual(pending.result().reason, "inference_failed")
        self.client.move_l.assert_not_called()
        with self.assertRaisesRegex(RuntimeError, "inference_failed"):
            self.rt.submit_move_l(POSE, duration=1, target_group=0)
        self.assertEqual(self.rt.health().last_error, "model unavailable")
        self.rt.resume()
        handle = self.rt.submit_move_p(POSE, duration=1, target_group=1)
        self.rt._close()
        self.rt._close()
        self.client.move_p.assert_not_called()
        self.assertEqual(handle.result().status, "reset")
        self.assertIsNone(handle.result().accepted)
        with self.assertRaisesRegex(RuntimeError, "closed"):
            self.rt.submit_move_j([0.] * 14, duration=1)

    def test_inflight_reset_discards_late_result(self):
        gate = threading.Event()
        self.client.move_j.side_effect = lambda *a, **kw: gate.wait(1) and {"success": 1}
        handle = self.rt.submit_move_j([0.] * 14, duration=1)
        self.tick(1)
        pending = self.rt._action.future
        self.rt._close()
        gate.set()
        pending.result(1)
        self.assertEqual(handle.result().status, "reset")
        self.assertIsNone(handle.result().accepted)

    def test_accepted_but_stalled_is_not_blocked(self):
        handle = self.rt.submit_move_j([.25] * 14, duration=1, policy=CompletionPolicy(sim_timeout_s=.1))
        self.tick(1)
        self.rt._action.future.result(1)
        for i in range(2, 12):
            self.tick(i)
        result = handle.result()
        self.assertEqual(result.status, "timeout")
        self.assertIn("no_progress", result.reason)
        self.assertTrue(result.accepted)
        self.assertFalse(result.reached)
        self.assertEqual(result.joint_error_rad, .25)
        self.assertEqual(self.rt.health().loop_state, "reset_required")
        json.dumps(result.to_dict(), allow_nan=False)

    def test_rejected_and_explicit_blocked(self):
        self.client.move_j.side_effect = ControlRejected("unreachable")
        handle = self.rt.submit_move_j([.1] * 14, duration=1)
        self.tick(1)
        with self.assertRaises(ControlRejected):
            self.rt._action.future.result(1)
        self.tick(2)
        self.assertEqual(handle.result().status, "rejected")
        self.assertFalse(handle.result().accepted)
        other = self.rt.submit_move_l(POSE, duration=1, target_group=1)
        self.rt.report_blocked(other.action_id, "host contact")
        self.tick(3)
        self.assertEqual(other.result().status, "blocked")
        self.client.move_l.assert_not_called()

    def test_health_fault_retains_last_valid_snapshot(self):
        handle = self.rt.submit_move_j([0.] * 14, duration=1)
        old = self.rt.snapshot()
        self.q[:] = .2
        self.assertEqual(old.q[0], 0.)
        self.rt._cmd_ns -= 251_000_000
        with self.assertRaises(ControllerFault) as fault:
            self.rt._exchange(self.fb)
        self.rt._fault(fault.exception)
        self.assertEqual(self.rt.health().loop_state, "controller_fault")
        self.assertEqual(handle.result().actual_q, old.q)
        self.assertEqual(handle.result().status, "controller_fault")
        self.assertIs(self.rt.snapshot(), old)

    def test_deadline_and_start_pose_rechecked_on_dispatch(self):
        h = self.rt.submit_trajectory(JointTrajectory(np.zeros((2, 14)), [0., 1.]))
        self.q[6] = .03
        self.tick(1)
        self.assertEqual(h.result().reason, "START_MISMATCH")
        self.assertEqual(h.result().published_frames, 0)
        self.client.servo_stream.assert_not_called()
        h = self.rt.submit_move_j([0.] * 14, duration=1, policy=CompletionPolicy(wall_timeout_s=.001))
        self.rt._action.wall -= 1.
        self.tick(2)
        self.assertIn("wall_timeout", h.result().reason)
        self.client.move_j.assert_not_called()


@unittest.skipUnless(os.getenv("TRON2_LIVE") == "1", "requires prepared V2.8.7 guest and MuJoCo")
class LiveRuntimeTests(unittest.TestCase):
    def test_measured_moves_and_mid_servo_reset(self):
        plant = create_plant("mujoco")
        self.addCleanup(plant.close)
        q = np.zeros(14)
        q[[0, 1, 3, 7, 8, 10]] = [-.25, .1, -1.1, -.25, -.1, -1.1]
        with VMPool() as pool, pool.acquire(plant, initial=ResetSpec(q)) as env:
            rt = env.runtime
            frame = rt.snapshot()
            with self.assertRaises(ValueError):
                env.reset(initial=ResetSpec([4.] * 14))
            self.assertIs(env.runtime, rt)
            q[3] -= .08
            for op in ("move_j", "move_p", "move_l"):
                if op == "move_j":
                    h = rt.submit_move_j(q, duration=1.5)
                else:
                    # Take a new FK after the previous action, never a command pose.
                    count = rt.snapshot().fk_seq
                    until = time.monotonic() + 3
                    while rt.snapshot().fk_seq == count and time.monotonic() < until:
                        env.loop.tick()
                    target = np.array(rt.snapshot().ee_pose[:7])
                    target[0] += .02 if op == "move_p" else -.02
                    h = getattr(rt, "submit_" + op)(target, duration=1.5, target_group=0)
                while not h.done():
                    env.loop.tick()
                result = h.result()
                self.assertTrue(result.reached and result.accepted, result.to_dict())
                json.dumps(result.to_dict(), allow_nan=False)
            start = np.array(rt.snapshot().q[:14])
            goal = start.copy()
            goal[3] -= .1
            interrupted = rt.submit_trajectory(JointTrajectory([start, goal], [0., 2.]))
            sim0 = plant.time
            while plant.time < sim0 + .6:
                env.loop.tick()
            env.reset()
            self.assertEqual(interrupted.result().status, "reset")
            self.assertGreater(interrupted.result().published_frames, 0)
            with self.assertRaisesRegex(RuntimeError, "STALE_OBSERVATION"):
                env.runtime.submit_move_j(goal, duration=1, observed=frame)
            while plant.time < .3:
                env.loop.tick()
            np.testing.assert_allclose(env.runtime.snapshot().q[3], -.065, atol=.002)

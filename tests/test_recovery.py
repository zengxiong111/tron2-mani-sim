"""Stop confirmation must depend on new controller and plant measurements."""

from concurrent.futures import Future
from contextlib import nullcontext
from dataclasses import replace
import time
from types import SimpleNamespace
import unittest

import numpy as np

from tron2_sim import CompletionPolicy, ControlRuntime, JointState, JointTrajectory, MotorCommand, MotorFeedback
from tron2_sim.timing import HostTiming


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.command = np.zeros(16)
        q = np.zeros(16)
        self.state = JointState(q, q, q, q)
        self.fb = MotorFeedback(MotorCommand(1, self.command, q, q, q, q), 1, 1, (0.,)*3, (0.,)*3, .1)
        client = SimpleNamespace(get_ee_sample=lambda: None,
                                 servo_stream=lambda: nullcontext(SimpleNamespace(servo_j=lambda *a, **k: True)))
        self.rt = ControlRuntime(client, self.state, self.fb, joint_limits=np.tile([-2., 2.], (16, 1)))
        self.addCleanup(self.rt._drain)
        self.addCleanup(self.rt._close)
        self.path = JointTrajectory(np.zeros((2, 14)), [0., .5])
        self.policy = CompletionPolicy(settle_s=.002)

    def tick(self, *, fresh=True):
        i = self.rt.snapshot().step_id + 1
        if fresh:
            self.fb = replace(self.fb, receive_count=self.fb.receive_count + 1)
        self.rt._exchange(self.fb)
        return self.rt._advance(self.state, i, i * .001)

    def interrupt(self, *, timeout=False):
        policy = replace(self.policy, sim_timeout_s=.002) if timeout else self.policy
        handle = self.rt.submit_trajectory(self.path, policy=policy, hold_s=0.)
        self.tick()
        if not timeout:
            self.rt.report_blocked(handle.action_id, "contact")
        self.tick()
        self.rt._action.future.result(1.)
        return handle

    def test_stop_then_only_checked_fresh_retreat_then_replan(self):
        h = self.interrupt()
        for _ in range(6):
            self.tick(fresh=False)
        self.assertFalse(h.done())
        for _ in range(8):
            self.tick()
            if h.done():
                break
        self.assertTrue(h.done())
        self.assertEqual(h.result().status, "blocked")
        self.assertTrue(h.result().diagnostics["stop_confirmed"])
        with self.assertRaisesRegex(RuntimeError, "retreat_required"):
            self.rt.submit_move_j([0.]*14, duration=1.)
        with self.assertRaisesRegex(RuntimeError, "fresh"):
            self.rt.submit_trajectory(self.path, observed=self.rt.snapshot(), retreat_from=h.action_id)
        fresh = self.tick()
        opts = dict(observed=fresh, retreat_from=h.action_id, policy=self.policy, hold_s=0.)
        with self.assertRaisesRegex(ValueError, "PATH_VALIDATOR_REQUIRED"):
            self.rt.submit_trajectory(self.path, **opts)
        with self.assertRaisesRegex(ValueError, "PATH_REJECTED"):
            self.rt.submit_trajectory(self.path, path_validator=lambda _: False, **opts)
        retreat = self.rt.submit_trajectory(self.path, path_validator=lambda _: True, **opts)
        self.tick()
        self.rt._advance(self.state, 600, .6)
        # The publisher can start after the previous frame. Keep ticking while it runs.
        for i in range(1, 200):
            if retreat.done():
                break
            time.sleep(.001)
            self.rt._advance(self.state, 600 + 10*i, .6 + .01*i)
        self.assertTrue(retreat.result().reached)
        self.assertEqual(retreat.result().diagnostics["retreat_from"], h.action_id)
        self.rt.submit_move_j([0.]*14, duration=1.)

    def test_unconfirmed_reference_requires_reset(self):
        h = self.interrupt()
        self.command[0] = .1
        for _ in range(10):
            self.tick()
        self.assertFalse(h.done())
        self.rt._action.cancel_at -= 4
        self.tick()
        self.assertFalse(h.result().diagnostics["stop_confirmed"])
        with self.assertRaisesRegex(RuntimeError, "reset_required"):
            self.rt.hold()

    def test_timeout_can_stop_servo_but_not_move(self):
        h = self.interrupt(timeout=True)
        for _ in range(6):
            self.tick()
        self.assertEqual(h.result().status, "timeout")
        self.assertTrue(h.result().diagnostics["stop_confirmed"])
        self.assertEqual(self.rt.health().loop_state, "retreat_required")

    def test_inference_clocks_and_exposure(self):
        with self.assertRaises(ValueError):
            HostTiming("lockstep")
        with self.assertRaises(ValueError):
            HostTiming(dt=.004)
        for mode in ("continuous", "realtime"):
            future = Future()
            timing = HostTiming(mode, render_hz=50)
            self.assertEqual(timing.steps_for(1.2), 1200)
            self.assertTrue(timing.due(20, render=True))
            self.assertFalse(timing.due(20))
            obj = np.zeros(3)
            end = self.rt.snapshot().step_id + 80

            def step():
                obj[0] += 1
                if self.tick().step_id == end:
                    future.set_result("ok")

            answer, log = timing.wait(self.rt, future, step, scene=lambda: obj,
                                      observe=lambda frame: frame.sim_time_s)
            self.assertEqual(answer, "ok")
            self.assertEqual(log["steps"], 80)
            self.assertEqual(log["before"]["scene"][0], 0.)
            self.assertEqual(log["after"]["scene"][0], 80.)
            self.assertEqual(len(log["observations"]), 2)
            self.assertAlmostEqual(log["observations"][-1]["capture_time_s"], end / 1000)
        failed = Future()
        failed.set_exception(ValueError("model error"))
        with self.assertRaisesRegex(ValueError, "model error"):
            timing.wait(self.rt, failed, step)
        self.assertEqual(self.rt.health().loop_state, "inference_failed")

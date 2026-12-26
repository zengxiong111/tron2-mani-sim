"""Shared-world regressions with real leases, runtimes and CPU Torch buffers."""

from concurrent.futures import ThreadPoolExecutor
from importlib.util import find_spec
import threading
from types import SimpleNamespace
import time
import unittest

import numpy as np

from examples.shared_world_benchmark import TensorScene, loopback_pool, run
from tron2_sim import JointState, ResetSpec
from tron2_sim.shared_world import SharedWorld


def tick_until(host, world, condition):
    end = time.monotonic() + 3.
    while not condition():
        if time.monotonic() >= end:
            raise AssertionError(f"unmet condition, controller status {world.status()}")
        host.tick(world)
        time.sleep(.0005)


class SharedClockTests(unittest.TestCase):
    def test_invalid_activation_limits(self):
        batch = SimpleNamespace(dt=.001, env_ids=(0, 1))
        for cap in (0, -1, True, 1.5):
            with self.subTest(cap=cap), self.assertRaisesRegex(ValueError, "activation_parallelism"):
                SharedWorld(None, batch, activation_parallelism=cap)

    def test_batched_numpy_host_with_sparse_ids(self):
        """Exercise the core protocol on the minimal NumPy-only package install."""
        q = np.zeros((2, 16))
        q[0, 0] = .3
        effort = np.zeros_like(q)
        rows = {}
        for index, i in enumerate((9, 2)):
            rows[i] = SimpleNamespace(
                joint_limits=np.tile([-2., 2.], (16, 1)), limits=np.tile([-1., 1.], (16, 1)),
                read_state=lambda k=index: JointState(q[k], np.zeros(16), np.zeros(16), effort[k]),
            )
        batch = SimpleNamespace(
            dt=.001, env_ids=(9, 2), for_env=rows.__getitem__,
            read_states=lambda **kwargs: tuple(row.read_state() for row in rows.values()),
            write_efforts=lambda tau, **kwargs: np.copyto(effort, tau),
        )
        with loopback_pool(2) as (pool, _), SharedWorld(pool, batch) as world:
            world.begin()
            for step in range(100):
                world.before_step(sim_time_s=step * .001)
                frames = world.after_step(sim_time_s=(step + 1) * .001)
                if not world.inactive_ids:
                    break
                time.sleep(.001)
            self.assertEqual(set(frames), {9, 2})
            self.assertAlmostEqual(frames[9].q[0], .3)
            np.testing.assert_allclose(effort, .1)
            self.assertNotEqual(frames[9].episode_id, frames[2].episode_id)


@unittest.skipUnless(find_spec("torch"), "requires PyTorch for the batch scene double")
class SharedWorldTests(unittest.TestCase):
    def test_bounded_handshakes_leave_active_rows_running(self):
        host = TensorScene(3)
        gate = threading.Event()
        entered = []

        def delayed(original, row_id):
            def connect(*args):
                entered.append(row_id)
                if not gate.wait(3):
                    raise TimeoutError("handshake gate")
                return original(*args)
            return connect

        with (loopback_pool(3) as (pool, _),
              SharedWorld(pool, host.adapter, activation_parallelism=1) as world):
            world.begin()
            tick_until(host, world, lambda: not world.inactive_ids)
            healthy = world.runtime(2)
            before = healthy.snapshot().step_id
            try:
                for i in (0, 1):
                    lease = world._rows[i].lease
                    lease._activate_shared = delayed(lease._activate_shared, i)
                    world.reset(i, initial=ResetSpec([0.] * 14))
                tick_until(host, world, lambda: bool(entered))
                for _ in range(10):
                    self.assertEqual(set(host.tick(world)), {2})
                self.assertEqual(len(entered), 1)
                self.assertGreaterEqual(healthy.snapshot().step_id - before, 10)
            finally:
                gate.set()
            tick_until(host, world, lambda: not world.inactive_ids)
            self.assertCountEqual(entered, [0, 1])
            self.assertIs(world.runtime(2), healthy)

    def test_four_eight_sixteen_rows_recover_faults_without_pausing_healthy_rows(self):
        for size in (4, 8, 16):
            with self.subTest(size=size):
                report = run(size, steps=15)
                events = {event["event"]: event["rows"] for event in report["events"]}
                self.assertGreater(report["healthy_steps_during_stall"], 0)
                self.assertIn("exchange timeout", events["isolated"][1]["error"])
                self.assertIn("BrokenPipeError", events["isolated"][2]["error"])
                self.assertIn("stale motor command", events["stale_command"][2]["error"])
                self.assertEqual(events["single_reset"][0]["generation"], 2)
                self.assertEqual(events["all_rejoined"][2]["generation"], 3)
                for i, row in events["all_rejoined"].items():
                    self.assertEqual(row["state"], "ready")
                    if i >= 3:
                        self.assertEqual(row["episode_id"], events["ready"][i]["episode_id"])

    def test_reset_retires_in_flight_reply_old_actions_and_only_that_rows_cache(self):
        host = TensorScene(2)
        caches = {}
        with (loopback_pool(2) as (pool, bridges),
              SharedWorld(pool, host.adapter, clear_cache=lambda i: caches.pop(i, None)) as world):
            world.begin()
            tick_until(host, world, lambda: not world.inactive_ids)
            old = world.runtime(0)
            other = world.runtime(1)
            stalled = bridges[0][0]
            stalled.gate.clear()
            try:
                tick_until(host, world, stalled.blocked.is_set)
                caches.update({0: "old", 1: "valid"})
                frame = old.snapshot()
                handle = old.submit_move_j(frame.q[:14], duration=1., observed=frame)
                world.reset(0, initial=ResetSpec([.25] * 14))
                self.assertEqual(handle.result().status, "reset")
                self.assertEqual(caches, {1: "valid"})
                with self.assertRaisesRegex(RuntimeError, "closed"):
                    old.hold()
                self.assertFalse(stalled.closed)
                before = other.snapshot().step_id
                for _ in range(8):
                    frames = host.tick(world)
                    self.assertEqual(set(frames), {1})
                    self.assertEqual(host.data.joint_effort_target[0, 0].item(), 0.)
                self.assertEqual(other.snapshot().step_id, before + 8)
            finally:
                stalled.gate.set()
            tick_until(host, world, lambda: not world.inactive_ids)
            new = world.runtime(0)
            self.assertTrue(stalled.closed)
            self.assertNotEqual(new.episode_id, frame.episode_id)
            self.assertIs(other, world.runtime(1))
            self.assertEqual(new.snapshot().step_id, 1)
            np.testing.assert_allclose(new.snapshot().q[:14], .25, atol=1e-5)
            with self.assertRaisesRegex(RuntimeError, "STALE_OBSERVATION"):
                new.submit_move_j(frame.q[:14], duration=1., observed=frame)

    def test_bad_feedback_faults_one_action_and_preserves_the_error_after_cleanup(self):
        host = TensorScene(2)
        with loopback_pool(2) as (pool, bridges), SharedWorld(pool, host.adapter) as world:
            world.begin()
            tick_until(host, world, lambda: not world.inactive_ids)
            runtime = world.runtime(0)
            handle = runtime.submit_move_j([0.] * 14, duration=1.)
            host.data.joint_pos[0, 0] = float("nan")
            self.assertEqual(set(host.tick(world)), {1})
            self.assertEqual(handle.result().status, "controller_fault")
            self.assertIn("invalid Isaac Lab feedback", handle.result().reason)
            tick_until(host, world, lambda: bridges[0][0].closed)
            self.assertIn("invalid Isaac Lab feedback", world.status()[0]["error"])
            self.assertEqual(host.data.joint_effort_target[0, 0], 0.)
            world.reset(0, initial=ResetSpec([0.] * 14))
            tick_until(host, world, lambda: not world.inactive_ids)
            self.assertIsNone(world.status()[0]["error"])

    def test_clocks_ownership_and_stationary_activation_are_checked(self):
        host = TensorScene(2)
        with loopback_pool(2) as (pool, _), SharedWorld(pool, host.adapter) as world:
            with self.assertRaises(ValueError):
                world.begin(initials={1: ResetSpec([10.] * 14)})
            host.data.joint_vel[1, 2] = .1
            world.begin()
            self.assertIn("stationary", world.status()[1]["error"])
            with ThreadPoolExecutor(1) as agent, self.assertRaisesRegex(RuntimeError, "thread"):
                agent.submit(world.before_step, sim_time_s=0.).result(timeout=1.)
            world.before_step(sim_time_s=0.)
            with self.assertRaises(RuntimeError):
                world.before_step(sim_time_s=0.)
            with self.assertRaises(RuntimeError):
                world.reset(1)
            with self.assertRaises(ValueError):
                world.after_step(sim_time_s=.002)
            self.assertEqual(host.steps, 0)
            self.assertEqual(host.writes, 1)

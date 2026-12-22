"""Drive real leases and callbacks with a recording host and loopback substitutes."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import replace
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from tron2_sim import ControllerClient, JointState, MotorCommand, MotorFeedback, VMPool
from tron2_sim.client import ControllerFault, EESample
from tron2_sim.pool import _VM
from tron2_sim.reset import ResetSpec
from tron2_sim.runtime import UnsupportedClockMode


class Host:
    """Two scenes in one clock domain, with a non-zero host time origin."""

    def __init__(self):
        self.steps = 0
        self.obj = 5
        self.a, self.b = Adapter(0.1), Adapter(-0.2)

    @property
    def time(self):
        return 12. + self.steps * 0.001

    def step(self):
        self.steps += 1
        self.obj += 1
        self.a.q[0] += 1e-6
        self.b.q[0] -= 1e-6


class Adapter:
    dt = 0.001
    limits = np.tile([-10., 10.], (16, 1))
    joint_limits = np.tile([-3., 3.], (16, 1))

    def __init__(self, elbow):
        self.q = np.zeros(16)
        self.q[3] = elbow
        self.tau = np.zeros(16)
        self.writes = self.initializations = 0

    def read_state(self):
        return JointState(self.q.copy(), np.zeros(16), np.zeros(16), self.tau.copy())

    def write_effort(self, tau):
        self.writes += 1
        self.tau[:] = tau

    def set_initial_state(self, spec):
        self.initializations += 1
        self.q[:14] = spec.arm_q


class Bridge:
    def __init__(self, session):
        self.session = session
        self.sequence = self.closed = 0
        self.command = None
        self.reply_ms = 0.1

    def exchange(self, state):
        if self.closed:
            raise AssertionError("attempted to use an expired motor bridge")
        self.sequence += 1
        if self.command is None:
            self.command = MotorCommand(1, state.positions.copy(), np.zeros(16),
                                        np.zeros(16), np.ones(16), np.zeros(16))
        return MotorFeedback(self.command, 15 + self.sequence, 1, (0.,)*3, (0.,)*3, self.reply_ms)

    def close(self):
        self.closed += 1


@contextmanager
def guests(size=1):
    bridges = []

    def connect(**kwargs):
        bridge = Bridge(f"session-{len(bridges)}")
        bridges.append(bridge)
        return bridge

    def fk():
        return EESample(1, time.monotonic_ns(), ((0., 0., 0., 1., 0., 0., 0.),)*2)

    with (patch.object(_VM, "start"), patch.object(_VM, "stop"), patch.object(_VM, "abort"),
          patch.object(_VM, "port", 1234, create=True), patch.object(_VM, "control_port", 1235, create=True),
          patch("tron2_sim.pool.MotorBridge", side_effect=connect),
          patch.object(ControllerClient, "status", return_value={"ready": True, "servo_ready": True}),
          patch.object(ControllerClient, "get_ee_sample", side_effect=fk),
          VMPool(size) as pool):
        yield pool, bridges


class EmbeddedTests(unittest.TestCase):
    def test_two_leases_one_world_no_implicit_steps_or_reset(self):
        host = Host()
        with guests(2) as (pool, bridges), pool.attach(host.a) as a, pool.attach(host.b) as b:
            self.assertFalse(bridges)
            self.assertEqual(a.begin_episode().positions[3], 0.1)
            self.assertEqual(b.begin_episode().positions[3], -0.2)
            first = a.runtime.snapshot()
            self.assertEqual(first.step_id, 0)
            self.assertEqual(first.sim_time_s, 0.)
            with self.assertRaises(TimeoutError), pool.attach(host.a, timeout=0):
                pass
            for _ in range(1000):
                a.before_step(sim_time_s=host.time)
                b.before_step(sim_time_s=host.time)
                host.step()
                fa = a.after_step(sim_time_s=host.time)
                fb = b.after_step(sim_time_s=host.time)
            self.assertEqual((fa.step_id, fb.step_id), (1000, 1000))
            self.assertAlmostEqual(fa.sim_time_s, 1.)
            self.assertEqual(host.steps, 1000)
            self.assertEqual((host.a.writes, host.b.writes), (1000, 1000))
            self.assertEqual(first.q[0], 0.)  # no aliasing with live buffers
            self.assertAlmostEqual(host.a.tau[0], -0.000999)
            self.assertAlmostEqual(host.b.tau[0], 0.000999)
            self.assertEqual(host.a.initializations + host.b.initializations, 0)
            a.end_episode()
            a.end_episode()
            b.before_step(sim_time_s=host.time)
            host.step()
            self.assertEqual(b.after_step(sim_time_s=host.time).step_id, 1001)
        self.assertEqual([bridge.closed for bridge in bridges], [1, 1])
        for _ in range(100):
            host.step()
        self.assertEqual((host.steps, host.obj), (1101, 1106))

    def test_refuse_freeze_and_invalid_pose_before_mutation(self):
        host = Host()
        with guests() as (pool, bridges):
            with self.assertRaises(UnsupportedClockMode), pool.attach(host.a, pause_physics=True):
                pass
            with pool.attach(host.a, timeout=0) as session:
                with self.assertRaises(ValueError):
                    session.begin_episode(initial=ResetSpec([4.] * 14))
                self.assertEqual(host.a.initializations, 0)
                self.assertFalse(bridges)
                session.begin_episode(initial=ResetSpec([0.2]*14))
                self.assertEqual(host.a.initializations, 1)
                np.testing.assert_allclose(host.a.q[:14], 0.2)
                self.assertEqual(host.b.q[3], -0.2)
                self.assertEqual(host.obj, 5)

    def test_missing_step_and_wrong_thread(self):
        host = Host()
        with guests() as (pool, _), pool.attach(host.a) as session, ThreadPoolExecutor(1) as agent:
            session.begin_episode()
            with self.assertRaisesRegex(RuntimeError, "thread"):
                agent.submit(session.before_step, sim_time_s=host.time).result(timeout=1)
            self.assertEqual(host.a.writes, 0)
            with self.assertRaises(RuntimeError):
                session.after_step(sim_time_s=host.time)
        with guests() as (pool, _), pool.attach(host.a) as session:
            session.begin_episode()
            session.before_step(sim_time_s=host.time)
            with self.assertRaises((RuntimeError, ValueError)):
                session.after_step(sim_time_s=host.time)  # host forgot to advance physics

    def test_delayed_agent_and_episode_boundary(self):
        host = Host()
        thinking, reply = threading.Event(), threading.Event()

        def delayed_action(runtime):
            frame = runtime.snapshot()
            thinking.set()
            if not reply.wait(2):
                raise AssertionError("agent barrier timed out")
            return runtime.submit_move_j(frame.q[:14], duration=1., observed=frame)

        with (guests() as (pool, _), pool.attach(host.a, max_observation_age_s=1.) as session,
              ThreadPoolExecutor(1) as agent):
            session.begin_episode()
            runtime = session.runtime
            frame = runtime.snapshot()
            delayed = agent.submit(delayed_action, runtime)
            self.assertTrue(thinking.wait(1))
            session.before_step(sim_time_s=host.time)
            host.step()
            fresh = session.after_step(sim_time_s=host.time)
            self.assertGreater(fresh.step_id, frame.step_id)
            self.assertEqual(host.obj, 6)
            # Age the captured frame without relying on thread scheduling.
            expired = replace(frame, host_rx_ns=frame.host_rx_ns - 2_000_000_000)
            with self.assertRaisesRegex(RuntimeError, "STALE_OBSERVATION"):
                runtime.submit_move_j(frame.q[:14], duration=1., observed=expired)
            with self.assertRaisesRegex(RuntimeError, "OBSERVATION_REQUIRED"):
                runtime.submit_move_j(frame.q[:14], duration=1.)
            handle = runtime.submit_move_j(fresh.q[:14], duration=1., observed=fresh)
            with self.assertRaisesRegex(RuntimeError, "BUSY"):
                runtime.hold()
            with self.assertRaisesRegex(RuntimeError, "physics thread"):
                handle.result()
            session.end_episode()
            session.begin_episode()
            reply.set()
            self.assertEqual(handle.result().status, "reset")
            with self.assertRaises(RuntimeError):
                delayed.result(timeout=1)
            with self.assertRaisesRegex(RuntimeError, "STALE_OBSERVATION"):
                session.runtime.submit_move_j(frame.q[:14], duration=1., observed=frame)
            self.assertIsNone(session.runtime.health().active_action_id)

    def test_bad_reply_isolated_to_faulty_lease(self):
        host = Host()
        with guests(2) as (pool, bridges), pool.attach(host.b) as good:
            good.begin_episode()
            with pool.attach(host.a) as bad:
                bad.begin_episode()
                last = bad.runtime.snapshot()
                handle = bad.runtime.submit_move_j(last.q[:14], duration=1., observed=last)
                bridges[-1].reply_ms = 251.
                with self.assertRaisesRegex(ControllerFault, "stale"):
                    bad.before_step(sim_time_s=host.time)
                self.assertEqual(handle.result().status, "controller_fault")
                self.assertEqual(handle.result().actual_q, last.q)
                self.assertEqual(host.a.writes, 0)
                self.assertEqual(bad.runtime.health().loop_state, "controller_fault")
                with self.assertRaisesRegex(RuntimeError, "controller_fault"):
                    bad.runtime.submit_move_j(last.q[:14], duration=1.)
            good.before_step(sim_time_s=host.time)
            host.step()
            self.assertEqual(good.after_step(sim_time_s=host.time).step_id, 1)
            self.assertEqual(good.runtime.health().loop_state, "ready")
            with pool.attach(host.a, timeout=0) as recovered:
                recovered.begin_episode()
                self.assertIsNone(recovered.runtime.health().active_action_id)
                self.assertNotEqual(recovered.runtime.snapshot().episode_id, last.episode_id)

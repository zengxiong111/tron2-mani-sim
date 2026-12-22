"""Standalone pacing under deterministic host and motor exchange delays."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from tron2_sim.runner import SimulationLoop


class Clock:
    def __init__(self):
        self.now = 500.

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class PacingTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        timer = patch("tron2_sim.runner.time", self.clock)
        timer.start()
        self.addCleanup(timer.stop)
        self.indices = []
        state = SimpleNamespace(positions=np.zeros(16), velocities=np.zeros(16))
        plant = SimpleNamespace(dt=.001, limits=None, state=lambda: state,
                                step=lambda effort, external: self.indices.append(external))
        command = SimpleNamespace(effort=lambda q, dq, limits: np.zeros(16))
        feedback = SimpleNamespace(command=command)
        self.loop = SimulationLoop(plant, SimpleNamespace(exchange=lambda state: feedback))
        self.loop.runtime = Mock()
        self.tick()  # The first command establishes the wall origin at step zero.

    def tick(self):
        self.loop.tick(external_torque=lambda step: step)

    def test_fractional_steps_preserved_at_300_hz(self):
        for tick in range(1, 301):
            self.tick()
            self.assertEqual(self.loop.steps, round(tick / 300 / .001))
        self.assertEqual(self.loop.discarded_wall_steps, 0)
        self.assertEqual(self.indices, list(range(1000)))

    def test_no_repayment_burst_after_long_host_pause(self):
        # The failed render trace had a 161 ms gap, then 96 ms of physics
        # inside a 25 ms Servo slot. Replay the gap and resume normal pacing.
        for _ in range(9):
            self.tick()
        self.clock.sleep(.161)
        self.tick()
        self.assertEqual(self.loop.steps, 30 + 12)
        self.assertEqual(self.loop.discarded_wall_steps, 149)
        with self.assertRaises(AttributeError):
            self.loop.discarded_wall_steps = 0
        resumed = self.clock.now
        steps = self.loop.steps
        for _ in range(32):
            self.tick()
            elapsed = self.clock.now - resumed
            self.assertEqual(self.loop.steps - steps, round(elapsed / .001))
            _, count, sim_s = self.loop.runtime._advance.call_args.args
            self.assertEqual(count, len(self.indices))
            self.assertEqual(sim_s, count * .001)
        self.assertEqual(self.loop.first_wall, 500.)
        self.assertEqual(self.loop.discarded_wall_steps, 149)
        self.assertEqual(self.indices, list(range(self.loop.steps)))

    def test_sustained_20_ms_delay_keeps_the_existing_step_budget(self):
        for tick in range(1, 26):
            self.clock.sleep(.020)
            self.tick()
            self.assertEqual(self.loop.steps, tick * 12)
            self.assertEqual(self.loop.discarded_wall_steps, tick * 8)
        self.clock.sleep(.004)
        self.tick()
        self.assertEqual(self.loop.steps, 304)
        self.assertEqual(self.loop.discarded_wall_steps, 200)

"""Shared feedback loop for built-in simulators and the benchmark API."""

import time
import numpy as np


class SimulationLoop:
    """Pace state exchanges and hold the latest motor command between replies."""

    def __init__(self, plant, bridge, rate=300):
        self.plant = plant
        self.bridge = bridge
        self.period = 1 / rate
        self.deadline = time.monotonic()
        self.first_wall = None
        self.steps = 0

    def tick(self, external_torque=None):
        now = time.monotonic()
        if self.deadline > now:
            time.sleep(self.deadline - now)
        self.deadline = max(self.deadline + self.period, time.monotonic())
        feedback = self.bridge.exchange(self.plant.state())
        if feedback.command is None:
            return feedback
        now = time.monotonic()
        if self.first_wall is None:
            self.first_wall = now
        command = feedback.command
        target_steps = round((now - self.first_wall) / self.plant.dt)
        for _ in range(min(12, max(0, target_steps - self.steps))):
            state = self.plant.state()
            effort = command.effort(state.positions, state.velocities, self.plant.limits)
            external = np.zeros(16) if external_torque is None else external_torque(self.steps)
            self.plant.step(effort, external)
            self.steps += 1
        return feedback

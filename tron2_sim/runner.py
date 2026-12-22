"""Shared feedback loop for built-in simulators and the benchmark API."""

from concurrent.futures import ThreadPoolExecutor
import math
import threading
import time

import numpy as np

from .motion import cartesian_poses, joint_positions


def _trajectory(operation, start, target, group):
    if operation not in ("servo_j", "servo_p"):
        raise ValueError("expected servo_j or servo_p")
    validate = joint_positions if operation == "servo_j" else cartesian_poses
    a, b = (np.asarray(validate(v, group)) for v in (start, target))
    rotations = []
    if operation == "servo_p":
        # Each arm uses xyz + wxyz. Equivalent quaternions q and -q must
        # follow the shorter arc, never interpolate through a zero quaternion.
        for i in range(3, len(a), 7):
            part = slice(i, i + 4)
            dot = float(a[part] @ b[part])
            if dot < 0:
                b[part] *= -1
            rotations.append((part, math.acos(min(1.0, abs(dot)))))

    def sample(alpha):
        result = (1 - alpha) * a + alpha * b
        for part, angle in rotations:
            if angle < 1e-6:
                result[part] /= np.linalg.norm(result[part])
            else:
                result[part] = (math.sin((1 - alpha) * angle) * a[part]
                                + math.sin(alpha * angle) * b[part]) / math.sin(angle)
        return result

    return sample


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

    def run_servo(self, controller, operation, start, target, target_group=2, *,
                  duration=2.0, hold=0.5, rate=40, clock="sim", timeout=60, on_tick=None):
        """Stream a ServoJ/P ramp and hold while advancing physics on this thread.

        The Arm publisher runs on a wall-clock cadence even when simulation slows.
        Only ramp and hold progress use the selected clock. on_tick(feedback)
        runs on the physics thread. Publication does not establish convergence.
        """
        if clock not in ("sim", "wall"):
            raise ValueError("clock must be sim or wall")
        if (not all(map(math.isfinite, (duration, hold, rate, timeout)))
                or min(duration, rate, timeout) <= 0 or hold < 0):
            raise ValueError("positive duration, rate and timeout and nonnegative hold required")
        sample = _trajectory(operation, start, target, target_group)
        stop = threading.Event()
        sim_elapsed = 0.0

        def publish():
            send = getattr(stream, operation)
            frames = 0
            while not stop.is_set():
                now = time.monotonic()
                if now >= t0 + timeout:
                    raise TimeoutError("Servo trajectory exceeded wall timeout")
                progress = sim_elapsed if clock == "sim" else now - t0
                if not send(sample(min(1.0, progress / duration)), target_group=target_group):
                    raise RuntimeError("servo frame was not published")
                frames += 1
                if progress >= duration + hold:
                    return frames
                # Skip missed slots instead of sending a burst of late frames.
                deadline = t0 + (math.floor((time.monotonic() - t0) * rate) + 1) / rate
                stop.wait(max(0.0, min(deadline, t0 + timeout) - time.monotonic()))

        with controller.servo_stream() as stream, ThreadPoolExecutor(max_workers=1) as worker:
            sim_start, t0 = self.plant.time, time.monotonic()
            pending = worker.submit(publish)
            try:
                while not pending.done():
                    feedback = self.tick()
                    # Never read the simulator from a background thread.
                    sim_elapsed = self.plant.time - sim_start
                    if on_tick is not None:
                        on_tick(feedback)
            finally:
                stop.set()
            return {"frames": pending.result(), "wall_s": time.monotonic() - t0,
                    "sim_s": sim_elapsed, "clock": clock}

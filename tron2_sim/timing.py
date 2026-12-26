"""Host-side timing for inference. Servo publication stays on the runtime's wall clock."""

from copy import deepcopy
from dataclasses import dataclass
import math
import time

import numpy as np

from .client import ControllerFault
from .runtime import UnsupportedClockMode


@dataclass(frozen=True)
class HostTiming:
    """Cadences for a single 1 ms physics owner. All simulation times are in seconds."""

    mode: str = "continuous"
    dt: float = .001
    observation_hz: int = 25
    render_hz: int = 25

    def __post_init__(self):
        if self.mode not in ("continuous", "realtime"):
            raise UnsupportedClockMode("stock controller supports continuous and realtime only")
        if not math.isclose(self.dt, .001, rel_tol=0, abs_tol=1e-10):
            raise ValueError("expected a 1 ms physics step")
        for hz in (self.observation_hz, self.render_hz):
            if type(hz) is not int or hz <= 0 or 1000 % hz:
                raise ValueError("rates must divide 1000 Hz")

    def steps_for(self, seconds):
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError("invalid simulation duration")
        return math.ceil(seconds * 1000 - 1e-10)

    def due(self, step, *, render=False):
        period = 1000 // (self.render_hz if render else self.observation_hz)
        return step % period == 0

    def wait(self, runtime, future, step, *, scene=None, observe=None, timeout_s=60.):
        """Drive a pending model future on the physics owner, returning (answer, log).

        step() owns all mandatory I/O and advances physics. It can be a single
        embedded substep or a paced standalone tick. scene() samples independent
        object/gripper state. observe(frame) may return a simulation exposure
        timestamp. Never use the wall time of a render completion as exposure.
        """
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("invalid inference timeout")
        runtime._check_owner()
        runtime.hold()

        def sample():
            return dict(frame=runtime.snapshot().to_dict(), health=runtime.health().to_dict(),
                        scene=deepcopy(scene()) if scene else None)

        before = sample()
        initial = before["frame"]
        last = initial["step_id"]
        start = time.monotonic()
        captures = []
        drift = 0.
        peak_age = 0.
        while not future.done():
            if time.monotonic() - start >= timeout_s:
                exc = TimeoutError("inference timeout")
                runtime.inference_failed(exc)
                raise exc
            step()
            runtime._check_owner()
            frame = runtime.snapshot()
            if frame.episode_id != initial["episode_id"] or frame.step_id < last:
                raise RuntimeError("episode changed during inference")
            health = runtime.health()
            peak_age = max(peak_age, health.command_age_ms, health.last_exchange_age_ms)
            if peak_age > 250:
                error = ControllerFault("stale controller stream while waiting")
                runtime._fault(error)
                raise error
            drift = max(drift, float(np.max(np.abs(np.subtract(frame.q[:14], initial["q"][:14])))))
            period = 1000 // self.observation_hz
            if observe and frame.step_id // period > last // period:
                exposure = observe(frame)
                captures.append(dict(step_id=frame.step_id, sim_time_s=frame.sim_time_s,
                                     capture_time_s=exposure, host_ns=time.monotonic_ns()))
            last = frame.step_id
            if self.mode == "realtime":
                # Limit fast hosts. Never manufacture catch-up substeps on a slow host.
                delay = frame.sim_time_s - initial["sim_time_s"] - (time.monotonic() - start)
                if delay > 0:
                    time.sleep(delay)
        try:
            answer = future.result()
        except Exception as exc:
            runtime.inference_failed(exc)
            raise
        after = sample()
        end = after["frame"]
        return answer, dict(mode=self.mode, episode_id=initial["episode_id"], before=before, after=after,
                            wall_s=time.monotonic() - start, sim_s=end["sim_time_s"] - initial["sim_time_s"],
                            steps=end["step_id"] - initial["step_id"], hold_drift_rad=drift,
                            command_start=initial["command_seq"], command_end=end["command_seq"],
                            peak_feedback_age_ms=peak_age, observations=captures)

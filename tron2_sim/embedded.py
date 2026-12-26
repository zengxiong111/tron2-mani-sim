"""Host-owned scene and clock. One pair of callbacks surrounds each host step."""

import math
import time

import numpy as np

from .client import JointState
from .pool import _Lease
from .reset import validate_initial
from .runner import MotorCycle


class EmbeddedSession(_Lease):
    """Never step, reset or close the host world, even on communication failure."""

    def _prepare_initial(self, initial):
        """Validate and copy the row on the physics owner before any VM work."""
        self._check()
        validate_initial(self.plant, initial)
        if initial is not None:
            self.plant.set_initial_state(initial)
        state = self.plant.read_state()
        arrays = state.arrays()
        q, dq = arrays[:2]
        limits = np.asarray(self.plant.joint_limits)
        if np.any(q < limits[:, 0] - 1e-6) or np.any(q > limits[:, 1] + 1e-6):
            raise ValueError("initial pose outside joint limits")
        if np.max(np.abs(dq)) > 1e-6:
            raise ValueError("stationary activation requires zero initial velocity")
        return JointState(*(a.copy() for a in arrays))

    def _activate_shared(self, state, initial):
        """Run on one serialized I/O worker. Only touch detached feedback."""
        self._disconnect()
        self._activate(state, initial, MotorCycle)
        # Transfer ownership before exposing this new runtime or any handles.
        self.runtime._owner = self._owner
        return self.runtime, self._cycle.bridge, self._cycle.feedback, time.monotonic()

    def begin_episode(self, *, initial=None):
        self._check()
        if self._cycle is not None:
            raise RuntimeError("end the current episode before beginning another")
        if not math.isclose(self.plant.dt, 0.001, rel_tol=0, abs_tol=1e-10):
            raise ValueError("embedded sessions require a 1 ms physics step")
        t = time.monotonic()
        state = self._prepare_initial(initial)
        self._origin = self._before = None
        self._activate(state, initial, MotorCycle)
        self._setup_s = time.monotonic() - t
        return state

    def _check_step(self, sim_time, before):
        self._check()
        if self._cycle is None:
            raise RuntimeError("begin_episode() before stepping")
        self.runtime._check_owner()
        if (self._before is None) != before:
            raise RuntimeError("expected alternating before_step and after_step calls")
        if not math.isfinite(sim_time):
            raise ValueError("non-finite host time")
        if self._origin is None:
            self._origin = sim_time
        expected = self._origin + (self._cycle.steps + int(not before)) * self.plant.dt
        if not math.isclose(sim_time, expected, rel_tol=0, abs_tol=1e-7):
            raise ValueError("host must advance exactly one physics step between callbacks")

    def before_step(self, *, sim_time_s):
        self._check_step(sim_time_s, True)
        cycle = self._cycle
        try:
            state = self.plant.read_state()
            now = time.monotonic()
            if now >= cycle.deadline:
                cycle.exchange(state)
                cycle.deadline = now + cycle.period
            self.plant.write_effort(cycle.effort(state))
            self._before = sim_time_s
        except Exception as exc:
            self.runtime._fault(exc)
            raise

    def after_step(self, *, sim_time_s):
        self._check_step(sim_time_s, False)
        self._cycle.steps += 1
        self._before = None
        try:
            return self.runtime._advance(self.plant.read_state(), self._cycle.steps, sim_time_s - self._origin)
        except Exception as exc:
            self.runtime._fault(exc)
            raise

    def end_episode(self):
        self._check()
        self._disconnect()

"""One host clock and one independent stock controller connection per row."""

from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import ExitStack
from dataclasses import dataclass
import math
import threading
import time

import numpy as np

from .client import ControllerFault, JointState
from .reset import validate_initial


def _detached(state):
    """A host may reuse its buffers as soon as this function returns."""
    return JointState(*(a.copy() for a in state.arrays()))


@dataclass
class _Row:
    lease: object
    worker: ThreadPoolExecutor
    generation: int = 0
    state: str = "idle"
    error: str | None = None
    pending: Future | None = None
    runtime: object = None
    bridge: object = None
    feedback: object = None
    started: float = 0.
    setup_s: float | None = None
    command_at: float = 0.
    sent_at: float = 0.
    steps: int = 0
    exchanges: int = 0

    def fail(self, exc):
        if self.state == "fault":
            return
        self.state = "fault"
        self.error = f"{type(exc).__name__}: {exc}"
        if self.runtime is not None:
            self.runtime._fault(exc)
        # The worker first retires any outstanding exchange. Never consume
        # that result or wait for its socket on the physics thread.
        self.pending = self.worker.submit(self.lease._disconnect)


class SharedWorld:
    """Coordinate one batched scene and N isolated embedded VM leases.

    The caller owns the simulation thread, scene restoration and the only
    world.step(). Supply an already entered VMPool with one slot per row.
    begin() and reset() schedule activation asynchronously. Keep inactive_ids
    stationary in the scene while other rows run. They receive zero effort
    until the handshake and actual stationary pose both pass verification.
    activation_parallelism limits simultaneous guest handshakes. It never
    queues a physics step or a ready controller's motor exchange.

    Each connection has at most one exchange in flight. A slow connection
    holds its last valid PD command only until timeout_s. Faults latch until
    reset(env_id). Context exit joins outstanding I/O after stepping ends.
    """

    def __init__(self, pool, adapter, *, timeout_s=.25, exchange_hz=300, exchange_timeout_s=None,
                 max_observation_age_s=None, clear_cache=None, activation_parallelism=None):
        if (not math.isfinite(timeout_s) or not 0 < timeout_s <= .25 or
                not math.isfinite(exchange_hz) or exchange_hz <= 0):
            raise ValueError("expected positive exchange rate and timeout in (0, 0.25]")
        if not math.isclose(adapter.dt, .001, rel_tol=0., abs_tol=1e-10):
            raise ValueError("a shared world requires a 1 ms timestep")
        self.env_ids = tuple(adapter.env_ids)
        if not self.env_ids or len(set(self.env_ids)) != len(self.env_ids):
            raise ValueError("expected distinct environment IDs")
        if activation_parallelism is not None and (
                type(activation_parallelism) is not int or activation_parallelism < 1):
            raise ValueError("activation_parallelism must be a positive integer")
        self._activation_slots = threading.BoundedSemaphore(activation_parallelism or len(self.env_ids))
        self.pool, self.adapter = pool, adapter
        self._timeout, self._period = timeout_s, 1. / exchange_hz
        self._exchange_timeout = timeout_s if exchange_timeout_s is None else exchange_timeout_s
        if not 0 < self._exchange_timeout <= timeout_s:
            raise ValueError("exchange timeout must be positive and within the command timeout")
        self._age, self._clear = max_observation_age_s, clear_cache
        self._rows = {}
        self._stack = self._owner = self._before = self._next = None

    def __enter__(self):
        if self._stack is not None:
            raise RuntimeError("shared world already entered")
        self._rows.clear()
        with ExitStack() as stack:
            for i in self.env_ids:
                lease = stack.enter_context(self.pool.attach(
                    self.adapter.for_env(i), timeout=0, max_observation_age_s=self._age))
                worker = stack.enter_context(ThreadPoolExecutor(1, thread_name_prefix=f"motor-{i}"))
                self._rows[i] = _Row(lease, worker)
            self._stack = stack.pop_all()
        self._owner = threading.get_ident()
        self._before = self._next = None
        return self

    def __exit__(self, *exc):
        self._check()
        stack, self._stack = self._stack, None
        with stack:
            closing = [row.worker.submit(row.lease._disconnect) for row in self._rows.values()]
            for future in closing:
                future.result()

    def _check(self):
        if self._stack is None or threading.get_ident() != self._owner:
            raise RuntimeError("shared world requires the active physics thread")

    @property
    def inactive_ids(self):
        return tuple(i for i, row in self._rows.items() if row.state != "ready")

    def status(self):
        now = time.monotonic()
        return {i: dict(state=r.state, error=r.error, generation=r.generation, steps=r.steps,
                        exchanges=r.exchanges, setup_s=r.setup_s,
                        episode_id=r.runtime.episode_id if r.runtime else None,
                        command_age_ms=(now - r.command_at) * 1000 if r.state == "ready" else None)
                for i, r in self._rows.items()}

    def runtime(self, env_id):
        row = self._rows[env_id]
        if self._stack is None or row.state != "ready":
            raise RuntimeError(f"environment {env_id} has no ready controller")
        return row.runtime

    def begin(self, *, initials=None):
        """Schedule one stationary activation per row without advancing time."""
        self._check()
        initials = {} if initials is None else initials
        if set(initials).difference(self.env_ids):
            raise ValueError("unknown initial environment")
        if any(row.state != "idle" for row in self._rows.values()):
            raise RuntimeError("world already started")
        for i, spec in initials.items():
            validate_initial(self._rows[i].lease.plant, spec)
        for i in self.env_ids:
            self.reset(i, initial=initials.get(i))

    def reset(self, env_id, *, initial=None):
        """Invalidate the old generation before staging one new row."""
        self._check()
        old = self._rows[env_id]
        if self._before is not None or old.state == "starting":
            raise RuntimeError("reset only between steps and after pending activation")
        validate_initial(old.lease.plant, initial)
        # The runtime becomes unusable immediately. Disconnect, drain and
        # reconnection are serialized behind the old socket's last exchange.
        if old.state == "ready":
            old.runtime._close()
        row = _Row(old.lease, old.worker, old.generation + 1, state="starting", started=time.monotonic())
        self._rows[env_id] = row
        try:
            if self._clear is not None:
                self._clear(env_id)
            state = row.lease._prepare_initial(initial)
            row.pending = row.worker.submit(self._activate, row.lease, state, initial)
        except Exception as exc:
            row.fail(exc)

    def _activate(self, lease, state, initial):
        with self._activation_slots:
            return lease._activate_shared(state, initial)

    def _effort(self, row, state):
        if isinstance(state, Exception):
            raise state
        if row.state == "starting":
            if not row.pending.done():
                return 0.
            row.runtime, row.bridge, row.feedback, row.command_at = row.pending.result()
            row.setup_s = row.command_at - row.started
            row.pending = None
            q, dq, _, _ = state.arrays()
            if (not np.allclose(q, row.runtime.snapshot().q, atol=1e-5, rtol=0)
                    or np.max(np.abs(dq)) > 1e-6):
                raise RuntimeError("row moved during stationary activation")
            row.state = "ready"
        row.runtime._check_owner()
        now = time.monotonic()
        if row.pending is not None:
            if now - row.sent_at > self._exchange_timeout:
                raise ControllerFault("motor exchange timeout")
            if row.pending.done():
                feedback = row.pending.result()
                if not 0 <= feedback.reply_ms <= 1000 * self._exchange_timeout:
                    raise ControllerFault("motor exchange timeout")
                row.runtime._exchange(feedback)
                if feedback.receive_count != row.feedback.receive_count:
                    # The snapshot was valid when submitted. A late reply
                    # cannot make an old sample fresh by arriving now.
                    row.command_at = row.sent_at
                row.feedback = feedback
                row.pending = None
                row.exchanges += 1
        if now - row.command_at > self._timeout:
            raise ControllerFault("stale motor command")
        if row.pending is None and now - row.sent_at >= self._period:
            row.sent_at = now
            row.pending = row.worker.submit(row.bridge.exchange, _detached(state))
        return row.feedback.command.effort(state.positions, state.velocities, row.lease.plant.limits)

    def _read(self, sim_time_s):
        read = getattr(self.adapter, "read_states_isolated", self.adapter.read_states)
        states = read(sim_time_s=sim_time_s)
        if len(states) != len(self.env_ids):
            raise RuntimeError("wrong number of feedback rows")
        return states

    def before_step(self, *, sim_time_s):
        """Take a batch snapshot, poll completed replies and stage one tensor."""
        self._check()
        if self._before is not None or any(row.state == "idle" for row in self._rows.values()):
            raise RuntimeError("begin world and alternate before_step and after_step")
        if (not math.isfinite(sim_time_s) or self._next is not None and
                not math.isclose(sim_time_s, self._next, rel_tol=0, abs_tol=1e-7)):
            raise ValueError("unexpected host time")
        efforts = np.zeros((len(self.env_ids), 16))
        for index, (row, state) in enumerate(zip(self._rows.values(), self._read(sim_time_s))):
            if row.state != "fault":
                try:
                    efforts[index] = self._effort(row, state)
                    if not np.isfinite(efforts[index]).all():
                        raise ControllerFault("invalid effort")
                except Exception as exc:
                    efforts[index] = 0.
                    row.fail(exc)
        self.adapter.write_efforts(efforts, sim_time_s=sim_time_s)
        self._before = sim_time_s

    def after_step(self, *, sim_time_s):
        """Advance only active runtimes and return their per-episode snapshots."""
        self._check()
        if self._before is None:
            raise RuntimeError("call before_step first")
        if not math.isclose(sim_time_s, self._before + self.adapter.dt, rel_tol=0, abs_tol=1e-7):
            raise ValueError("host must advance exactly one physics step")
        frames = {}
        for (i, row), state in zip(self._rows.items(), self._read(sim_time_s)):
            if row.state == "ready":
                try:
                    if isinstance(state, Exception):
                        raise state
                    row.steps += 1
                    frames[i] = row.runtime._advance(state, row.steps, row.steps * self.adapter.dt)
                except Exception as exc:
                    row.fail(exc)
        self._before, self._next = None, sim_time_s
        return frames

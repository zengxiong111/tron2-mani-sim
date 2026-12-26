"""Overlap stock controller startup with another rollout from a known stationary state."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import threading
import time

import numpy as np

from .client import JointState


class StandbyReset:
    """Two independent VM leases, only one of which ever writes to physics.

    For repeated rollouts of a fixed MuJoCoInitialState. start() activates the
    first lease normally. reset() ends the old generation, restores and verifies
    the real scene, then transfers the standby connection to the host. During
    preparation the second VM sees only a *copy* of stationary initial feedback.
    Measure this separately from the cost of starting a guest from scratch.
    """

    def __init__(self, pool, adapter, initial):
        self.pool, self.adapter, self.initial = pool, adapter, initial
        self._active = self._pending = self._stack = None
        self._release = threading.Event()

    def __enter__(self):
        if self._stack is not None:
            raise RuntimeError("standby pool already entered")
        with ExitStack() as stack:
            self._leases = [stack.enter_context(self.pool.attach(self.adapter, timeout=0)) for _ in range(2)]
            self._worker = stack.enter_context(ThreadPoolExecutor(1, thread_name_prefix="tron2-standby"))
            self._stack = stack.pop_all()
        self._owner = threading.get_ident()
        return self

    def __exit__(self, *exc):
        self._release.set()
        self._stack.close()
        self._active = self._pending = self._stack = None

    def _prepare(self, lease, state):
        started = time.monotonic()
        runtime, _, _, ready = lease._activate_shared(state, None)
        cycle = lease._cycle
        try:
            while not self._release.wait(cycle.period):
                cycle.exchange(state)
            # Refresh the final command even if the caller switched before boot.
            cycle.exchange(state)
            return ready - started
        except Exception as exc:
            runtime._fault(exc)
            raise

    def _prime(self):
        state = JointState(*(a.copy() for a in self.adapter.read_state().arrays()))
        self._release.clear()
        self._pending = self._worker.submit(self._prepare, self._leases[1], state)

    def _check(self):
        if self._stack is None or self._owner != threading.get_ident():
            raise RuntimeError("use on the activating physics thread")

    def start(self, *, clear=()):
        self._check()
        if self._active is not None:
            raise RuntimeError("standby already started")
        started = time.monotonic()
        lease = self._leases[0]
        errors = self.initial.activate(lease, clear=clear)
        self._active = lease
        self._prime()
        return lease, dict(reset_s=time.monotonic() - started, errors=errors, prepared=False)

    def reset(self, *, clear=()):
        self._check()
        if self._active is None:
            raise RuntimeError("call start before reset")
        started = time.monotonic()
        self._active.end_episode()
        self._active = None
        self._leases.reverse()
        lease = self._leases[0]
        errors = self.initial.restore(self.adapter.model, self.adapter.data, clear=clear)
        state = lease._prepare_initial(None)
        self._release.set()
        background_s = self._pending.result()
        cycle, rt = lease._cycle, lease.runtime
        try:
            frame = rt.snapshot()
            if (rt.health().loop_state != "ready" or frame.step_id or cycle.steps or
                    not np.allclose(frame.q, state.positions, atol=1e-6, rtol=0.) or
                    not np.allclose(cycle.feedback.command.positions[:14], frame.q[:14], atol=.002, rtol=0.)):
                raise RuntimeError("standby pose or motor reference mismatch")
            # Never re-use preparation timestamps or asynchronous feedback caches.
            rt._begin_handoff(state, lease.controller.get_ee_sample())
            lease._origin = lease._before = None
            cycle.deadline = time.monotonic()
            lease.initial_command = cycle.feedback.command
            lease._setup_s = cycle.deadline - started
        except BaseException:
            lease.end_episode()
            raise
        self._active = lease
        self._prime()
        return lease, dict(reset_s=time.monotonic() - started, errors=errors, prepared=True,
                           background_s=background_s)

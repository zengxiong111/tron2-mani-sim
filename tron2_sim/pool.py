"""Loopback-only QEMU workers. Each lease is driven by the caller's physics thread."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, suppress
import math
import os
from pathlib import Path
from queue import Queue, Empty
import signal
import socket
import subprocess
import tempfile
import threading
import time

import numpy as np

from .client import ControllerClient, MotorBridge
from .runner import SimulationLoop
from .reset import validate_initial
from .runtime import ControlRuntime, UnsupportedClockMode


def _ports():
    with socket.socket() as a, socket.socket() as b:
        a.bind(("127.0.0.1", 0))
        b.bind(("127.0.0.1", 0))
        return a.getsockname()[1], b.getsockname()[1]


class _VM:
    def __init__(self, runtime, reuse, timeout):
        self.runtime = runtime
        self.reuse = reuse
        self.timeout = timeout
        self.process = None
        self.host_cpu = None
        self.boots = 0
        self.boot_s = 0.
        self.min_remaining_s = 0.
        self.started = 0.
        self.lifetime = int(os.getenv("HIL_VM_TIMEOUT", "1800"))

    def _output(self):
        return os.pread(self.output.fileno(), 65536, 0).decode(errors="replace")

    def start(self):
        if self.process is not None:
            if self.process.poll() is None:
                if self.lifetime - (time.monotonic() - self.started) >= self.min_remaining_s:
                    return
                try:
                    self.stop()
                except OSError:
                    self.abort()
            else:
                self.abort()  # An idle guest may have reached HIL_VM_TIMEOUT.
        for attempt in range(3):
            self.started = time.monotonic()
            self.port, self.control_port = _ports()
            env = dict(os.environ, HIL_STATE_PORT=str(self.port), HIL_CONTROL_PORT=str(self.control_port),
                       HIL_POOL=str(int(self.reuse)), HIL_WATCH_OWNER="1")
            self.output = tempfile.TemporaryFile()
            try:
                launcher = ["bash", "run_vm.sh"]
                if self.host_cpu is not None:
                    launcher = ["taskset", "--cpu-list", str(self.host_cpu), *launcher]
                self.process = subprocess.Popen(
                    launcher, cwd=self.runtime, env=env, start_new_session=True,
                    stdin=subprocess.PIPE, stdout=self.output, stderr=subprocess.STDOUT,
                )
                deadline = time.monotonic() + self.timeout
                while self.process.poll() is None:
                    if "Ready. Start the simulation client" in self._output():
                        self.boot_s = time.monotonic() - self.started
                        self.boots += 1
                        return
                    if time.monotonic() >= deadline:
                        raise TimeoutError("VM boot timed out: " + self._output())
                    time.sleep(0.03)
                log = self._output()
                if attempt == 2 or "host forwarding" not in log.lower():
                    raise RuntimeError("VM boot failed: " + log)
                self.abort()  # Port claimed between selection and QEMU bind.
            except BaseException:
                self.abort()
                raise

    def abort(self):
        if self.process is not None and self.process.poll() is None:
            # Stop only our launcher and guest, including a pending boot.
            with suppress(ProcessLookupError):
                os.killpg(self.process.pid, signal.SIGTERM)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        if self.process is not None and self.process.stdin is not None:
            self.process.stdin.close()
        self.process = None
        if hasattr(self, "output"):
            self.output.close()

    def stop(self):
        if self.process is None:
            return
        try:
            if self.reuse and self.process.poll() is None:
                with socket.create_connection(("127.0.0.1", self.port), timeout=2) as sock:
                    sock.sendall(b"END1")
            if self.process.wait(timeout=self.timeout):
                raise RuntimeError("VM did not exit cleanly: " + self._output())
        finally:
            self.abort()


class _Lease:
    """Common activation and teardown. No physics stepping during the handshake."""

    def __init__(self, vm, plant, wait, age):
        self._vm = vm
        self.plant = plant
        self._age = age
        self._cycle = self.controller = self.runtime = None
        self._closed = False
        self._setup_s = 0.
        self._wait = wait
        self.initial = None
        self._owner = threading.get_ident()

    @property
    def setup_s(self):
        return self._setup_s

    @property
    def lease_wait_s(self):
        return self._wait

    @property
    def boot_s(self):
        return self._vm.boot_s

    @property
    def ports(self):
        return self._vm.port, self._vm.control_port

    def _check(self):
        if self._closed:
            raise RuntimeError("episode lease has ended")
        if self._owner != threading.get_ident():
            raise RuntimeError("only the activating physics thread can change the episode")

    def _disconnect(self):
        if self._cycle is None:
            return
        runtime = self.runtime
        fault = runtime._close() if runtime is not None else False
        self._cycle.bridge.close()
        self._cycle = self.controller = None
        if runtime is not None:
            # The motor disconnect tears down outstanding guest Move service calls.
            runtime._drain()
        self.runtime = None
        if fault:
            self._vm.abort()
        elif not self._vm.reuse:
            self._vm.stop()

    def _activate(self, state, initial, cycle_type):
        if initial is not None:
            initial.check_readback(state)
        vm = self._vm
        vm.start()
        try:
            bridge = MotorBridge(port=vm.port, pool_timeout=vm.timeout if vm.reuse else None)
            self._cycle = cycle_type(self.plant, bridge)
            self.controller = ControllerClient(port=vm.control_port, session=bridge.session)
            deadline = time.monotonic() + vm.timeout
            next_poll = 0
            while time.monotonic() < deadline:
                feedback = self._cycle.exchange(state)
                if (feedback.command is not None and feedback.receive_count > 15
                        and feedback.pose_count and time.monotonic() >= next_poll):
                    status = self.controller.status()
                    if status["ready"] and status["servo_ready"]:
                        self.initial_command = feedback.command
                        if not np.allclose(self.initial_command.positions[:14], state.positions[:14],
                                           rtol=0, atol=0.002):
                            raise RuntimeError("controller did not hold the reset pose")
                        self.initial = initial
                        self.runtime = self._cycle.runtime = ControlRuntime(
                            self.controller, state, feedback,
                            joint_limits=getattr(self.plant, "joint_limits", None),
                            velocity_limits=getattr(self.plant, "velocity_limits", None),
                            max_observation_age_s=self._age, initial_fk=self.controller.get_ee_sample(),
                        )
                        self._cycle.deadline = time.monotonic()
                        return state
                    next_poll = time.monotonic() + 0.05
                time.sleep(self._cycle.period)
            raise TimeoutError("episode failed to activate")
        except BaseException:
            if self._cycle is not None:
                self._cycle.bridge.close()
                self._cycle = self.controller = None
            vm.abort()
            raise


class Episode(_Lease):
    """Exclusive standalone lease. Refresh loop, controller and runtime after every reset."""

    @property
    def loop(self):
        return self._cycle

    def reset(self, *, initial=None):
        """Validate first, then discard in-flight work and activate at step zero."""
        self._check()
        validate_initial(self.plant, initial)
        t = time.monotonic()
        self._disconnect()
        if initial is None:
            self.plant.reset()
        else:
            self.plant.reset(initial=initial)
        state = self._activate(self.plant.state(), initial, SimulationLoop)
        self._setup_s = time.monotonic() - t
        return state

    def execute_trajectory(self, trajectory, **kwargs):
        """Blocking convenience for a caller that owns standalone physics."""
        self._check()
        handle = self.runtime.submit_trajectory(trajectory, **kwargs)
        while not handle.done():
            try:
                self.loop.tick()
            except Exception:
                if not handle.done():
                    raise
        return handle.result()

    def run_servo(self, *args, **kwargs):
        """Run a legacy two-point trajectory with the current controller."""
        self._check()
        if self.loop is None:
            raise RuntimeError("episode is inactive")
        rt = self.runtime
        with rt._lock:
            rt._idle()
            rt._legacy = True
        try:
            return self.loop.run_servo(self.controller, *args, **kwargs)
        finally:
            with rt._lock:
                rt._legacy = False


class VMPool:
    """Bounded pool of isolated Arm guests. One lease per independent plant.

    Enter before acquiring workers and finish all leases before exiting.
    reuse=False runs the original one-boot-per-episode launcher for comparison.
    On Linux, guest_cpu_ids can give each launcher and its QEMU threads a
    distinct logical CPU via taskset, without changing the host's affinity.
    """

    def __init__(self, size=1, *, runtime="runtime", reuse=True, timeout=45, min_remaining_s=0,
                 boot_parallelism=None, guest_cpu_ids=None):
        if type(size) is not int or size <= 0 or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("expected a positive pool size and timeout")
        if boot_parallelism is not None and (type(boot_parallelism) is not int or boot_parallelism <= 0):
            raise ValueError("boot_parallelism must be positive")
        self._boot_parallelism = min(size, boot_parallelism or size)
        self._workers = [_VM(Path(runtime).resolve(), reuse, timeout) for _ in range(size)]
        if guest_cpu_ids is not None:
            cpus = tuple(guest_cpu_ids)
            if (len(cpus) != size or any(type(cpu) is not int for cpu in cpus) or
                    len(set(cpus)) != size or not hasattr(os, "sched_getaffinity") or
                    not set(cpus).issubset(os.sched_getaffinity(0))):
                raise ValueError("expected a distinct available Linux CPU for each guest")
            for vm, cpu in zip(self._workers, cpus):
                vm.host_cpu = cpu
        if not math.isfinite(min_remaining_s) or not 0 <= min_remaining_s < self._workers[0].lifetime:
            raise ValueError("expected min_remaining_s below the configured VM lifetime")
        for vm in self._workers:
            vm.min_remaining_s = min_remaining_s
        self._available = Queue()
        self._open = False
        for vm in self._workers:
            self._available.put(vm)

    @property
    def boots(self):
        return sum(vm.boots for vm in self._workers)

    @property
    def restarts(self):
        return sum(max(0, vm.boots - 1) for vm in self._workers)

    def __enter__(self):
        if self._open:
            raise RuntimeError("pool already open")
        self._open = True
        try:
            if self._workers[0].reuse:
                with ThreadPoolExecutor(self._boot_parallelism) as executor:
                    list(executor.map(_VM.start, self._workers))
        except BaseException:
            self.close()
            raise
        return self

    @contextmanager
    def _lease(self, kind, plant, timeout, age, pause):
        if pause:
            raise UnsupportedClockMode("V2.8.7 needs real-time feedback. Keep stepping during inference.")
        if age is not None and (not math.isfinite(age) or age <= 0):
            raise ValueError("max_observation_age_s must be positive")
        if not self._open:
            raise RuntimeError("use VMPool as a context manager")
        t = time.monotonic()
        try:
            vm = self._available.get(timeout=timeout)
        except Empty as exc:
            raise TimeoutError("no free VM") from exc
        episode = kind(vm, plant, time.monotonic() - t, age)
        try:
            yield episode
        finally:
            episode._closed = True
            try:
                episode._disconnect()
            finally:
                self._available.put(vm)

    @contextmanager
    def acquire(self, plant, *, timeout=None, initial=None, max_observation_age_s=None, pause_physics=False):
        """Reset the caller-owned standalone plant and Arm together."""
        with self._lease(Episode, plant, timeout, max_observation_age_s, pause_physics) as env:
            env.reset(initial=initial)
            yield env

    def attach(self, adapter, *, timeout=None, max_observation_age_s=None, pause_physics=False):
        """Lease only. The host chooses when to begin an episode and advance its scene."""
        from .embedded import EmbeddedSession
        return self._lease(EmbeddedSession, adapter, timeout, max_observation_age_s, pause_physics)

    def close(self):
        if self._open:
            self._open = False
            with ThreadPoolExecutor(len(self._workers)) as executor:
                list(executor.map(_VM.stop, self._workers))

    def __exit__(self, *exc):
        self.close()

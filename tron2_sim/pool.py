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
import time

import numpy as np

from .client import ControllerClient, MotorBridge
from .runner import SimulationLoop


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
        self.boots = 0

    def _output(self):
        return os.pread(self.output.fileno(), 65536, 0).decode(errors="replace")

    def start(self):
        if self.process is not None:
            if self.process.poll() is None:
                return
            self.abort()  # An idle guest may have reached HIL_VM_TIMEOUT.
        for attempt in range(3):
            self.port, self.control_port = _ports()
            env = dict(os.environ, HIL_STATE_PORT=str(self.port), HIL_CONTROL_PORT=str(self.control_port),
                       HIL_POOL=str(int(self.reuse)))
            self.output = tempfile.TemporaryFile()
            try:
                self.process = subprocess.Popen(
                    ["bash", "run_vm.sh"], cwd=self.runtime, env=env, start_new_session=True,
                    stdout=self.output, stderr=subprocess.STDOUT,
                )
                deadline = time.monotonic() + self.timeout
                while self.process.poll() is None:
                    if "Ready. Start the simulation client" in self._output():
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
        self.process = None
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


class Episode:
    """Exclusive lease. Use the current loop and controller after every reset."""

    def __init__(self, vm, plant):
        self._vm = vm
        self.plant = plant
        self.loop = self.controller = None
        self._closed = False

    @property
    def ports(self):
        return self._vm.port, self._vm.control_port

    def _disconnect(self):
        if self.loop is not None:
            self.loop.bridge.close()
            self.loop = self.controller = None
            if not self._vm.reuse:
                self._vm.stop()

    def reset(self):
        """Discard any in-flight action and return a ready, time-zero joint state."""
        if self._closed:
            raise RuntimeError("episode lease has ended")
        self._disconnect()
        self.plant.reset()
        vm = self._vm
        vm.start()
        try:
            bridge = MotorBridge(port=vm.port, pool_timeout=vm.timeout if vm.reuse else None)
            self.loop = SimulationLoop(self.plant, bridge)
            self.controller = ControllerClient(port=vm.control_port, session=bridge.session)
            # Keep physics frozen during activation. No boot or negotiation time
            # should become catch-up steps in the episode.
            state = self.plant.state()
            deadline = time.monotonic() + vm.timeout
            next_poll = 0
            while time.monotonic() < deadline:
                feedback = bridge.exchange(state)
                if (feedback.command is not None and feedback.receive_count > 15
                        and feedback.pose_count and time.monotonic() >= next_poll):
                    status = self.controller.status()
                    if status["ready"] and status["servo_ready"]:
                        self.initial_command = feedback.command
                        if not np.allclose(self.initial_command.positions[:14], state.positions[:14],
                                           rtol=0, atol=0.002):
                            raise RuntimeError("controller did not hold the reset pose")
                        return state
                    next_poll = time.monotonic() + 0.05
                time.sleep(self.loop.period)
            raise TimeoutError("episode failed to activate")
        except BaseException:
            if self.loop is not None:
                self.loop.bridge.close()
                self.loop = self.controller = None
            vm.abort()
            raise

    def run_servo(self, *args, **kwargs):
        """Run a trajectory with this lease's current official controller."""
        if self.loop is None:
            raise RuntimeError("episode is inactive")
        return self.loop.run_servo(self.controller, *args, **kwargs)


class VMPool:
    """Bounded pool of isolated Arm guests. One lease per independent plant.

    Enter before acquiring workers and finish all leases before exiting.
    reuse=False runs the original one-boot-per-episode launcher for comparison.
    """

    def __init__(self, size=1, *, runtime="runtime", reuse=True, timeout=45):
        if type(size) is not int or size <= 0 or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("expected a positive pool size and timeout")
        self._workers = [_VM(Path(runtime).resolve(), reuse, timeout) for _ in range(size)]
        self._available = Queue()
        self._open = False
        for vm in self._workers:
            self._available.put(vm)

    @property
    def boots(self):
        return sum(vm.boots for vm in self._workers)

    def __enter__(self):
        if self._open:
            raise RuntimeError("pool already open")
        self._open = True
        try:
            if self._workers[0].reuse:
                with ThreadPoolExecutor(len(self._workers)) as executor:
                    list(executor.map(_VM.start, self._workers))
        except BaseException:
            self.close()
            raise
        return self

    @contextmanager
    def acquire(self, plant, *, timeout=None):
        """Check out a worker and reset the caller-owned plant and Arm together."""
        if not self._open:
            raise RuntimeError("use VMPool as a context manager")
        try:
            vm = self._available.get(timeout=timeout)
        except Empty as exc:
            raise TimeoutError("no free VM") from exc
        episode = Episode(vm, plant)
        try:
            episode.reset()
            yield episode
        finally:
            episode._closed = True
            try:
                episode._disconnect()
            finally:
                self._available.put(vm)

    def close(self):
        if self._open:
            self._open = False
            with ThreadPoolExecutor(len(self._workers)) as executor:
                list(executor.map(_VM.stop, self._workers))

    def __exit__(self, *exc):
        self.close()

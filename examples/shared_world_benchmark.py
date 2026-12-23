"""Exercise stock session orchestration with a CPU tensor scene and loopback I/O.

Run with python -m examples.shared_world_benchmark. The simulation and
controller doubles deliberately bypass Kit, QEMU and task-level perception.
Timings measure this host implementation only.
"""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from tron2_sim import MotorCommand, MotorFeedback, NAMES, ResetSpec, VMPool
from tron2_sim.adapters import IsaacLabAdapter
from tron2_sim.client import EESample
from tron2_sim.pool import _VM
from tron2_sim.shared_world import SharedWorld


class TensorScene:
    """A batched host with independent unit-inertia joints and two finger DOFs."""

    joint_names = (*NAMES[:7], "finger_l", *NAMES[7:14], "finger_r", *NAMES[14:])
    is_initialized = True

    def __init__(self, size):
        import torch

        self.num_instances = size
        self.steps = self.writes = 0
        self.owner = threading.get_ident()
        self.actuators = {"motors": SimpleNamespace(is_implicit_model=True, joint_names=NAMES)}
        self.data = d = SimpleNamespace(_sim_timestamp=0.)
        shape = size, len(self.joint_names)
        d.joint_pos = torch.zeros(shape)
        d.joint_vel = torch.zeros(shape)
        d.joint_acc = torch.zeros(shape)
        d.applied_torque = torch.zeros(shape)
        d.joint_effort_target = torch.zeros(shape)
        d.joint_effort_target[:, [7, 15]] = 4.
        d.joint_stiffness = torch.zeros(shape)
        d.joint_damping = torch.zeros(shape)
        d.joint_pos_limits = torch.tensor([-2., 2.]).expand(*shape, 2)
        d.joint_effort_limits = torch.full(shape, 20.)
        d.joint_vel_limits = torch.full(shape, 2.)
        self.adapter = IsaacLabAdapter(self, env_ids=range(size), joint_limits=np.tile([-2., 2.], (16, 1)),
                                       effort_limits=np.full(16, 18.), dt=.001)

    def write_joint_state_to_sim(self, q, dq, *, joint_ids, env_ids):
        if threading.get_ident() != self.owner:
            raise RuntimeError("off-thread simulator write")
        index = env_ids[:, None], joint_ids
        self.data.joint_pos[index] = q
        self.data.joint_vel[index] = dq
        self.data.joint_acc[index] = 0.

    def set_joint_effort_target(self, tau, *, joint_ids, env_ids):
        if threading.get_ident() != self.owner:
            raise RuntimeError("off-thread torque write")
        self.data.joint_effort_target[env_ids[:, None], joint_ids] = tau
        self.writes += 1

    def tick(self, world):
        d = self.data
        before = self.writes
        world.before_step(sim_time_s=d._sim_timestamp)
        self.adapter.verify_efforts()
        if self.writes != before + 1 or (d.joint_effort_target[:, [7, 15]] != 4.).any():
            raise RuntimeError("expected one batched arm write with independent grippers")
        d.applied_torque.copy_(d.joint_effort_target)
        d.joint_acc.copy_(d.applied_torque)
        d.joint_vel += d.joint_acc * .001
        if world.inactive_ids:
            d.joint_vel[list(world.inactive_ids)] = 0.
        d.joint_pos += d.joint_vel * .001
        self.steps += 1
        d._sim_timestamp = self.steps * .001
        return world.after_step(sim_time_s=d._sim_timestamp)


class LoopbackBridge:
    def __init__(self, port, generation, owner):
        self.session = f"loop-{port}-{generation}"
        self.owner = owner
        self.count = 15
        self.command = None
        self.gate = threading.Event()
        self.gate.set()
        self.blocked = threading.Event()
        self.silent = self.broken = self.closed = False

    def exchange(self, state):
        if threading.get_ident() == self.owner or self.closed:
            raise RuntimeError("unexpected motor I/O on physics owner or expired connection")
        if not self.gate.is_set():
            self.blocked.set()
            if not self.gate.wait(3.):
                raise TimeoutError("benchmark gate failed to release")
        if self.broken:
            raise BrokenPipeError("injected disconnect")
        if self.command is None:
            self.command = MotorCommand(1, state.positions.copy(), np.zeros(16), np.full(16, .1),
                                        np.full(16, 5.), np.ones(16))
        if not self.silent:
            self.count += 1
        return MotorFeedback(self.command, self.count, 1, (0.,) * 3, (0.,) * 3, .1)

    def close(self):
        self.closed = True


class LoopbackController:
    def __init__(self, **kwargs):
        pass

    def status(self):
        return {"ready": True, "servo_ready": True}

    def get_ee_sample(self):
        return EESample(1, time.monotonic_ns(), ((0., 0., 0., 1., 0., 0., 0.),) * 2)

    def move_j(self, *args, **kwargs):
        return {"success": 1}


@contextmanager
def loopback_pool(size):
    """Keep the real VMPool leases and ControlRuntime. Replace guest I/O only."""
    owner = threading.get_ident()
    bridges = [[] for _ in range(size)]

    def connect(*, port, **kwargs):
        bridge = LoopbackBridge(port, len(bridges[port]), owner)
        bridges[port].append(bridge)
        return bridge

    pool = VMPool(size)
    for i, vm in enumerate(pool._workers):
        vm.port = vm.control_port = i
    with (patch.object(_VM, "start", lambda vm: None), patch.object(_VM, "abort", lambda vm: None),
          patch.object(_VM, "stop", lambda vm: None), patch("tron2_sim.pool.MotorBridge", connect),
          patch("tron2_sim.pool.ControllerClient", LoopbackController), pool):
        yield pool, bridges


def run(size, steps=100):
    if size < 4 or steps < 1:
        raise ValueError("expected at least 4 rows and a positive measurement duration")
    host = TensorScene(size)
    events = []
    with (loopback_pool(size) as (pool, bridges),
          SharedWorld(pool, host.adapter, timeout_s=.08, exchange_timeout_s=.05) as world):
        start = time.monotonic()
        world.begin()

        def until(name, condition):
            deadline = time.monotonic() + 4.
            while not condition():
                if time.monotonic() > deadline:
                    raise TimeoutError(f"{name} timed out: {world.status()}")
                host.tick(world)
                time.sleep(.0005)
            events.append(dict(event=name, step=host.steps, wall_s=time.monotonic() - start, rows=world.status()))

        until("ready", lambda: not world.inactive_ids)
        healthy = world.runtime(size - 1)
        latency = []
        measured = time.monotonic()
        for _ in range(steps):
            t = time.monotonic()
            host.tick(world)
            latency.append(1000 * (time.monotonic() - t))
        wall_s = time.monotonic() - measured
        if world.inactive_ids:
            raise RuntimeError(f"unexpected faults: {world.status()}")
        world.reset(0, initial=ResetSpec([.2] * 14))
        until("single_reset", lambda: not world.inactive_ids)
        slow = bridges[1][-1]
        slow.gate.clear()
        try:
            until("blocked", slow.blocked.is_set)
            before = healthy.snapshot().step_id
            bridges[2][-1].broken = True
            until("isolated", lambda: world.inactive_ids == (1, 2))
            progress = healthy.snapshot().step_id - before
            if not progress or world.runtime(size - 1) is not healthy:
                raise RuntimeError("slow or faulty controller interrupted a healthy row")
        finally:
            slow.gate.set()
        for i in (1, 2):
            world.reset(i, initial=ResetSpec([0.] * 14))
        until("recovered", lambda: not world.inactive_ids)
        bridges[2][-1].silent = True
        until("stale_command", lambda: world.inactive_ids == (2,))
        world.reset(2, initial=ResetSpec([0.] * 14))
        until("all_rejoined", lambda: not world.inactive_ids)
        if healthy.snapshot().step_id != host.steps - events[0]["step"] + events[0]["rows"][size - 1]["steps"]:
            raise RuntimeError("healthy row missed physics steps")
        return dict(backend="CPU torch scene + loopback guest doubles", size=size, events=events,
                    healthy_steps_during_stall=progress, measured_steps=steps, wall_s=wall_s,
                    rtf=steps * .001 / wall_s, step_p50_ms=float(np.percentile(latency, 50)),
                    step_p95_ms=float(np.percentile(latency, 95)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", type=int, nargs="+", default=[4, 8, 16])
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--out", type=Path, default=Path("results/p1/shared-world"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for size in args.sizes:
        report = run(size, args.steps)
        (args.out / f"{size}.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        print(json.dumps({k: v for k, v in report.items() if k != "events"}))


if __name__ == "__main__":
    main()

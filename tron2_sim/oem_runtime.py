"""One local V2.8.7 Arm guest controlling the OEM MuJoCo scene.

The physics thread owns the VM lease and live MjData, including during inference.
Callers plan and render on private copies. Object poses and pad forces are for
the evaluator and must not be included in a policy's observations.
"""

import json
import os
import time
from concurrent.futures import Future, wait
from contextlib import nullcontext
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Event, Thread

import numpy as np

from .motion import finite_values
from .oem_dynamics import build_oem_scene
from .oem_gripper import DEFAULT_ROOT
from .path_validation import WristLimit
from .pool import VMPool
from .reset import ResetSpec, arm_limits
from .trajectory import JointTrajectory

# Deployment native_actions.PREPARE at Fast-RUA-TRON2 67b8b5f.
PREPARE = (
    0.026899,
    0.2612,
    -0.02709991,
    -1.5477003,
    0.265,
    0.0180999,
    -0.0614999,
    0.008999,
    -0.269,
    0.02069998,
    -1.5567001,
    -0.254,
    -0.02309972,
    0.06469989,
)
_RUNTIME = Path(__file__).resolve().parents[1] / "runtime"


def _hold_steps(previous, rise_m, forces):
    return (
        previous + 1
        if rise_m >= 0.060 and len(forces) == 2 and all(f > 0 for f in forces)
        else 0
    )


class OEMRuntime:
    """Blocking commands for one real-time, loopback-only simulation episode.

    Use as a context manager. The public model is read-only. snapshot(data)
    copies an exposure into a caller-owned MjData of the same model. The
    optional JSONL trace samples measured feedback every 40 physics steps.
    """

    def __init__(
        self,
        root=None,
        *,
        runtime=None,
        initial_q=PREPARE,
        trace_path=None,
        dam_xml=None,
        chassis_mass_kg=None,
        cabinet=None,
        mirror=False,
        prepare_model=None,
    ):
        import mujoco as mj

        self._mj = mj
        self._runtime = Path(
            runtime or os.environ.get("TRON2_RUNTIME", _RUNTIME)
        ).resolve()
        if mirror and dam_xml is None:
            raise ValueError("mirror requires DAM")
        self._task_arm = "right" if mirror else "left"
        self._adapter, self._hands = build_oem_scene(
            root or os.environ.get("TRON2_OEM_ROOT", DEFAULT_ROOT),
            dam_xml=dam_xml,
            chassis_mass_kg=chassis_mass_kg,
            cabinet=cabinet,
            mirror=mirror,
        )
        a = self._adapter
        self._drive = getattr(a, "drive", None)
        self.model, self._data = a.model, a.data
        a.joint_limits, a.velocity_limits = arm_limits(
            a.joint_limits, self._runtime / "build/model/xml/robot.xml"
        )
        self._initial = ResetSpec(arm_q=initial_q, head_q=a.fixed_head)
        a.set_initial_state(self._initial)
        mj.mj_forward(self.model, self._data)
        self._base = self._data.body("base_Link")
        self._block = self._data.body("red_block")
        self._initial_red = self._position()
        self._held = 0
        self._path = Path(trace_path) if trace_path is not None else None
        if self._path:
            self._path.parent.mkdir(parents=True, exist_ok=True)
        self.trace = []
        if prepare_model is not None:
            # Expensive GL context/mesh upload must finish before the guest watchdog starts.
            prepare_model(self.model)
        self._pool = VMPool(runtime=self._runtime)
        self._commands = SimpleQueue()
        self._stop = Event()
        self._ready = Future()
        self._error = None
        self._worker = Thread(target=self._run, name="tron2-oem-physics", daemon=True)
        self._worker.start()
        try:
            self._ready.result(timeout=100)
        except BaseException:
            self._shutdown()
            raise

    def _position(self):
        if self._drive:
            # World frame, independent of chassis and lift.
            return self._block.xpos.copy()
        return self._base.xmat.reshape(3, 3).T @ (self._block.xpos - self._base.xpos)

    def _sample(self, frame):
        left, right = self._hands.state("left"), self._hands.state("right")
        extra = {}
        if self._drive:
            arm = self._task_arm
            site = self._data.site
            extra = {
                "mobile": self._drive.sample(),
                "object_frame": "world",
                "task_arm": arm,
                "hand_world": {
                    "grasp_m": site(f"grasp30_{arm}").xpos.tolist(),
                    "tips_m": [
                        site(f"tip_{arm}_{side}").xpos.tolist()
                        for side in ("left", "right")
                    ],
                },
            }
        return {
            **extra,
            "episode_id": frame.episode_id,
            "step_id": frame.step_id,
            "sim_time_s": frame.sim_time_s,
            "command_seq": frame.command_seq,
            "q": list(frame.q),
            "dq": list(frame.dq),
            "effort": list(frame.effort),
            "reference_q": list(frame.reference_q),
            "red_block_wxyz": self._block.xquat.tolist(),
            "openings": [left["opening"], right["opening"]],
            "left": left,
            "right": right,
            "initial_red_block_m": self._initial_red.tolist(),
            "red_block_m": self._position().tolist(),
            "continuous_hold_s": self._held * self._adapter.dt,
        }

    def _tick(self):
        if self._stop.is_set():
            raise InterruptedError("OEM runtime closed")
        delay = self._deadline - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self._deadline = max(self._deadline + self._adapter.dt, time.monotonic())
        d, mj = self._data, self._mj
        try:
            if self._drive:
                self._drive.apply()
            self._hands.apply()
            self._session.before_step(sim_time_s=d.time)
            mj.mj_step(self.model, d)
            mj.mj_forward(self.model, d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise RuntimeError("unstable OEM physics")
            frame = self._session.after_step(sim_time_s=d.time)
        except ValueError as exc:
            raise RuntimeError("OEM physics step failed") from exc
        self._held = _hold_steps(
            self._held,
            self._position()[2] - self._initial_red[2],
            self._hands.pad_forces_n(self._task_arm),
        )
        if frame.step_id % 40 == 0:
            row = self._sample(frame)
            # Full pose for independent offline rendering, including passive linkage joints.
            row["qpos"] = self._data.qpos.tolist()
            self.trace.append(row)
            if self._file:
                self._file.write(json.dumps(row, allow_nan=False) + "\n")
        return frame

    def _run(self):
        pending = None
        try:
            output = self._path.open("x", buffering=1) if self._path else nullcontext()
            with (
                output as self._file,
                self._pool as pool,
                pool.attach(self._adapter) as session,
            ):
                self._session = session
                session.begin_episode(initial=self._initial)
                self._deadline = time.monotonic()
                for _ in range(400):
                    self._tick()
                self._ready.set_result(None)
                while not self._stop.is_set():
                    try:
                        pending, job = self._commands.get_nowait()
                    except Empty:
                        self._tick()
                        continue
                    try:
                        pending.set_result(job())
                    except ValueError as exc:
                        pending.set_exception(exc)
                    pending = None
                    self._tick()
        except BaseException as exc:  # noqa: BLE001 - forward worker failures to waiting callers
            if not (self._stop.is_set() and isinstance(exc, InterruptedError)):
                self._error = exc
            if not self._ready.done():
                self._ready.set_exception(exc)
            if pending is not None and not pending.done():
                pending.set_exception(exc)
        finally:
            self._stop.set()

    def _check(self):
        if self._error is not None:
            raise RuntimeError(
                f"OEM physics worker failed: {self._error}"
            ) from self._error
        if self._stop.is_set():
            raise RuntimeError("OEM runtime stopped")

    def _call(self, job):
        self._check()
        reply = Future()
        self._commands.put((reply, job))
        # The official action timeout is 60 s, plus up to 3 s to confirm a stop.
        # This separate watchdog covers an unresponsive worker, never a successful action.
        deadline = time.monotonic() + 70
        while not wait([reply], timeout=0.1).done:
            self._check()
            if time.monotonic() > deadline:
                self._shutdown()
                raise TimeoutError("OEM physics worker stopped responding")
        return reply.result()

    def snapshot(self, data=None):
        """Read synchronized measurements. Optionally populate a private rendering copy."""
        if data is not None and data.model is not self.model:
            raise ValueError("expected a private MjData for the runtime model")
        mj = self._mj
        fields = mj.mjtState.mjSTATE_INTEGRATION
        state = (
            np.empty(mj.mj_stateSize(self.model, fields)) if data is not None else None
        )

        def read():
            if state is not None:
                mj.mj_getState(self.model, self._data, state, fields)
            return self._sample(self._session.runtime.snapshot())

        row = self._call(read)
        if data is not None:
            mj.mj_setState(self.model, data, state, fields)
            mj.mj_forward(self.model, data)
        return row

    def _advance(self, ticks):
        for _ in range(ticks):
            frame = self._tick()
        return self._sample(frame)

    def drive(self, vx, vy, wz, lift, n):
        """Hold a chassis command for n 40 ms intervals, then brake for 0.8 s."""
        if self._drive is None:
            raise ValueError("DAM scene required")
        vx, vy, wz, lift = finite_values([vx, vy, wz, lift], 4, "drive")
        if (
            type(n) is not int
            or not 1 <= n <= 100
            or max(abs(vx), abs(vy), abs(wz)) > 0.3
        ):
            raise ValueError("invalid drive duration or velocity")

        def issue():
            controller = self._drive.controller
            controller.set_lift(lift)
            controller.set_velocity(vx, vy, wz)
            try:
                self._advance(40 * n)
            finally:
                controller.set_velocity(0, 0, 0)
            return self._advance(800)["mobile"]

        return self._call(issue)

    def wait(self, n):
        """Keep the last targets for n intervals of 40 ms of simulation time."""
        if type(n) is not int or not 1 <= n <= 200:
            raise ValueError("expected 1..200 whole steps")
        return self._call(lambda: self._advance(40 * n))

    def gripper(self, arm, opening, *, speed=50, force=50):
        """Command the independent grasper, keeping feedback active for 12 ticks."""

        def issue():
            self._hands.command(arm, opening, speed=speed, force=force)
            return self._advance(480)

        return self._call(issue)

    def move(self, trajectory, *, grip=None):
        """Stream a dual-arm JointTrajectory. The caller owns collision preflight."""
        if not isinstance(trajectory, JointTrajectory) or trajectory.target_group != 2:
            raise ValueError("expected a dual-arm JointTrajectory")
        WristLimit().validate_path(trajectory)
        if grip is not None:
            arm, value = grip
            (opening,) = finite_values([value], 1, "opening")
            if arm not in ("left", "right") or not 0 <= opening <= 1:
                raise ValueError("expected grip=(arm, opening) with opening in [0, 1]")

        def issue():
            rt = self._session.runtime
            action = rt.submit_trajectory(trajectory, observed=rt.snapshot())
            if grip is not None:
                self._hands.command(arm, opening)
            while not action.done():
                self._tick()
            result = action.result()
            if not result.reached:
                raise RuntimeError(f"ServoJ {result.status}: {result.reason}")
            return dict(self._sample(rt.snapshot()), motion=result.to_dict())

        return self._call(issue)

    def _shutdown(self):
        self._stop.set()
        self._worker.join(timeout=55)
        if self._worker.is_alive():
            # Only this runtime's own loopback guest. The normal path always
            # leaves teardown to the lease and pool on the physics thread.
            for guest in self._pool._workers:
                guest.abort()
            self._worker.join(timeout=5)
            raise TimeoutError(
                "OEM physics worker exceeded shutdown timeout, guest aborted"
            ) from self._error

    def close(self):
        self._shutdown()
        if self._error is not None:
            self._check()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        if exc_type is None:
            self.close()
        else:
            self._shutdown()

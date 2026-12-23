"""Single-slot arm scheduler. Only the host ever reads or steps the simulator."""

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import asdict, dataclass, field
from itertools import count
import math
import os
import threading
import time

import numpy as np

from .client import ControlRejected, ControllerFault
from .motion import arm_indices, cartesian_waypoint, joint_waypoint
from .results import CompletionDetector, CompletionPolicy, FeedbackSnapshot, MotionResult
from .runner import next_slot
from .trajectory import JointTrajectory


class UnsupportedClockMode(ValueError):
    """The stock guest cannot freeze its own clock while a model is thinking."""


@dataclass(frozen=True)
class HealthSnapshot:
    episode_id: int
    loop_state: str
    last_exchange_age_ms: float
    command_age_ms: float
    fk_age_ms: float | None
    reply_ms: float
    sim_time_s: float
    active_action_id: str | None
    last_error: str | None
    exchange_hz: float
    rtf: float

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class CancelRequest:
    action_id: str
    status: str


class MotionHandle:
    """The caller may time out without altering the action's execution budget."""

    def __init__(self, action_id, owner):
        self.action_id = action_id
        self._owner = owner
        self._future = Future()

    def done(self):
        return self._future.done()

    def result(self, timeout=None):
        if not self.done() and threading.get_ident() == self._owner:
            raise RuntimeError("the physics thread must keep stepping until handle.done()")
        return self._future.result(timeout)


@dataclass
class _Action:
    handle: MotionHandle
    op: str
    group: int
    target: tuple
    duration: float
    policy: CompletionPolicy
    start: FeedbackSnapshot
    observed: FeedbackSnapshot | None
    path: JointTrajectory | None = None
    clock: str = "sim"
    rate: float = 40.
    hold: float = 0.5
    tolerance: float = 0.02
    max_step: float = 0.15
    checked: bool = False
    wall: float = field(default_factory=time.monotonic)
    stop: threading.Event = field(default_factory=threading.Event)
    future: Future | None = None
    accepted: bool | None = None
    detector: CompletionDetector | None = None
    cancel_at: float | None = None
    holding: bool = False
    stamps: list = field(default_factory=list)
    missed: int = 0
    peak: float = 0.
    blocked: str | None = None
    timed_out: str | None = None
    retreat_from: str | None = None
    stop_confirmed: bool = False

    @property
    def axes(self):
        indices = arm_indices(self.group)
        return slice(indices.start, indices.stop)


_episodes = count(1)


class ControlRuntime:
    """Thread-safe agent API backed by a host-driven physics loop.

    Submit on any thread, then continue calling tick() or the embedded callbacks
    on the activating thread. No request can outlive this controller generation.
    """

    def __init__(self, controller, state, feedback, *, joint_limits, velocity_limits=None,
                 max_observation_age_s=None, initial_fk=None, stop_timeout_s=3.):
        if not math.isfinite(stop_timeout_s) or stop_timeout_s <= 0:
            raise ValueError("invalid stop timeout")
        self._stop_timeout = stop_timeout_s
        self._recovery = None
        self._owner = threading.get_ident()
        self._lock = threading.RLock()
        self._client = controller
        self._limits = joint_limits
        self._speeds = velocity_limits
        self._max_age = max_observation_age_s
        self.episode_id = (os.getpid() << 32) | next(_episodes)
        self._ids = count(1)
        self._action = None
        self._error = None
        self._state = "ready"
        self._legacy = False
        self._fk = initial_fk
        self._fk_pending = None
        self._fk_next = 0.
        self._feedback = feedback
        self._origin = self._rx_ns = self._cmd_ns = time.monotonic_ns()
        self._exchanges = 0
        self._frame = self._sample(state, 0, 0.)
        self._io = ThreadPoolExecutor(2, thread_name_prefix=f"tron2-{self.episode_id}")

    def _sample(self, state, step, sim_time):
        q, dq, _, tau = state.arrays()
        now = time.monotonic_ns()
        fk, fb = self._fk, self._feedback
        return FeedbackSnapshot(
            self.episode_id, step, float(sim_time), now, tuple(q.tolist()), tuple(dq.tolist()),
            tuple(tau.tolist()), step, None if fk is None else fk.poses[0] + fk.poses[1],
            0 if fk is None else fk.count, None if fk is None else (now - fk.host_rx_ns) / 1e6,
            fb.receive_count, tuple(fb.command.positions),
        )

    def _begin_handoff(self, state, fk):
        """Rebase an idle, never-stepped standby lease at the physics handoff."""
        with self._lock:
            self._check_owner()
            self._idle()
            if self._frame.step_id or self._fk_pending is not None or self.health().command_age_ms > 250:
                raise ControllerFault("invalid or stale standby session")
            self._fk = fk
            self._frame = self._sample(state, 0, 0.)
            self._origin, self._exchanges = time.monotonic_ns(), 0

    def snapshot(self):
        with self._lock:
            return self._frame

    def health(self):
        with self._lock:
            now = time.monotonic_ns()
            elapsed = max(1, now - self._origin) / 1e9
            return HealthSnapshot(
                self.episode_id, self._state, (now - self._rx_ns) / 1e6, (now - self._cmd_ns) / 1e6,
                None if self._fk is None else (now - self._fk.host_rx_ns) / 1e6,
                float(self._feedback.reply_ms), self._frame.sim_time_s,
                self._action.handle.action_id if self._action else None, self._error,
                self._exchanges / elapsed, self._frame.sim_time_s / elapsed,
            )

    def _check_owner(self):
        if threading.get_ident() != self._owner:
            raise RuntimeError("only the activating physics thread may drive this session")
        if self._state in ("controller_fault", "closed"):
            raise ControllerFault(self._error or self._state)

    def _exchange(self, feedback):
        with self._lock:
            now = time.monotonic_ns()
            if feedback.receive_count != self._feedback.receive_count:
                self._cmd_ns = now
            if feedback.command is None or not np.isfinite(feedback.command.positions).all():
                raise ControllerFault("invalid controller command")
            if now - self._cmd_ns > 250_000_000 or feedback.reply_ms > 250:
                raise ControllerFault("stale controller stream")
            self._rx_ns = now
            self._feedback = feedback
            self._exchanges += 1

    def _idle(self, retreat_from=None, observed=None, group=None):
        if retreat_from is not None:
            if (self._state != "retreat_required" or self._recovery is None
                    or retreat_from != self._recovery[0] or group != self._recovery[2]):
                raise RuntimeError("no matching confirmed stop")
            if (observed is None or observed.step_id <= self._recovery[1]
                    or not 0 <= (time.monotonic_ns() - observed.host_rx_ns) / 1e9 <= .25):
                raise RuntimeError("fresh observation required after stop")
            if self._action:
                raise RuntimeError("BUSY")
            return
        if self._state != "ready":
            raise RuntimeError(self._state)
        if self._action or self._legacy:
            raise RuntimeError("BUSY")

    def hold(self):
        """Continue feedback at the last target. Does not interrupt an active Move."""
        with self._lock:
            self._idle()

    def inference_failed(self, error):
        with self._lock:
            if self._state == "ready":
                self._state, self._error = "inference_failed", str(error)
                if self._action and self._action.future is None:
                    self._finish("rejected", "inference_failed")

    def resume(self):
        with self._lock:
            if self._state != "inference_failed":
                raise RuntimeError("no inference error to clear")
            self._state, self._error = "ready", None

    def _observation(self, observed):
        if observed is None:
            if self._max_age is not None:
                raise RuntimeError("OBSERVATION_REQUIRED")
            return
        if (observed.episode_id != self.episode_id or observed.step_id > self._frame.step_id or
                (self._max_age is not None and
                 not 0 <= (time.monotonic_ns() - observed.host_rx_ns) / 1e9 <= self._max_age)):
            raise RuntimeError("STALE_OBSERVATION")

    def _submit(self, op, target, group, duration, policy, observed, **options):
        with self._lock:
            self._idle(options.get("retreat_from"), observed, group)
            self._observation(observed)
            if policy is None:
                policy = CompletionPolicy()
            if not isinstance(policy, CompletionPolicy):
                raise TypeError("policy must be a CompletionPolicy")
            handle = MotionHandle(f"{self.episode_id}:{next(self._ids)}", self._owner)
            self._action = _Action(handle, op, group, tuple(target), duration, policy,
                                   self._frame, observed, **options)
            return handle

    def submit_move_j(self, positions, *, duration, target_group=2, policy=None, observed=None):
        wp = joint_waypoint(positions, duration, target_group, self._limits)
        return self._submit("move_j", wp["joint_positions"], target_group, duration, policy, observed)

    def submit_move_l(self, poses, *, duration, target_group=2, policy=None, observed=None):
        wp = cartesian_waypoint(poses, target_group, duration)
        return self._submit("move_l", wp["poses"], target_group, duration, policy, observed)

    def submit_move_p(self, poses, *, duration, target_group=2, policy=None, observed=None):
        wp = cartesian_waypoint(poses, target_group, duration)
        return self._submit("move_p", wp["poses"], target_group, duration, policy, observed)

    def submit_trajectory(self, trajectory, *, clock="sim", rate_hz=40, hold_s=0.5, policy=None,
                          observed=None, path_validator=None, require_path_validator=False,
                          start_tolerance_rad=0.02, max_step_rad=0.15, retreat_from=None,
                          acceleration_limits=None, jerk_limits=None):
        if not isinstance(trajectory, JointTrajectory):
            raise TypeError("expected a JointTrajectory")
        if (clock not in ("sim", "wall") or not all(map(math.isfinite, (rate_hz, hold_s, max_step_rad)))
                or rate_hz <= 0 or hold_s < 0 or max_step_rad <= 0):
            raise ValueError("invalid trajectory clock, publication rate, hold or step limit")
        with self._lock:
            self._idle(retreat_from, observed, trajectory.target_group)
            self._observation(observed)
            frame = self._frame
        if np.min(np.diff(trajectory.timestamps)) * rate_hz < 1 - 1e-9:
            raise ValueError("RETIME_REQUIRED: waypoint spacing below publication period")
        # A host validator may be expensive. Never run it with the physics lock held.
        # A path can satisfy the model velocity bound while exceeding the
        # configured publication step. Check both before the first frame.
        speeds = np.full(16, rate_hz * max_step_rad)
        if self._speeds is not None:
            speeds = np.minimum(np.asarray(self._speeds), rate_hz * max_step_rad)
        trajectory.validate(self._limits, start_q=frame.q, start_tolerance_rad=start_tolerance_rad,
                            acceleration_limits=acceleration_limits, jerk_limits=jerk_limits,
                            velocity_limits=speeds, path_validator=path_validator,
                            require_path_validator=require_path_validator or retreat_from is not None)
        return self._submit("servo_j", trajectory.positions[-1], trajectory.target_group,
                            trajectory.duration, policy, observed, path=trajectory, clock=clock,
                            rate=rate_hz, hold=hold_s, tolerance=start_tolerance_rad,
                            max_step=max_step_rad, checked=path_validator is not None, retreat_from=retreat_from)

    def cancel(self, action_id):
        with self._lock:
            a = self._action
            if not a or a.handle.action_id != action_id:
                return CancelRequest(action_id, "NOT_ACTIVE")
            if a.path is None:
                return CancelRequest(action_id, "UNSUPPORTED")
            if a.cancel_at is None:
                a.cancel_at = time.monotonic()
            return CancelRequest(action_id, "REQUESTED")

    def report_blocked(self, action_id, reason):
        """The host has independent evidence of contact obstructing the action."""
        with self._lock:
            if self._action is None or self._action.handle.action_id != action_id:
                raise RuntimeError("NOT_ACTIVE")
            self._action.blocked = str(reason) or "host_reported_contact"
            self.cancel(action_id)

    def _publish(self, a):
        with self._client.servo_stream() as stream:
            start = time.monotonic()
            sim0 = self.snapshot().sim_time_s
            previous = last_q = final_at = None
            slot = 0
            while not a.stop.is_set():
                with self._lock:
                    if a.stop.is_set():
                        return
                    frame = self._frame
                    now = time.monotonic()
                    progress = frame.sim_time_s - sim0 if a.clock == "sim" else now - start
                    if a.cancel_at is not None and not a.holding:
                        a.holding = True
                        a.detector = None
                        a.target = frame.q[a.axes]
                        final_at = None
                    if a.holding:
                        q = a.target
                    else:
                        t = min(a.duration, progress) if previous is not None else 0.
                        if previous is not None:
                            knots = a.path.timestamps
                            left = knots.searchsorted(previous, "right")
                            right = knots.searchsorted(t, "left")
                            if right > left and (right - left > 1 or
                                    min(t - knots[left], knots[left] - previous) > 1. / a.rate):
                                raise ValueError("RETIME_REQUIRED: missed waypoints")
                        q = a.path.sample(t)
                        if last_q is not None and np.max(np.abs(q - last_q)) > a.max_step:
                            raise ValueError("RETIME_REQUIRED: excessive frame step")
                        previous, last_q = t, q
                    final = a.holding or previous >= a.duration
                if not stream.servo_j(q, target_group=a.group):
                    raise ControllerFault("ServoJ publication failed")
                with self._lock:
                    a.stamps.append(now)
                    a.peak = max(a.peak, float(np.max(np.abs(np.subtract(q, frame.q[a.axes])))))
                    if final and final_at is None:
                        final_at = (self._frame.sim_time_s - sim0 if a.clock == "sim"
                                    else time.monotonic() - start)
                        # A hold must settle against a new motor reference as well
                        # as measured q/dq. A jammed joint alone can look stationary.
                        a.detector = CompletionDetector("move_j" if a.holding else a.op,
                                                        a.group, a.target, self._frame, a.policy)
                    if final and progress >= final_at + a.hold:
                        return
                    slot, skipped = next_slot(start, time.monotonic(), a.rate, slot)
                    a.missed += skipped
                a.stop.wait(max(0., start + slot / a.rate - time.monotonic()))

    def _start(self, a):
        try:
            if a.retreat_from and (time.monotonic_ns() - a.observed.host_rx_ns) > 250_000_000:
                raise RuntimeError("STALE_OBSERVATION")
            self._observation(a.observed)
        except RuntimeError as exc:
            self._finish("rejected", str(exc))
            return
        if a.path is None:
            a.future = self._io.submit(getattr(self._client, a.op), a.target,
                                       duration=a.duration, target_group=a.group)
        elif np.max(np.abs(a.path.positions[0] - self._frame.q[a.axes])) > a.tolerance:
            self._finish("rejected", "START_MISMATCH")
        else:
            a.future = self._io.submit(self._publish, a)

    def _evaluate(self, a):
        frame = self._frame
        if a.future is not None and a.future.done():
            try:
                response = a.future.result()
            except (ControlRejected, ValueError) as exc:
                if a.path is None:
                    a.accepted = False
                if a.stamps:
                    self._state = "reset_required"
                return self._finish("rejected", str(exc))
            if a.path is None and a.accepted is None:
                a.accepted = response.get("success") == 1
                if not a.accepted:
                    return self._finish("rejected", str(response))
                a.detector = CompletionDetector(a.op, a.group, a.target, frame, a.policy)
            elif a.path is not None and a.cancel_at is not None and not a.holding:
                a.future = self._io.submit(self._publish, a)
        wall = time.monotonic() - a.wall >= a.policy.wall_timeout_s
        if not a.timed_out and (wall or frame.sim_time_s - a.start.sim_time_s >= a.policy.sim_timeout_s):
            a.timed_out = "wall_timeout" if wall else "sim_timeout"
            if np.max(np.abs(np.subtract(frame.q[a.axes], a.start.q[a.axes]))) < 1e-5:
                a.timed_out += ": no_progress"
        if a.blocked or a.timed_out:
            if a.path is None or a.future is None:
                # No stop acknowledgement is available for native Moves.
                self._state = "reset_required"
                return self._finish("blocked" if a.blocked else "timeout", a.blocked or a.timed_out)
            self.cancel(a.handle.action_id)
        if a.cancel_at is not None and time.monotonic() - a.cancel_at >= self._stop_timeout:
            self._state = "reset_required"
            return self._finish("blocked" if a.blocked else "timeout",
                                (a.blocked or a.timed_out or "cancel") + ": stop_unconfirmed")
        if a.future is None:
            return self._start(a)
        if a.cancel_at is not None and (not a.holding or not a.detector
                or frame.command_seq <= a.detector.initial.command_seq):
            return
        if a.detector and a.detector.update(frame) and a.future.done():
            if a.cancel_at is None:
                self._finish("reached", "settled")
            elif a.holding:
                a.stop_confirmed = True
                if a.blocked or a.timed_out:
                    self._state = "retreat_required"
                    self._recovery = (a.handle.action_id, frame.step_id, a.group)
                    self._finish("blocked" if a.blocked else "timeout", a.blocked or a.timed_out)
                else:
                    self._finish("cancelled", "hold_confirmed")

    def _advance(self, state, step, sim_time):
        with self._lock:
            if self._fk_pending is not None and self._fk_pending.done():
                fk = self._fk_pending.result()
                if self._fk is None or self._fk.count != fk.count:
                    self._fk = fk
                self._fk_pending = None
            self._frame = self._sample(state, step, sim_time)
            a = self._action
            now = time.monotonic()
            if self._fk_pending is None and now >= self._fk_next:
                self._fk_pending = self._io.submit(self._client.get_ee_sample)
                self._fk_next = now + (0.03 if a and a.op in ("move_l", "move_p") else 0.15)
            if a is not None:
                self._evaluate(a)
            return self._frame

    def _finish(self, status, reason):
        a, frame = self._action, self._frame
        if a is None:
            return
        a.stop.set()
        diagnostics = {"observed_step": a.observed.step_id if a.observed is not None else None,
                       "fk_age_ms": frame.fk_age_ms, "fk_seq": frame.fk_seq,
                       "joint_seq": frame.joint_seq, "command_seq": frame.command_seq}
        if a.path is not None:
            intervals = np.diff(a.stamps) * 1000
            p95, p99 = np.percentile(intervals, [95, 99]) if len(intervals) else (None, None)
            diagnostics.update(
                clock=a.clock, missed_slots=a.missed, max_tracking_error_rad=a.peak,
                interval_p95_ms=p95, interval_p99_ms=p99,
                publish_hz=1000 / float(intervals.mean()) if len(intervals) else None,
                unchecked=[] if a.checked else ["coupled_wrist_limits", "collisions"],
                velocity_limits_checked=self._speeds is not None,
                cancel_to_stable_s=time.monotonic() - a.cancel_at if a.stop_confirmed else None,
                stop_confirmed=a.stop_confirmed, retreat_from=a.retreat_from,
            )
            if a.retreat_from is not None:
                if status == "reached":
                    self._state, self._recovery = "ready", None
                elif self._state == "retreat_required" and (a.stamps or status != "rejected"):
                    self._state = "reset_required"
                    self._recovery = None
        result = MotionResult(
            self.episode_id, a.handle.action_id, a.op, a.group, status,
            accepted=a.accepted, published_frames=len(a.stamps), reached=status == "reached",
            actual_q=frame.q, actual_pose=frame.ee_pose, elapsed_sim_s=frame.sim_time_s - a.start.sim_time_s,
            elapsed_wall_s=time.monotonic() - a.wall, steps=frame.step_id - a.start.step_id,
            reason=reason, diagnostics=diagnostics, **(a.detector.errors if a.detector else {}),
        )
        self._action = None
        a.handle._future.set_result(result)

    def _fault(self, exc):
        with self._lock:
            self._state = "controller_fault"
            self._error = f"{type(exc).__name__}: {exc}"
            self._finish(self._state, self._error)

    def _close(self):
        with self._lock:
            fault = self._state == "controller_fault"
            self._state = "closed"
            self._finish("reset", "episode_ended")
            return fault

    def _drain(self):
        """After motor disconnect, join all outstanding communication work."""
        self._io.shutdown(wait=True, cancel_futures=True)

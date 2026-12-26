"""Check a selective DACH reset in one headless Isaac Lab world.

Run `python -m examples.verify_isaac_lab_shared --num-envs 4 --out results/lab4`.
The default applies small deterministic test efforts. Add --stock to run one
isolated V2.8.7 QEMU controller per row and check generation isolation as well.
With --stock --inject-timeout, delay one motor exchange and recover just that row.
There are no task objects, cameras, rewards or learning in this benchmark.
"""

import argparse
import json
import os
import tempfile
import threading
import time
from contextlib import ExitStack
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path

import numpy as np

from tron2_sim import IsaacLabAdapter, ResetSpec, VMPool
from tron2_sim.backends import MODEL_XML
from tron2_sim.backends.lab_model import prepare_model
from tron2_sim.backends.lab_shared import LabRows, check_bases, make_scene, verify_reset
from tron2_sim.shared_world import SharedWorld


def _spec(i, second=False):
    q = np.zeros(14)
    q[[3, 10]] = [-0.10 - 0.002 * i, -0.08 - 0.001 * i]
    if second:
        q[[3, 10]] -= [0.045, 0.03]
    return ResetSpec(arm_q=q)


def _check_episodes(before, after, selected, elapsed_steps):
    if before.keys() != after.keys() or selected not in before or elapsed_steps <= 0:
        raise RuntimeError("invalid episode comparison")
    ids = [row["episode_id"] for row in after.values()]
    if len(set(ids)) != len(before) or None in ids:
        raise RuntimeError("expected distinct active episodes")
    for i, prev in before.items():
        row = after[i]
        if (
            row["state"] != "ready"
            or not row["exchanges"]
            or prev["state"] != "ready"
            or not prev["exchanges"]
        ):
            raise RuntimeError(f"inactive controller {i}")
        if not all(0 <= sample["command_age_ms"] <= 250 for sample in (prev, row)):
            raise RuntimeError(f"stale command at phase boundary in row {i}")
        if i == selected:
            if (
                row["episode_id"] == prev["episode_id"]
                or row["generation"] != prev["generation"] + 1
            ):
                raise RuntimeError("selected controller did not restart")
        elif (
            row["episode_id"] != prev["episode_id"]
            or row["generation"] != prev["generation"]
            or row["exchanges"] <= prev["exchanges"]
            or row["steps"] != prev["steps"] + elapsed_steps
        ):
            raise RuntimeError(f"peer controller {i} was interrupted")


def _run(sim, scene, rows, args, log, world):
    import torch

    adapter = rows.adapter
    ids = adapter.env_ids
    robot = rows.robot
    initials = {i: _spec(i) for i in ids}
    fingers = np.array([[0.004 + i * 0.0002, -0.004 - i * 0.0002] for i in ids])
    efforts = np.zeros((len(ids), 16))
    efforts[:, 3] = np.linspace(0.1, 0.3, len(ids))
    efforts[:, 10] = -0.2
    start = int(sim.current_time_step_index)
    flushes = 0
    peak = np.zeros(len(ids))
    if world is None:
        for i in ids:
            rows.reset(i, initials[i])
    else:
        world.begin(initials=initials)

    def advance(count, *, stall=None):
        nonlocal flushes
        # Account for sequential waves of initial handshakes. Neither the
        # per-guest handshake nor the 250 ms command deadline is extended.
        cap = getattr(args, "activation_parallelism", None) or len(ids)
        waves = (len(ids) + cap - 1) // cap if not flushes else 1
        limit = time.monotonic() + (90 * waves if stall is None else 3)
        while count > 0 or (world and world.inactive_ids):
            if time.monotonic() > limit:
                raise TimeoutError("physics or controller activation timed out")
            k = start + flushes
            if sim.current_time_step_index != k:
                raise RuntimeError("physics advanced outside the shared loop")
            if world is None:
                adapter.read_states(sim_time_s=k * adapter.dt)
                adapter.write_efforts(efforts, sim_time_s=k * adapter.dt)
            else:
                world.before_step(sim_time_s=k * adapter.dt)
            rows.target_fingers(fingers)
            scene.write_data_to_sim()
            flushes += 1
            adapter.verify_efforts()
            data = robot.data
            arm_ids = adapter.indices.tolist()
            applied = data.applied_torque[:, arm_ids]
            if not torch.equal(applied, data.joint_effort_target[:, arm_ids]):
                raise RuntimeError("applied effort differs from staged torque")
            if not torch.equal(
                data.joint_pos_target[:, rows.fingers], applied.new_tensor(fingers)
            ):
                raise RuntimeError("finger command overwritten")
            np.maximum(peak, applied.abs().amax(dim=1).cpu().numpy(), out=peak)
            sim.step(render=False)
            scene.update(adapter.dt)
            if sim.current_time_step_index != k + 1:
                raise RuntimeError("expected one shared physical step")
            if world:
                # Re-stage only inactive joints while the isolated handshake
                # runs. Never issue a global reset or pause the other rows.
                for i in world.inactive_ids:
                    adapter.for_env(i).set_initial_state(initials[i])
                world.after_step(sim_time_s=(k + 1) * adapter.dt)
                status = world.status()
                failed = {
                    i: r["error"] for i, r in status.items() if r["state"] == "fault"
                }
                if (
                    failed
                    and getattr(args, "retry_handshake", False)
                    and "before_reset" not in log
                    and all(_can_retry(status[i]) for i in failed)
                ):
                    log.setdefault("handshake_retries", []).append(
                        {"host_step": k + 1, "failed_ids": list(failed), "rows": status}
                    )
                    for i in failed:
                        world.reset(i, initial=initials[i])
                    continue
                if stall is not None and set(failed) == {stall}:
                    error = failed[stall]
                    if (
                        "motor exchange timeout" in error
                        or "stale motor command" in error
                    ):
                        return
                if failed:
                    log["fault_at_step"] = k + 1
                    log["unexpected_fault"] = status
                    raise RuntimeError(f"faulted row(s): {failed}")
            if stall is None and (not world or not world.inactive_ids):
                count -= 1

    advance(args.steps)
    selected = args.reset_env
    before = rows.snapshot()
    if np.any(peak <= 0) or not np.all(np.max(abs(before["physx_dq"]), axis=1) > 1e-7):
        raise RuntimeError("expected active efforts and motion before reset")
    if world:
        log["before_reset"] = world.status()
    tick = int(sim.current_time_step_index)
    initials[selected] = _spec(selected, True)
    t = time.monotonic()
    if world is None:
        rows.reset(selected, initials[selected])
    else:
        world.reset(selected, initial=initials[selected])
    after = rows.snapshot()
    log["reset_write_and_readback_s"] = time.monotonic() - t
    log["reset_host_step"] = tick
    if sim.current_time_step_index != tick:
        raise RuntimeError("row reset advanced the host clock")
    q = np.zeros(len(robot.joint_names))
    q[adapter.indices[:14]] = initials[selected].arm_q
    log["peer_max_abs_change"] = verify_reset(before, after, selected, q)
    log["selected_q_before"] = before["physx_q"][selected].tolist()
    log["selected_q_after"] = after["physx_q"][selected].tolist()
    fingers[selected] *= -1
    advance(args.steps)
    final = rows.snapshot()
    if not all(np.isfinite(a).all() for a in final.values()):
        raise RuntimeError("non-finite final state")
    moved = np.max(np.abs(final["physx_q"] - after["physx_q"]), axis=1)
    if moved[selected] <= 1e-7 or (not world and np.any(moved <= 1e-7)):
        raise RuntimeError("no physical progress after reset")
    if world:
        log["after_reset"] = world.status()
        _check_episodes(
            log["before_reset"],
            log["after_reset"],
            selected,
            int(sim.current_time_step_index) - tick,
        )
        if args.inject_timeout:
            from unittest.mock import patch

            # The original exchange still goes to the selected guest. Delay
            # its worker only; never sleep on the Kit stepping thread.
            bridge = world._rows[selected].bridge
            exchange = bridge.exchange
            injected = threading.Event()

            def delayed(state):
                injected.set()
                time.sleep(0.35)
                return exchange(state)

            start_fault = int(sim.current_time_step_index)
            with patch.object(bridge, "exchange", delayed):
                advance(1, stall=selected)
            if not injected.is_set():
                raise RuntimeError("controller faulted before the injected delay")
            log["fault"] = world.status()
            log["injected_delay_s"] = 0.35
            log["steps_during_stall"] = int(sim.current_time_step_index) - start_fault
            for i in ids:
                if (
                    i != selected
                    and log["fault"][i]["exchanges"]
                    <= log["after_reset"][i]["exchanges"]
                ):
                    raise RuntimeError("healthy controller stalled during fault")
            world.reset(selected, initial=initials[selected])
            advance(args.steps)
            log["after_recovery"] = world.status()
            _check_episodes(
                log["after_reset"],
                log["after_recovery"],
                selected,
                int(sim.current_time_step_index) - start_fault,
            )
            final = rows.snapshot()
            if not all(np.isfinite(a).all() for a in final.values()):
                raise RuntimeError("non-finite state after controller recovery")
        log["max_arm_drift_rad"] = max(
            float(
                np.max(
                    np.abs(
                        final["physx_q"][i, adapter.indices[:14]]
                        - np.asarray(initials[i].arm_q)
                    )
                )
            )
            for i in ids
        )
        if log["max_arm_drift_rad"] > 0.01:
            raise RuntimeError("arm drift exceeded 0.01 rad")
    roots = robot.data.root_pos_w.cpu().numpy()
    log.update(
        host_start=start,
        host_steps=int(sim.current_time_step_index) - start,
        flushes=flushes,
        max_joint_change_after_reset=moved.tolist(),
        peak_effort_nm=peak.tolist(),
        min_base_spacing_m=check_bases(roots, len(ids)),
        bases_m=roots.tolist(),
        reset_isolated=True,
    )


def _can_retry(row):
    """Only a first handshake that timed out before owning an episode."""
    return (
        row["state"] == "fault"
        and row["generation"] == 1
        and row["episode_id"] is None
        and row["steps"] == 0
        and row["error"].startswith(
            "ControllerFault: stale controller stream: reply_timeout,"
        )
    )


def _trial(app, args, source, log):
    from isaaclab.sim import SimulationCfg, SimulationContext

    names, limits, speed, effort = prepare_model(args.xml.resolve(), source)
    sim = SimulationContext(
        SimulationCfg(dt=0.001, device=args.device, render_interval=40)
    )
    scene = make_scene(app, source, names, effort, args.num_envs)
    sim.reset()
    scene.reset()
    sim.render()
    robot = scene["robot"]
    if not robot.is_fixed_base or robot.num_instances != args.num_envs:
        raise RuntimeError(
            f"expected {args.num_envs} fixed robots, got {robot.num_instances}"
        )
    adapter = IsaacLabAdapter(
        robot,
        env_ids=list(range(args.num_envs)),
        dt=sim.get_physics_dt(),
        joint_limits=limits,
        velocity_limits=speed,
        effort_limits=effort,
        clock=lambda: sim.current_time_step_index * 0.001,
    )
    rows = LabRows(adapter)
    log.update(
        device=str(sim.device),
        dt_s=adapter.dt,
        joint_names=robot.joint_names,
        instances=robot.num_instances,
        fixed_base=True,
    )
    with ExitStack() as stack:
        world = None
        if args.stock:
            pool = stack.enter_context(
                VMPool(
                    args.num_envs,
                    runtime=args.runtime,
                    boot_parallelism=args.boot_parallelism,
                    timeout=90,
                    guest_cpu_ids=log.get("guest_cpu_ids"),
                )
            )
            world = stack.enter_context(
                SharedWorld(
                    pool,
                    adapter,
                    clear_cache=rows.clear,
                    activation_parallelism=args.activation_parallelism,
                )
            )
        _run(sim, scene, rows, args, log, world)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--num-envs", type=int, default=4)
    p.add_argument("--reset-env", type=int, default=0)
    p.add_argument(
        "--steps", type=int, default=40, help="active steps before and after reset"
    )
    p.add_argument("--stock", action="store_true")
    p.add_argument("--boot-parallelism", type=int, default=2)
    p.add_argument(
        "--guest-cpu-start",
        type=int,
        help="pin one guest per consecutive host CPU on Linux",
    )
    p.add_argument(
        "--activation-parallelism",
        type=int,
        help="maximum concurrent stock controller handshakes",
    )
    p.add_argument("--inject-timeout", action="store_true")
    p.add_argument(
        "--retry-handshake",
        action="store_true",
        help="retry a timed-out first reply once per unstarted guest",
    )
    p.add_argument(
        "--runtime", type=Path, default=Path(os.getenv("TRON2_RUNTIME", "runtime"))
    )
    p.add_argument("--xml", type=Path)
    p.add_argument("--device", default="cpu")
    p.add_argument(
        "--kit-threads",
        type=int,
        help="bound Kit worker threads when sharing CPU with QEMU",
    )
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if args.boot_parallelism < 1:
        p.error("expected a positive VM boot count")
    if args.guest_cpu_start is not None and (
        not args.stock or args.guest_cpu_start < 0
    ):
        p.error("CPU pinning requires --stock and a non-negative first CPU")
    if args.kit_threads is not None and args.kit_threads < 1:
        p.error("expected a positive Kit worker count")
    if args.activation_parallelism is not None and (
        not args.stock or args.activation_parallelism < 1
    ):
        p.error("activation parallelism requires --stock and a positive count")
    if args.inject_timeout and not args.stock:
        p.error("timeout injection requires --stock")
    if args.retry_handshake and not args.stock:
        p.error("handshake recovery requires --stock")
    if not (
        2 <= args.num_envs <= 16
        and 0 <= args.reset_env < args.num_envs
        and args.steps >= 1
    ):
        p.error(
            "expected 2..16 environments, a valid reset row and positive step count"
        )
    args.xml = args.xml or args.runtime / MODEL_XML["dach"].relative_to("runtime")
    args.out.mkdir(parents=True, exist_ok=False)
    report = args.out / "result.json"
    log = {
        "status": "running",
        "engine": "Isaac Lab / PhysX",
        "num_envs": args.num_envs,
        "reset_env": args.reset_env,
        "requested_steps_per_phase": args.steps,
        "controller": "V2.8.7 QEMU" if args.stock else "test efforts",
    }
    report.write_text(json.dumps(log) + "\n")
    if args.activation_parallelism is not None:
        log["activation_parallelism"] = args.activation_parallelism
    if args.stock:
        if args.retry_handshake:
            log["handshake_retries"] = []
        log["guest_vcpus"] = int(os.getenv("HIL_VM_CPUS", "2"))
        log["boot_parallelism"] = args.boot_parallelism
        if args.guest_cpu_start is not None:
            log["guest_cpu_ids"] = list(
                range(args.guest_cpu_start, args.guest_cpu_start + args.num_envs)
            )
    app = None
    try:
        from isaaclab.app import AppLauncher

        for name in ("isaaclab", "isaacsim", "torch"):
            try:
                log[name] = version(name)
            except PackageNotFoundError:
                log[name] = "unknown"
        # The Lab project release and the Python distribution differ, e.g.
        # Isaac Lab 2.3.0 ships the isaaclab 0.47.2 distribution. Keep both
        # facts separate; never infer the project release from this string.
        log["version_source"] = "Python distribution versions from importlib.metadata"
        import isaaclab

        log["isaaclab_module_version"] = getattr(isaaclab, "__version__", "unknown")
        kit_args = ""
        if args.kit_threads is not None:
            kit_args = f"--/plugins/carb.tasking.plugin/threadCount={args.kit_threads}"
            log["kit_threads_requested"] = args.kit_threads
        launcher = AppLauncher(headless=True, device=args.device, kit_args=kit_args)
        app = launcher.app
        from isaaclab.sim import SimulationContext

        with tempfile.TemporaryDirectory(prefix="tron2-world-", dir=args.out) as tmp:
            try:
                _trial(app, args, Path(tmp) / "robot.xml", log)
            finally:
                sim = SimulationContext.instance()
                if sim is not None:
                    sim.clear_all_callbacks()
                    SimulationContext.clear_instance()
        log["status"] = "passed"
        print("SHARED_LAB_PASS", report, flush=True)
    except Exception as exc:
        log.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        if app is not None:
            import traceback

            import omni.kit.app

            traceback.print_exc()
            omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        report.write_text(json.dumps(log, indent=2, allow_nan=False) + "\n")
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()

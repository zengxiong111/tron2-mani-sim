"""Run a repeatable matrix of official Arm control episodes, without model inference."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
import datetime
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import queue
import re
import socket
import sys
import threading
import time

import numpy as np

from tron2_sim import VMPool
from tron2_sim.backends import create_plant
from tron2_sim.client import ControllerFault
from tron2_sim.trajectory import JointTrajectory

from . import benchmark_host
from .benchmark_camera import prepare_camera as _camera, wait_with_feedback
from .benchmark_report import LABELS, report, valid
from .pool_benchmark import TrackingError, trajectory

WAITS = (0.1, 2, 5, 15, 30)
now = time.monotonic


def plan(args, run_id):
    batches = []
    cases = {
        "timing": [(True, "wall", 0), (True, "sim", 20), (True, "sim", 0), (True, "wall", 20)],
        "lifecycle": [(False, "wall", 0), (True, "sim", 0), (False, "sim", 0), (True, "wall", 0)]
    }.get(args.matrix, [(True, "sim", 0)])
    for n in sorted(args.workers):
        devices = args.gpu_ids[:n] if args.backend == "isaac" else []
        assignment = [devices[i % len(devices)] for i in range(n)] if devices else []
        counts = dict(timing=1, lifecycle=math.ceil(6 / n), scaling=10,
                      agent_wait=5 * math.ceil(20 / n), fault=2, soak=None)
        for r in range(args.repeats):
            k = r % len(cases)
            for reuse, clock, delay in cases[k:] + cases[:k]:
                batches.append(dict(run_id=run_id, batch_id=f"b{len(batches):04d}", workers=n,
                                    repeat=r, warmup=args.warmup, backend=args.backend, model="DACH_TRON2A",
                                    workload=args.matrix, clock=clock, reuse=reuse, delay_ms=delay,
                                    render=args.render, gpu_ids=devices, gpu_assignment=assignment,
                                    episodes=args.episodes_per_worker or counts[args.matrix]))
    return batches


def _agent_wait(env, row, renderer, trace, timeout):
    """Wait with live physics, then execute a synchronized nonuniform dual-elbow trajectory."""
    start, begin, frame = wait_with_feedback(
        env, row, renderer, WAITS[row["index"] % len(WAITS)], timeout)
    q = np.tile(frame.q[:14], (5, 1))
    q[:, [3, 10]] -= np.outer([0, .15, .45, .9, 1.], [.08, .06])
    path = JointTrajectory(q, [0, .2, .8, 1.7, 2.])
    handle = env.runtime.submit_trajectory(path, observed=frame)
    deadline = now() + timeout
    with trace.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["wall_s", "sim_s", "left_rad", "right_rad", "rx"])
        last_tick, max_gap = now(), 0.
        while not handle.done():
            if now() >= deadline:
                raise TimeoutError("multi-waypoint trajectory exceeded budget")
            fb = env.loop.tick()
            tick = now()
            max_gap = max(max_gap, tick - last_tick)
            last_tick = tick
            step = env.runtime.snapshot()
            writer.writerow([now() - start, step.sim_time_s, step.q[3], step.q[10], fb.receive_count])
    row.update(motion_tick_max_ms=max_gap * 1000,
               discarded_wall_ms=env.loop.discarded_wall_steps * env.loop.plant.dt * 1000)
    result = handle.result().to_dict()
    final = env.runtime.snapshot()
    row.update({k: result["diagnostics"].get(k) for k in ("publish_hz", "missed_slots", "interval_p95_ms",
                                                         "interval_p99_ms", "max_tracking_error_rad")})
    row.update(final_error_rad=result["joint_error_rad"], motion_status=result["status"],
               sim_s=final.sim_time_s - begin.sim_time_s, wall_s=now() - start)
    row.update(rtf=row["sim_s"] / row["wall_s"],
               command_hz=(final.command_seq - begin.command_seq) / row["wall_s"])
    if not result["reached"] or row["final_error_rad"] is None or row["final_error_rad"] >= .005:
        raise RuntimeError(f"tracking error, {result['status']} {result['reason']}")


def _error(exc, setup=False):
    reason = str(exc).lower()
    if isinstance(exc, MemoryError) or "out of memory" in reason:
        return "resource_limit"
    if isinstance(exc, TimeoutError):
        return "setup_timeout" if setup else "timeout"
    if "non-finite" in reason or "warning" in reason:
        return "numeric_fault"
    if isinstance(exc, (ConnectionError, EOFError, ControllerFault)) or any(
            word in reason for word in ("stale", "controller stream", "command disappeared", "disconnect")):
        return "communication_fault"
    if "tracking error" in reason or "reset hold" in reason:
        return "not_reached"
    return "aborted"


def _reason(exc):
    # The VM launcher may include raw handshake tokens in its diagnostic tail.
    return re.sub(r"\b[a-f0-9]{32}\b", "<session>", f"{type(exc).__name__}: {exc}")[:2048]


def _wait_live(env, signals, timeout):
    end = now() + timeout
    while not all(s.is_set() for s in signals):
        if now() >= end:
            raise TimeoutError("fault probe rendezvous timed out")
        env.loop.tick()


def _attempt(batch, worker, i, args, pool, plant, renderer, events, stale, probes):
    fields = {k: batch[k] for k in (*LABELS, "run_id", "batch_id", "workers")}
    name = f"{batch['batch_id']}-w{worker}-e{i}"
    row = dict(**fields, worker_id=worker, index=i, episode_id=name, seed=args.seed + i,
               warmup=i < batch["warmup"], setup_s=None, final_error_rad=None, error_code=None,
               episode_start=now(), sim_s=None, wall_s=None, status="started")
    events.put(("start", row.copy()))
    trace = args.out / "traces" / (name + ".csv")
    started, previous_boots = None, pool.boots
    try:
        with pool.acquire(plant) as env:
            started = now()
            row.update(setup_s=env.setup_s, lease_wait_s=env.lease_wait_s,
                       boot_s=env.boot_s if i == 0 or pool.boots > previous_boots else None,
                       ports=list(env.ports), generation=env.runtime.snapshot().episode_id)
            if batch["backend"] == "isaac":
                # Preserve known ports even when a process dies during the action.
                events.put(("activated", row.copy()))
            if probes and i == 0 and worker:
                before = env.runtime.snapshot()
                probes[worker].set()
            if probes and worker == 0 and i == 0:
                _wait_live(env, probes[1:], args.timeout_s)
                stale = env.runtime.snapshot()
                env.loop.bridge.close()
                try:
                    env.loop.tick()
                except (OSError, RuntimeError, EOFError) as exc:
                    if env.runtime.health().loop_state != "controller_fault":
                        raise RuntimeError("disconnect did not invalidate the lease") from exc
                    row.update(status="injected", error_code="injected_disconnect", reason=_reason(exc))
                else:
                    raise RuntimeError("disconnect failed to trip controller fault")
            else:
                if stale is not None:
                    try:
                        env.runtime.submit_move_j(stale.q[:14], duration=1., observed=stale)
                    except RuntimeError as exc:
                        if "STALE_OBSERVATION" not in str(exc):
                            raise
                    else:
                        raise RuntimeError("old observation accepted by a new lease")
                    row["stale_rejected"] = True
                    stale = None
                if batch["workload"] == "agent_wait":
                    _agent_wait(env, row, renderer, trace, args.timeout_s)
                else:
                    row.update(trajectory(env, batch["clock"], batch["delay_ms"], trace, timeout=args.timeout_s))
                if probes and i == 0:
                    # Keep the original connection live until worker zero has recovered.
                    _wait_live(env, probes[:1], args.timeout_s * 2)
                    after = env.runtime.snapshot()
                    row["peer_rx_delta"] = after.command_seq - before.command_seq
                    if before.episode_id != after.episode_id or row["peer_rx_delta"] <= 0:
                        raise RuntimeError("peer session interrupted during recovery")
                if probes and worker == 0 and i == 1:
                    probes[0].set()
                row["status"] = "ok"
    except Exception as exc:
        row.update(status="failed", error_code=_error(exc, started is None), reason=_reason(exc))
        if isinstance(exc, TrackingError):
            row["final_error_rad"] = exc.final_error_rad
        if started is not None:
            row.update(wall_s=now() - started, sim_s=float(plant.time) if math.isfinite(plant.time) else None)
        else:
            row["setup_s"] = now() - row["episode_start"]
    row.update(episode_s=now() - row["episode_start"])
    if trace.exists():
        if valid(row) and not args.keep_traces:
            trace.unlink()
        else:
            row["trace"] = str(trace.relative_to(args.out))
    events.put(("episode", row))
    return stale, row["error_code"]


def _worker(batch, worker, args, events, barrier, stop, probes):
    """One owner per plant and guest. Only Isaac workers start their own interpreter."""
    info = dict(worker_id=worker, pid=os.getpid())
    isaac = batch["backend"] == "isaac"
    plant = None
    try:
        if isaac:
            info["gpu"] = batch["gpu_assignment"][worker]
            os.environ["TRON2_ISAAC_GPU"] = str(info["gpu"])
        with ExitStack() as cleanup:
            plant = create_plant(batch["backend"], model="dach",
                                 isaac_soft_reset=isaac and args.isaac_reset == "soft")
            if not isaac:
                cleanup.callback(plant.close)
            info["version"] = plant.version
            renderer = None
            if args.render:
                renderer = _camera(plant, batch["backend"], cleanup,
                                   inline=args.inline_render, process=args.render_process)
            # Only readiness releases the next Kit process. All plants, including
            # their cameras, must exist before *any* guest enters timed startup.
            info["ready_at"] = now()
            events.put(("ready", info.copy()))
            serial = isaac and args.kit_startup == "serial"
            remaining = batch["workers"] - worker if serial else 1
            barrier.wait(timeout=args.startup_timeout_s * remaining)
            info["start"] = now()
            with VMPool(1, reuse=batch["reuse"], min_remaining_s=args.min_remaining_s,
                        timeout=args.timeout_s) as pool:
                i = failures = 0
                stale = None
                deadline = None
                while not stop.is_set():
                    if i == batch["warmup"]:
                        # No live motor stream while other workers finish their warmup.
                        barrier.wait(timeout=args.startup_timeout_s)
                        deadline = now() + args.duration_s
                    if deadline is not None:
                        if batch["workload"] == "soak":
                            if now() >= deadline:
                                break
                        elif i >= batch["warmup"] + batch["episodes"]:
                            break
                    stale, code = _attempt(batch, worker, i, args, pool, plant, renderer, events, stale, probes)
                    i += 1
                    if code and code != "injected_disconnect":
                        failures += 1
                        if probes or failures >= 2 or code == "resource_limit" or i <= batch["warmup"]:
                            raise RuntimeError(f"stop after {failures} failure(s), last {code}")
                info.update(boots=pool.boots, restarts=pool.restarts)
            info["end"] = now()
    except Exception as exc:
        info["error"] = _reason(exc)
        stop.set()
        barrier.abort()
    finally:
        events.put(("worker", info))
        if isaac:
            # Kit fast shutdown can exit the whole interpreter from plant.close().
            # The pool and renderer are already released. Drain the child feeder
            # before calling Kit, including the final batch timing and verdict.
            events.close()
            events.join_thread()
            if plant is not None:
                plant.close()


def _append(file, data):
    file.write(json.dumps(data, allow_nan=False) + "\n")
    file.flush()


def _terminate(worker):
    """Signal only a child started by this batch, bounded even if Kit hangs."""
    if worker.is_alive():
        worker.terminate()
        worker.join(timeout=3)
    if worker.is_alive():
        worker.kill()
        worker.join(timeout=3)


def run_batch(batch, args, file):
    """Stream even failed trials to disk. Preserve a launched attempt if its process dies."""
    isaac = batch["backend"] == "isaac"
    ctx = mp.get_context("spawn") if isaac else threading
    events = ctx.Queue() if isaac else queue.Queue()
    barrier = ctx.Barrier(batch["workers"])
    stop = ctx.Event()
    probes = [ctx.Event() for _ in range(batch["workers"])] if batch["workload"] == "fault" else []
    launch = ctx.Process if isaac else ctx.Thread
    workers = [launch(target=_worker, args=(batch, w, args, events, barrier, stop, probes))
               for w in range(batch["workers"])]
    start = now()
    serial = isaac and args.kit_startup == "serial"
    pending, records, errors = {}, [], []
    stats = [dict(worker_id=i, startup_status="not_started", startup_s=None) for i in range(len(workers))]
    deadlines = {}
    reported = set()

    def start_worker(i):
        launched = now()
        stats[i].update(launched_at=launched, startup_status="starting")
        deadlines[i] = launched + args.startup_timeout_s
        workers[i].start()
        if isaac:
            stats[i].update(pid=workers[i].pid, gpu=batch["gpu_assignment"][i])
            print(batch["batch_id"], "Kit", i, "starting", workers[i].pid, flush=True)

    def consume(kind, data):
        i = data["worker_id"]
        if kind == "ready":
            startup = data["ready_at"] - stats[i]["launched_at"]
            stats[i].update(data, startup_status="ready", startup_s=startup)
            # A ready process waiting for peers has no independent startup
            # deadline. The parent watches each actual initializer instead.
            deadlines[i] = math.inf
            if isaac:
                print(batch["batch_id"], "Kit", i, "ready", round(startup, 3), "s", flush=True)
            if serial and i + 1 < len(workers) and not stop.is_set():
                start_worker(i + 1)
            if all(s["startup_status"] == "ready" for s in stats):
                for j, deadline in deadlines.items():
                    if deadline == math.inf:
                        deadlines[j] = now() + 4 * args.timeout_s
        elif kind == "worker":
            stats[i].update(data)
            if "ready_at" not in data:
                stats[i].update(startup_status="failed", startup_s=now() - stats[i]["launched_at"])
            reported.add(i)
            deadlines[i] = now() + args.shutdown_timeout_s
        elif kind in ("start", "activated"):
            pending[data["episode_id"]] = data
            # Allow independent boot, handshake, motion, and shutdown timeouts.
            deadlines[i] = now() + 6 * args.timeout_s + max(WAITS)
        else:
            deadlines[i] = now() + args.startup_timeout_s + args.timeout_s
            pending.pop(data["episode_id"], None)
            records.append(data)
            _append(file, data)

    try:
        for i in range(1 if serial else len(workers)):
            start_worker(i)
        while any(w.is_alive() for w in workers):
            try:
                consume(*events.get(timeout=.2))
            except queue.Empty:
                # An early exit(0) without a verdict is also a failure. Unblock
                # peers at the start/warmup barrier even if no trial has begun.
                if isaac and any(w.exitcode is not None and i not in reported
                                 for i, w in enumerate(workers)):
                    stop.set()
                    barrier.abort()
            if isaac:
                for i in deadlines:
                    w = workers[i]
                    if stop.is_set():
                        deadlines[i] = min(deadlines[i], now() + args.shutdown_timeout_s)
                    if w.is_alive() and now() >= deadlines[i]:
                        if stats[i]["startup_status"] == "starting":
                            phase = "Kit startup"
                            stats[i].update(startup_status="timeout", startup_s=now() - stats[i]["launched_at"])
                        else:
                            phase = "Kit shutdown" if i in reported else "no progress"
                        errors.append(f"worker {i} watchdog timeout ({phase})")
                        stop.set()
                        barrier.abort()
                        _terminate(w)
    except Exception as exc:
        # A failed thread/process launch is a batch error even with zero leases.
        errors.append(_reason(exc))
    finally:
        stop.set()
        barrier.abort()
        for worker in workers:
            if worker.ident is not None:
                worker.join(timeout=args.shutdown_timeout_s if isaac else None)
                if isaac:
                    _terminate(worker)
        while True:
            try:
                consume(*events.get_nowait())
            except queue.Empty:
                break
        if isaac:
            events.close()
            for i, w in enumerate(workers):
                stats[i]["exitcode"] = w.exitcode
                if stats[i]["startup_status"] == "starting":
                    stats[i].update(startup_status="early_exit", startup_s=now() - stats[i]["launched_at"])
        for attempt in list(pending.values()):
            consume("episode", dict(attempt, status="failed", error_code="worker_lost",
                                    episode_s=now() - attempt["episode_start"]))

    errors.extend(s["error"] for s in stats if "error" in s)
    if len(reported) != len(workers) or (isaac and any(w.exitcode for w in workers)):
        errors.append("worker exited unexpectedly")
    if batch["episodes"] and len(records) != (batch["episodes"] + batch["warmup"]) * batch["workers"]:
        errors.append("incomplete batch")
    if batch["workload"] == "fault" and not (sum(r["status"] == "injected" for r in records) == 1 and
                                               any(r.get("stale_rejected") for r in records)):
        errors.append("disconnect or stale-observation check failed")
    ports = {p for r in records for p in r.get("ports", [])}
    open_ports = []
    for port in sorted(ports):
        with socket.socket() as probe:
            probe.settimeout(.1)
            if probe.connect_ex(("127.0.0.1", port)) == 0:
                open_ports.append(port)
                errors.append(f"port {port} still open after shutdown")
    first = min((w["start"] for w in stats if "start" in w), default=start)
    end = max((w["end"] for w in stats if "end" in w), default=now()) if not errors else now()
    measured = [r for r in records if not r["warmup"]]
    steady = (max(r["episode_start"] + r["episode_s"] for r in measured)
              - min(r["episode_start"] for r in measured)) if measured else 0.
    return dict(**batch, attempts=len(records), elapsed_s=end - first, steady_s=steady,
                boots=sum(s.get("boots", 0) for s in stats), restarts=sum(s.get("restarts", 0) for s in stats),
                status="aborted" if errors else "completed", reason=" | ".join(errors) or None,
                errors=dict(Counter(r["error_code"] for r in records if r["status"] == "failed")),
                kit_startup=args.kit_startup if isaac else None,
                checked_ports=sorted(ports), open_ports=open_ports, processes=stats)


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), required=True)
    parser.add_argument("--matrix", choices=("timing", "lifecycle", "scaling", "agent_wait", "soak", "fault"),
                        required=True)
    parser.add_argument("--workers", nargs="+", type=int)
    parser.add_argument("--gpu-ids", nargs="+", type=int, default=[0])
    parser.add_argument("--warmup", type=int)
    parser.add_argument("--episodes-per-worker", type=int)
    parser.add_argument("--repeats", type=int)
    parser.add_argument("--duration-s", type=float, default=7200, help="measured soak period")
    parser.add_argument("--timeout-s", type=float, default=60, help="per boot, activation or motion")
    parser.add_argument("--kit-startup", choices=("serial", "parallel"), default="serial",
                        help="initialize Isaac plants one by one or simultaneously, before timing")
    parser.add_argument("--isaac-reset", choices=("soft", "hard"), default="soft",
                        help="reuse the active DACH physics view or stop and restart the World per lease")
    parser.add_argument("--startup-timeout-s", type=float, default=600, help="per Kit initialization and rendezvous")
    parser.add_argument("--shutdown-timeout-s", type=float, default=30, help="Isaac process exit after reporting")
    parser.add_argument("--min-remaining-s", type=float, default=120, help="rotate guest before next lease")
    parser.add_argument("--ram-per-worker-mib", type=int, help="preflight budget per worker, default 1500 or 6000")
    parser.add_argument("--vram-per-worker-mib", type=int, default=2048)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--keep-traces", action="store_true", help="also keep successful CSV traces")
    parser.add_argument("--render", action="store_true", help="agent waits with RGB rendering at up to 10 Hz")
    render = parser.add_mutually_exclusive_group()
    render.add_argument("--render-process", action="store_true", help="render MuJoCo RGB in a spawned process")
    render.add_argument("--inline-render", action="store_true", help="render MuJoCo RGB on the physics thread")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.workers is None:
        args.workers = [2] if args.matrix == "fault" else [1]
    if args.warmup is None:
        args.warmup = 2 if args.matrix == "scaling" else 0
    if args.repeats is None:
        args.repeats = 3 if args.matrix in ("timing", "lifecycle", "scaling") else 1
    if args.ram_per_worker_mib is None:
        args.ram_per_worker_mib = (2200 if args.render_process else 1500) if args.backend == "mujoco" else 6000
    if args.matrix == "timing" and args.workers != [1]:
        parser.error("timing is a single-worker baseline")
    if args.matrix == "fault" and (args.warmup or (args.episodes_per_worker or 2) < 2):
        parser.error("fault requires no warmup and at least two attempts")
    if args.matrix == "soak" and args.episodes_per_worker is not None:
        parser.error("soak is controlled by --duration-s")
    if args.render and args.matrix != "agent_wait":
        parser.error("--render applies to agent_wait only")
    if (args.inline_render or args.render_process) and not (args.render and args.backend == "mujoco"):
        parser.error("MuJoCo render options require --render --backend mujoco")
    if (min(args.gpu_ids) < 0 or len(set(args.gpu_ids)) != len(args.gpu_ids) or
            min(args.workers) < 1 or len(set(args.workers)) != len(args.workers) or
            args.warmup < 0 or args.repeats < 1 or min(args.vram_per_worker_mib, args.ram_per_worker_mib) < 1 or
            (args.episodes_per_worker is not None and args.episodes_per_worker < 1)):
        parser.error("invalid count, memory budget or device id")
    if (not all(math.isfinite(v) and v > 0 for v in (args.timeout_s, args.duration_s, args.startup_timeout_s,
                                                    args.shutdown_timeout_s))
            or not 0 <= args.min_remaining_s < int(os.getenv("HIL_VM_TIMEOUT", "1800"))):
        parser.error("invalid duration or guest lifetime margin")
    return args


def main(argv=None):
    args = options(argv)
    run_id = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    if args.out is None:
        args.out = Path("results/parallel") / run_id
    args.out.mkdir(parents=True, exist_ok=True)
    if any(args.out.iterdir()):
        raise SystemExit(f"{args.out} is not empty. Choose a separate run directory.")
    (args.out / "traces").mkdir()
    batches = plan(args, run_id)
    meta = dict(benchmark_host.manifest(), run_id=run_id, matrix=args.matrix, plan=batches,
                options={**vars(args), "out": str(args.out)}, command=sys.argv)
    (args.out / "manifest.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(args.backend, meta["packages"], meta["qemu"], meta["acceleration"], args.out, flush=True)
    blocked, failed = "", False
    with (benchmark_host.ResourceLog(args.out / "resources.csv") as resources,
          (args.out / "batches.jsonl").open("w") as log,
          (args.out / "episodes.jsonl").open("w") as file):
        for b in batches:
            resources.batch_id = b["batch_id"]
            blocked = blocked or benchmark_host.preflight(b, args.ram_per_worker_mib, args.vram_per_worker_mib)
            if blocked:
                result = dict(**b, status="skipped", reason=blocked)
            else:
                result = run_batch(b, args, file)
                if result["status"] == "aborted" or result["errors"].get("communication_fault", 0) >= 2:
                    blocked = f"stopped after {b['batch_id']} — {result['reason'] or result['errors']}"
            _append(log, result)
            failed |= result["status"] != "completed" or bool(result.get("errors"))
            print(b["batch_id"], b["workers"], b["reuse"], b["clock"], result["status"],
                  result.get("reason") or result.get("errors"), flush=True)
    report(args.out, args.out / "report.md")
    print(args.out / "report.md")
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())

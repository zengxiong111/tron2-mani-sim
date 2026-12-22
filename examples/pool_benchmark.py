"""Live V2.8.7 ServoJ timing and end-to-end episode throughput regression."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
import os
from pathlib import Path
import platform
import re
from statistics import median
import time

import numpy as np

from tron2_sim import VMPool
from tron2_sim.backends import create_plant

now = time.monotonic


class TrackingError(RuntimeError):
    def __init__(self, error):
        self.final_error_rad = error
        super().__init__(f"tracking error {error} rad")


def trajectory(env, clock, delay_ms, trace, *, timeout=60):
    """Measure the first observed crossing, without inferring arrival from an ACK."""
    plant = env.plant
    q = np.array(plant.state().positions[:14])
    if plant.time != 0 or env.loop.steps != 0 or not np.allclose(q[[3, 10]], [-0.065, -0.05]):
        raise RuntimeError("unexpected initial plant state")
    initial_error = float(np.max(np.abs(env.initial_command.positions[:14] - q)))
    deadline = now() + timeout
    while plant.time < 0.30:
        if now() >= deadline:
            raise TimeoutError("initial hold stalled")
        env.loop.tick()
    start = np.array(plant.state().positions[:14])
    drift = float(np.max(np.abs(start - q)))
    if drift >= 0.002:
        raise RuntimeError(f"arm moved during reset hold: {drift} rad")
    goal = start.copy()
    goal[[3, 10]] -= [0.08, 0.06]
    rows, published = [], []
    missed_slots = 0

    def on_publish(stamp, slot):
        nonlocal missed_slots
        missed_slots = slot - len(published)
        published.append(stamp)

    def observe(feedback):
        actual = np.asarray(plant.state().positions[:14])
        wall, sim = now() - wall0, plant.time - sim0
        target = start + (goal - start) * min(1., (sim if clock == "sim" else wall) / 2)
        rows.append((wall, sim, feedback.command.positions[3], actual[3],
                     feedback.receive_count, feedback.reply_ms, float(np.max(np.abs(target - actual)))))
        if delay_ms:
            time.sleep(delay_ms / 1000)

    wall0, sim0 = now(), plant.time
    try:
        result = env.run_servo("servo_j", start, goal, duration=2., hold=0.5, rate=40,
                               clock=clock, on_tick=observe, on_publish=on_publish,
                               timeout=timeout)
    finally:
        if trace is not None:
            with trace.open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["wall_s", "sim_s", "ref_left_rad", "actual_left_rad", "rx", "reply_ms",
                                 "max_joint_error_rad"])
                writer.writerows(rows)
    error = float(np.max(np.abs(plant.state().positions[:14] - goal)))
    if not math.isfinite(error) or plant.warning_count:
        raise RuntimeError(f"non-finite error or physics warning (error={error}, warnings={plant.warning_count})")
    if error >= 0.005:
        raise TrackingError(error)
    half = next((row for row in rows if row[3] <= start[3] - 0.04), None)
    if not half or len(published) < 2 or rows[-1][0] <= rows[0][0]:
        raise RuntimeError("missing midpoint or feedback samples")
    intervals = np.diff(published) * 1000
    span = published[-1] - published[0]
    return dict(result, delay_ms=delay_ms, half_sim_s=half[1], half_wall_s=half[0],
                initial_ref_error_rad=initial_error, hold_drift_rad=drift, final_error_rad=error,
                rtf=result["sim_s"] / result["wall_s"],
                command_hz=(rows[-1][4] - rows[0][4]) / (rows[-1][0] - rows[0][0]),
                publish_hz=(len(published) - 1) / span,
                missed_slots=missed_slots,
                interval_p95_ms=float(np.percentile(intervals, 95)),
                interval_p99_ms=float(np.percentile(intervals, 99)),
                max_tracking_error_rad=max(row[6] for row in rows),
                reply_p99_ms=float(np.percentile([row[5] for row in rows], 99)))


def timing(plant, repeats, out):
    records = []
    cases = [("wall", 0), ("sim", 20), ("sim", 0), ("wall", 20)]
    with VMPool() as pool, pool.acquire(plant) as env:
        for i in range(repeats):
            offset = i % len(cases)
            for clock, delay in cases[offset:] + cases[:offset]:
                if records:
                    env.reset()
                name = f"trial-{i+1}-{clock}-{delay}ms"
                r = trajectory(env, clock, delay, out / (name + ".csv"))
                print(name, "half_sim_s", round(r["half_sim_s"], 4), flush=True)
                records.append(r)
    summary = {}
    for clock in ("wall", "sim"):
        base, slow = [median(r["half_sim_s"] for r in records
                            if r["clock"] == clock and r["delay_ms"] == delay) for delay in (0, 20)]
        summary[clock] = dict(baseline_s=base, delayed_s=slow, shift_ms=1000 * (slow - base))
    return dict(repeats=repeats, medians=summary, runs=records, boots=pool.boots)


def throughput(plants, episodes, reuse, clock=None):
    # Identical tasks and measurements. Include VM startup and shutdown, not model import.
    size = len(plants)
    clock = clock or ("sim" if reuse else "wall")

    def worker(index):
        records = []
        t = now()
        with pool.acquire(plants[index]) as env:
            for j in range(episodes // size):
                if j:
                    t = now()
                    env.reset()
                setup = now() - t
                r = trajectory(env, clock, 0, None)
                records.append(dict(r, worker=index, setup_s=setup, episode_s=now() - t))
                print("pool" if reuse else "fresh", size, index, j, "setup_s", round(setup, 3), flush=True)
        return records

    start = now()
    with VMPool(size, reuse=reuse) as pool, ThreadPoolExecutor(size) as executor:
        records = [r for batch in executor.map(worker, range(size)) for r in batch]
    elapsed = now() - start
    if pool.boots != (size if reuse else episodes):
        raise RuntimeError("unexpected number of VM boots")
    return dict(workers=size, reuse=reuse, clock=clock, boots=pool.boots, episodes=episodes,
                elapsed_s=elapsed, episodes_per_min=60 * episodes / elapsed,
                median_reset_s=median(r["setup_s"] for r in records), runs=records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/pool-benchmark"))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--episodes", type=int, default=6)
    parser.add_argument("--workers", type=int, nargs="+", default=[1, 2])
    parser.add_argument("--clock", choices=("sim", "wall"), help="override the throughput clock")
    parser.add_argument("--lifecycle", choices=("fresh", "reuse"), help="limit throughput to one lifecycle")
    args = parser.parse_args()
    if (args.repeats < 1 or args.episodes < 1 or
            any(w < 1 or args.episodes % w for w in args.workers)):
        parser.error("positive counts required and episodes must be divisible by each worker count")
    args.out.mkdir(parents=True, exist_ok=True)
    plants = []
    try:
        for _ in range(max(args.workers)):
            plants.append(create_plant("mujoco", model="dach"))
        results = dict(firmware="2.8.7", model=plants[0].variant, mujoco=plants[0].version,
                       host=platform.system() + " " + platform.machine(),
                       acceleration=("kvm" if os.getenv("USE_KVM") == "1" else
                                     "hvf" if os.getenv("USE_HVF") == "1" else "tcg"),
                       throughput=[])
        report = args.out / "metrics.json"
        results["timing"] = timing(plants[0], args.repeats, args.out)
        report.write_text(json.dumps(results, indent=2) + "\n")
        for n in args.workers:
            for reuse in (False, True):
                if args.lifecycle and reuse != (args.lifecycle == "reuse"):
                    continue
                run = throughput(plants[:n], args.episodes, reuse, args.clock)
                results["throughput"].append(run)
                report.write_text(json.dumps(results, indent=2) + "\n")
                print("episodes/min", round(run["episodes_per_min"], 3), flush=True)
        print("POOL_BENCHMARK_PASS", report)
    except Exception as exc:
        (args.out / "failure.json").write_text(json.dumps(
            {"error_code": type(exc).__name__, "reason": re.sub(r"\b[a-f0-9]{32}\b", "<session>", str(exc))},
            indent=2) + "\n")
        raise
    finally:
        for plant in plants:
            plant.close()


if __name__ == "__main__":
    main()

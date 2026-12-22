"""Live V2.8.7 ServoJ timing and end-to-end episode throughput regression."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import platform
from statistics import median
import time

import numpy as np

from tron2_sim import VMPool
from tron2_sim.backends import create_plant

now = time.monotonic


def trajectory(env, clock, delay_ms, trace):
    """Measure the first observed crossing, without inferring arrival from an ACK."""
    plant = env.plant
    q = np.array(plant.state().positions[:14])
    if plant.time != 0 or env.loop.steps != 0 or not np.allclose(q[[3, 10]], [-0.065, -0.05]):
        raise RuntimeError("unexpected initial plant state")
    initial_error = float(np.max(np.abs(env.initial_command.positions[:14] - q)))
    while plant.time < 0.30:
        env.loop.tick()
    start = np.array(plant.state().positions[:14])
    drift = float(np.max(np.abs(start - q)))
    if drift >= 0.002:
        raise RuntimeError(f"arm moved during reset hold: {drift} rad")
    goal = start.copy()
    goal[[3, 10]] -= [0.08, 0.06]
    rows = []

    def observe(feedback):
        rows.append((now() - wall0, plant.time - sim0, feedback.command.positions[3],
                     plant.state().positions[3], feedback.receive_count, feedback.reply_ms))
        if delay_ms:
            time.sleep(delay_ms / 1000)

    wall0, sim0 = now(), plant.time
    result = env.run_servo("servo_j", start, goal, duration=2., hold=0.5, rate=40,
                           clock=clock, on_tick=observe)
    if trace is not None:
        with trace.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["wall_s", "sim_s", "ref_left_rad", "actual_left_rad", "rx", "reply_ms"])
            writer.writerows(rows)
    error = float(np.max(np.abs(plant.state().positions[:14] - goal)))
    if error >= 0.005 or plant.warning_count:
        raise RuntimeError(f"tracking error {error} rad, warnings {plant.warning_count}")
    half = next(row for row in rows if row[3] <= start[3] - 0.04)
    return dict(result, delay_ms=delay_ms, half_sim_s=half[1], half_wall_s=half[0],
                initial_ref_error_rad=initial_error, hold_drift_rad=drift, final_error_rad=error,
                rtf=result["sim_s"] / result["wall_s"],
                reply_p99_ms=float(np.percentile([r[-1] for r in rows], 99)))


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


def throughput(plants, episodes, reuse):
    # Identical tasks and measurements. Include VM startup and shutdown, not model import.
    size = len(plants)

    def worker(index):
        records = []
        t = now()
        with pool.acquire(plants[index]) as env:
            for j in range(episodes // size):
                if j:
                    t = now()
                    env.reset()
                setup = now() - t
                r = trajectory(env, "sim" if reuse else "wall", 0, None)
                records.append(dict(r, worker=index, setup_s=setup))
                print("pool" if reuse else "fresh", size, index, j, "setup_s", round(setup, 3), flush=True)
        return records

    start = now()
    with VMPool(size, reuse=reuse) as pool, ThreadPoolExecutor(size) as executor:
        records = [r for batch in executor.map(worker, range(size)) for r in batch]
    elapsed = now() - start
    if pool.boots != (size if reuse else episodes):
        raise RuntimeError("unexpected number of VM boots")
    return dict(workers=size, reuse=reuse, boots=pool.boots, episodes=episodes,
                elapsed_s=elapsed, episodes_per_min=60 * episodes / elapsed,
                median_reset_s=median(r["setup_s"] for r in records), runs=records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/pool-benchmark"))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--episodes", type=int, default=6)
    parser.add_argument("--workers", type=int, nargs="+", default=[1, 2])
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
                       timing=timing(plants[0], args.repeats, args.out), throughput=[])
        report = args.out / "metrics.json"
        report.write_text(json.dumps(results, indent=2) + "\n")
        for n in args.workers:
            for reuse in (False, True):
                run = throughput(plants[:n], args.episodes, reuse)
                results["throughput"].append(run)
                report.write_text(json.dumps(results, indent=2) + "\n")
                print("episodes/min", round(run["episodes_per_min"], 3), flush=True)
        print("POOL_BENCHMARK_PASS", report)
    finally:
        for plant in plants:
            plant.close()


if __name__ == "__main__":
    main()

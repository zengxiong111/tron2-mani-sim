"""Measure nonuniform single/dual ServoJ paths and cancel/replan on V2.8.7."""

import argparse
import csv
import json
import os
from pathlib import Path
import time

import numpy as np

from tron2_sim import VMPool
from tron2_sim.backends import create_plant
from tron2_sim.motion import arm_indices
from tron2_sim.trajectory import JointTrajectory


def path_between(start, goal, group):
    # Exercise both the elbow and J7. A single time grid controls both arms.
    times = [0., .20, .53, .90, 1.18, 1.50]
    fractions = np.array([0., .08, .35, .64, .85, 1.])[:, None]
    return JointTrajectory(start + fractions * (goal - start), times, target_group=group)


def follow(env, path, trace, *, cancel=False):
    runtime = env.runtime
    group = path.target_group
    axes = list(arm_indices(group))
    others = [i for i in range(14) if i not in axes]
    initial = runtime.snapshot()
    handle = runtime.submit_trajectory(path, observed=initial)
    drift = 0.
    rows = []
    request = None
    started = time.monotonic()
    try:
        while not handle.done():
            env.loop.tick()
            frame = runtime.snapshot()
            elapsed = frame.sim_time_s - initial.sim_time_s
            q = np.asarray(frame.q)
            if others:
                drift = max(drift, float(np.max(np.abs(q[others] - np.asarray(initial.q)[others]))))
            if cancel and request is None and elapsed >= .55 * path.duration:
                request = runtime.cancel(handle.action_id)
            # This is the planner reference on the simulation clock. The measured
            # Arm reference can lag due to service startup and firmware filtering.
            desired = path.sample(elapsed) if request is None else [None] * len(axes)
            reference = [frame.reference_q[i] for i in axes] if frame.reference_q is not None else [None] * len(axes)
            rows.append((time.monotonic() - started, elapsed, frame.command_seq,
                         *desired, *reference, *q[axes]))
    finally:
        with trace.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["wall_s", "sim_s", "command_seq"] +
                            [f"{label}_{i}_rad" for label in ("plan", "reference", "actual") for i in axes])
            writer.writerows(rows)
    result = handle.result()
    passed = ((result.status == "cancelled" and request is not None and request.status == "REQUESTED")
              if cancel else result.reached)
    return dict(result.to_dict(), max_other_arm_drift_rad=drift, trace=trace.name,
                cancel_request=None if request is None else request.status,
                passed=passed and drift <= .01 and not env.plant.warning_count)


def run(env, args):
    while env.plant.time < .3:
        env.loop.tick()
    baseline = np.asarray(env.runtime.snapshot().q)
    offset = np.zeros_like(baseline)
    offset[[3, 6, 10, 13]] = [-.09, .05, -.08, -.04]
    report = args.out / "episodes.jsonl"
    with report.open("w") as log:
        def trial(name, path, cancel=False):
            entry = follow(env, path, args.out / (name + ".csv"), cancel=cancel)
            log.write(json.dumps(dict(trial=name, **entry), allow_nan=False) + "\n")
            log.flush()
            print(name, entry["status"], "error_rad", entry["joint_error_rad"],
                  "drift_rad", entry["max_other_arm_drift_rad"], flush=True)
            if not entry["passed"]:
                raise RuntimeError(f"{name} failed, see {report}")

        for group in args.groups:
            axes = list(arm_indices(group))
            origin = np.asarray(env.runtime.snapshot().q)[axes]
            for i in range(args.repeat):
                start = np.asarray(env.runtime.snapshot().q)[axes]
                goal = origin + (1 - i % 2) * offset[axes]
                trial(f"group-{group}-{i+1}", path_between(start, goal, group))

        group = args.groups[-1]
        axes = list(arm_indices(group))
        start = np.asarray(env.runtime.snapshot().q)[axes]
        trial("cancel", path_between(start, start + offset[axes], group), cancel=True)
        current = np.asarray(env.runtime.snapshot().q)[axes]
        trial("reverse", path_between(current, start, group))
        env.reset()
        while env.plant.time < .5:
            env.loop.tick()
            if np.max(np.abs(np.asarray(env.runtime.snapshot().q)[:14] - baseline[:14])) > .01:
                raise RuntimeError("arm drift after reset")
    print("TRAJECTORY_SERVO_J_PASS", report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), default="mujoco")
    parser.add_argument("--groups", type=int, choices=(0, 1, 2), nargs="+", default=[0, 1, 2])
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--out", type=Path, default=Path("results/trajectory-servo-j"))
    args = parser.parse_args()
    if args.repeat < 1 or len(set(args.groups)) != len(args.groups):
        parser.error("use a positive repeat count and distinct groups")
    args.out.mkdir(parents=True, exist_ok=True)
    plant = create_plant(args.backend, model="dach")
    try:
        acceleration = "KVM" if os.getenv("USE_KVM") == "1" else "HVF" if os.getenv("USE_HVF") == "1" else "TCG"
        print(plant.engine, plant.version, "firmware 2.8.7", acceleration, args.out, flush=True)
        with VMPool() as pool, pool.acquire(plant) as env:
            run(env, args)
    finally:
        plant.close()


if __name__ == "__main__":
    main()

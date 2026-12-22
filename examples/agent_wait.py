"""Keep a single V2.8.7 session moving through simulated model latency."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
from threading import Event
import time

import numpy as np

from tron2_sim import VMPool
from tron2_sim.backends import create_plant
from tron2_sim.trajectory import JointTrajectory


def wait_and_move(env, wait_s, executor, record):
    runtime = env.runtime
    runtime.hold()
    before = runtime.snapshot()
    record.update(episode_id=before.episode_id, before=runtime.health().to_dict(),
                  command_start=before.command_seq, wait_s=wait_s)
    start_q = np.asarray(before.q[:14])
    drift = 0.
    started = time.monotonic()
    # The mock model waits on its own thread. The host remains responsible
    # for every physics tick, even while awaiting a result from the model.
    stop = Event()
    model = executor.submit(stop.wait, wait_s)
    try:
        while not model.done():
            env.loop.tick()
            q = runtime.snapshot().q[:14]
            drift = max(drift, float(np.max(np.abs(q - start_q))))
        model.result()
    finally:
        stop.set()
        after = runtime.snapshot()
        record.update(wall_s=time.monotonic() - started, sim_s=after.sim_time_s - before.sim_time_s,
                      command_end=after.command_seq, hold_drift_rad=drift, after=runtime.health().to_dict())
    if after.episode_id != before.episode_id or after.command_seq <= before.command_seq or record["sim_s"] <= 0:
        raise RuntimeError("feedback did not advance in the same episode")
    if drift > .01:
        raise RuntimeError(f"arm drift while waiting: {drift} rad")

    # Return to the start pose after each short excursion so all delays test
    # the same motion and no joint drifts toward its limit across repetitions.
    q = np.asarray(after.q[:14])
    path = np.tile(q, (5, 1))
    path[:, [3, 10]] -= np.array([0., .45, 1., .55, 0.])[:, None] * [.07, .06]
    trajectory = JointTrajectory(path, [0., .25, .60, .92, 1.20])
    handle = runtime.submit_trajectory(trajectory, observed=after)
    excursion = np.zeros(2)
    while not handle.done():
        env.loop.tick()
        delta = np.asarray(runtime.snapshot().q[:14]) - q
        excursion = np.maximum(excursion, -delta[[3, 10]])
    result = handle.result()
    record.update(motion=result.to_dict(), elbow_excursions_rad=excursion.tolist())
    if not result.reached or result.episode_id != before.episode_id or np.min(excursion) <= .025:
        raise RuntimeError(f"post-wait motion failed: {result.status} {result.reason}")
    if env.plant.warning_count:
        raise RuntimeError("physics warning")


def run(plant, args):
    attempts = passed = 0
    planned = len(args.wait_s) * args.repeat
    try:
        with (VMPool() as pool, pool.acquire(plant) as env, ThreadPoolExecutor(1) as executor,
              (args.out / "episodes.jsonl").open("w") as log):
            while plant.time < .5:
                env.loop.tick()
            for seconds in args.wait_s:
                for i in range(args.repeat):
                    record = dict(repeat=i + 1, wait_s=seconds, status="failed")
                    attempts += 1
                    try:
                        wait_and_move(env, seconds, executor, record)
                        record.update(status="passed")
                        passed += 1
                    except Exception as exc:
                        record.update(error=f"{type(exc).__name__}: {exc}")
                        raise
                    finally:
                        log.write(json.dumps(record, allow_nan=False) + "\n")
                        log.flush()
                        print(attempts, seconds, record["status"], "drift_rad", record.get("hold_drift_rad"),
                              record.get("error", ""), flush=True)
    finally:
        summary = dict(engine=plant.engine, version=plant.version, firmware="2.8.7", model=plant.variant,
                       planned=planned, attempted=attempts, passed=passed, failed=attempts - passed,
                       skipped=planned - attempts)
        (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("AGENT_WAIT_PASS", args.out / "episodes.jsonl", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), default="mujoco")
    parser.add_argument("--wait-s", type=float, nargs="+", default=[.1, 1., 2., 5., 15., 30.])
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--out", type=Path, default=Path("results/agent-wait"))
    args = parser.parse_args()
    if args.repeat < 1 or any(not math.isfinite(s) or s <= 0 for s in args.wait_s):
        parser.error("positive wait times and repeat count required")
    args.out.mkdir(parents=True, exist_ok=True)
    plant = create_plant(args.backend, model="dach")
    try:
        acceleration = "KVM" if os.getenv("USE_KVM") == "1" else "HVF" if os.getenv("USE_HVF") == "1" else "TCG"
        print(plant.engine, plant.version, "firmware 2.8.7", acceleration, args.out, flush=True)
        run(plant, args)
    finally:
        plant.close()


if __name__ == "__main__":
    main()

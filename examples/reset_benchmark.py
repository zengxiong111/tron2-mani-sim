"""Alternate default/A/B/default arm activations on one resident V2.8.7 guest."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import time

import numpy as np

from tron2_sim import VMPool
from tron2_sim.backends import create_plant
from tron2_sim.reset import ResetSpec


def poses():
    default = np.zeros(16)
    default[[3, 10]] = [-.065, -.050]
    a, b = default.copy(), default.copy()
    a[[3, 10, 6, 13]] = [-.15, -.18, .03, -.02]
    b[[3, 10, 6, 13]] = [-.22, -.14, -.025, .035]
    return (("default", default), ("A", a), ("B", b), ("default", default))


def check(env, expected, record):
    first = env.runtime.snapshot()
    ref = np.array(env.initial_command.positions[:14])
    error = float(np.max(np.abs(first.q - expected)))
    ref_error = float(np.max(np.abs(ref - first.q[:14])))
    record.update(episode_id=first.episode_id, step_id=first.step_id, sim_time_s=first.sim_time_s,
                  measured_q=first.q, initial_reference_q=ref.tolist(), error_rad=error,
                  reference_error_rad=ref_error)
    if first.step_id != 0 or first.sim_time_s != 0 or env.loop.steps != 0:
        raise RuntimeError("physics advanced during activation")
    if not (error <= 1e-5 and ref_error <= .002):
        raise RuntimeError("initial measurement or controller reference outside tolerance")


def run(plant, args):
    durations = []
    passed = 0
    ids = set()
    with (VMPool() as pool, ExitStack() as lease,
          (args.out / "episodes.jsonl").open("w") as log):
        env = None
        for cycle in range(args.repeat):
            for label, q in poses():
                index = len(durations) + 1
                spec = None if label == "default" else ResetSpec(arm_q=q[:14], seed=index)
                record = dict(index=index, cycle=cycle + 1, pose=label, expected_q=q.tolist(),
                              seed=None if spec is None else spec.seed, status="failed")
                start = time.monotonic()
                try:
                    if env is None:
                        env = lease.enter_context(pool.acquire(plant, initial=spec))
                    elif spec is None:
                        env.reset()
                    else:
                        env.reset(initial=spec)
                    check(env, q, record)
                    if record["episode_id"] in ids:
                        raise RuntimeError("episode_id reused")
                    ids.add(record["episode_id"])
                    record.update(status="passed")
                    passed += 1
                except Exception as exc:
                    record.update(error=f"{type(exc).__name__}: {exc}")
                    # Release the failed lease. Never retry under the same index.
                    env = None
                    lease.close()
                finally:
                    durations.append(time.monotonic() - start)
                    record["wall_s"] = durations[-1]
                    log.write(json.dumps(record, allow_nan=False) + "\n")
                    log.flush()
                    print(index, label, record["status"], round(record["wall_s"], 3),
                          record.get("error", ""), flush=True)

    report = dict(engine=plant.engine, version=plant.version, firmware="2.8.7", model=plant.variant,
                  attempts=len(durations), passed=passed, failed=len(durations) - passed, boots=pool.boots,
                  p50_s=float(np.median(durations)), p95_s=float(np.percentile(durations, 95)),
                  p99_s=float(np.percentile(durations, 99)), max_s=max(durations))
    (args.out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report), flush=True)
    if report["failed"]:
        raise RuntimeError("reset acceptance failed, see episodes.jsonl")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), default="mujoco")
    parser.add_argument("--repeat", type=int, default=25, help="cycles of four activations")
    parser.add_argument("--out", type=Path, default=Path("results/reset-benchmark"))
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("repeat must be positive")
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

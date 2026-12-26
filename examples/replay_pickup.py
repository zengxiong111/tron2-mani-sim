"""Replay one settled, randomized pickup with fresh V2.8.7 sessions on a resident VM."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from tron2_sim import HostTiming, MuJoCoInitialState, VMPool
from tron2_sim.standby import StandbyReset
from .tron2_pickup import PickupFailure, build_scene, run


def prepare(adapter, seed):
    m, d = adapter.model, adapter.data
    rng = np.random.default_rng(seed)
    # Randomize once per group. The target remains inside the open pad gap.
    target = m.body("target")
    scale = rng.uniform(.9, 1.1)
    target.mass[:] *= scale
    target.inertia[:] *= scale
    m.geom("target").friction[0] = rng.uniform(.9, 1.2)
    m.light_diffuse[:] *= rng.uniform(.8, 1.1)
    m.cam_fovy[m.camera("d455_depth").id] += rng.uniform(-.5, .5)
    mj.mj_setConst(m, mj.MjData(m))
    d.joint("target").qpos[:2] += rng.uniform(-.001, .001, 2)
    d.joint("distractor").qpos[:2] += rng.uniform(-.015, .015, 2)
    # The robot is held at its exact stationary reset pose while objects settle.
    first_object = m.joint("target")
    nq, nv = int(first_object.qposadr[0]), int(first_object.dofadr[0])
    q = d.qpos[:nq].copy()
    for _ in range(HostTiming().steps_for(.4)):
        mj.mj_step(m, d)
        d.qpos[:nq] = q
        d.qvel[:nv] = 0.
    mj.mj_forward(m, d)
    if d.warning.number.any():
        raise RuntimeError("physics_unstable")
    return MuJoCoInitialState.capture(m, d, metadata=dict(
        seed=seed, asset="DACH_TRON2A+parallel-jaw", firmware="2.8.7", simulator=mj.__version__,
        control="ServoJ", instruction="Lift the orange block by 10 cm", target="target",
        gripper="open", settle_s=.4, noise="off", timing_dt=m.opt.timestep))


def percentiles(samples):
    if not samples:
        return None
    p50, p95 = np.percentile(samples, [50, 95])
    return dict(count=len(samples), p50_s=float(p50), p95_s=float(p95), below_2s=int(sum(s < 2 for s in samples)))


def compare(reference, trace):
    # Match the same simulation ticks up to the end of the common lift interval.
    # Different inference durations and release times are deliberately excluded.
    pairs = [(a, b) for a, b in zip(reference, trace) if a["step"] == b["step"] and a["sim_s"] <= 3.2]
    if not pairs:
        raise RuntimeError("no overlapping motion samples")
    arms = np.array([np.subtract(a["q"][:14], b["q"][:14]) for a, b in pairs])
    obj = np.array([np.subtract(a["object_pose"][:3], b["object_pose"][:3]) for a, b in pairs])
    return dict(samples=len(pairs), max_arm_rad=float(abs(arms).max()), rms_arm_rad=float(np.mean(arms**2)**.5),
                max_object_m=float(np.linalg.norm(obj, axis=1).max()))


def benchmark(out, *, seed=42, repeat=8, mode="realtime", varied=True, standby=False):
    out.mkdir(parents=True, exist_ok=True)
    adapter = build_scene()
    initial = prepare(adapter, seed)
    (out / "initial.json").write_text(json.dumps(initial.to_dict(), allow_nan=False) + "\n")
    initial = MuJoCoInitialState.from_dict(json.loads((out / "initial.json").read_text()))
    plan = [("fixed", .5)] * repeat
    if varied:
        plan.extend(("varied", (.5, 5., 15.)[i % 3]) for i in range(repeat))
    ids, records, reference = set(), [], None
    t0 = time.monotonic()
    with VMPool(2 if standby else 1) as pool, ExitStack() as stack, (out / "episodes.jsonl").open("w") as log:
        if standby:
            pair = stack.enter_context(StandbyReset(pool, adapter, initial))
            session = None
        else:
            session = stack.enter_context(pool.attach(adapter))
        boot = time.monotonic() - t0
        for i, (group, delay) in enumerate(plan):
            record = dict(rollout_id=i, group=group, delay_s=delay, initial_state_id=initial.initial_state_id,
                          mode=mode, status="invalid")
            boots = pool.boots
            try:
                handoff = (pair.reset if i else pair.start) if standby else None
                run(adapter, session, HostTiming(mode), delay, record, initial=initial, handoff=handoff)
                if record["episode_id"] in ids:
                    raise RuntimeError("controller generation reused")
                ids.add(record["episode_id"])
                reference = reference or record["trace"]
                record["comparison"] = compare(reference, record["trace"])
            except PickupFailure as exc:
                record.update(status=str(exc), reward=0)
            except Exception as exc:
                record.update(status="invalid", error=f"{type(exc).__name__}: {exc}", reward=None)
            finally:
                record["warm"] = i > 0 and pool.boots == boots
                trace = record.pop("trace", [])
                record["trace_file"] = f"trace-{i:02d}.json"
                (out / record["trace_file"]).write_text(json.dumps(trace, allow_nan=False) + "\n")
                log.write(json.dumps(record, allow_nan=False) + "\n")
                log.flush()
                records.append(record)
                print(i, group, delay, record["status"], record.get("reset_s"), record.get("error", ""), flush=True)
    warm = [r for r in records if r["warm"] and "ready_with_settle_s" in r]
    summary = dict(standby=standby, initial_state_id=initial.initial_state_id, mode=mode, vm_boot_s=boot, vm_boots=pool.boots,
                   first_activation_s=records[0].get("reset_s"),
                   background_activation=percentiles([r["background_s"] for r in warm if "background_s" in r]),
                   warm_reset=percentiles([r["reset_s"] for r in warm]),
                   warm_with_settle=percentiles([r["ready_with_settle_s"] for r in warm]),
                   invalid=sum(r["status"] == "invalid" for r in records), groups={})
    for group in sorted({r["group"] for r in records}):
        rows = [r for r in records if r["group"] == group]
        valid = [r for r in rows if r["status"] != "invalid"]
        measured = [r for r in valid if "comparison" in r]
        summary["groups"][group] = dict(
            attempts=len(rows), valid=len(valid), rewards=[r.get("reward") for r in rows],
            max_initial_error=max((max(r["errors"].values()) for r in valid), default=None),
            max_arm_rad=max((r["comparison"]["max_arm_rad"] for r in measured), default=None),
            max_object_m=max((r["comparison"]["max_object_m"] for r in measured), default=None),
            rise_m=[r.get("rise_m") for r in valid])
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/p1/replay"))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--repeat", type=int, default=8)
    parser.add_argument("--mode", choices=("realtime", "continuous"), default="realtime")
    parser.add_argument("--standby", action="store_true", help="overlap a second VM with current rollout")
    parser.add_argument("--fixed-only", action="store_true")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("expected positive repeat")
    result = benchmark(args.out, seed=args.seed, repeat=args.repeat, mode=args.mode, varied=not args.fixed_only,
                       standby=args.standby)
    print(json.dumps(result, allow_nan=False))
    if result["invalid"]:
        raise SystemExit(1)

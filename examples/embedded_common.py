"""One host-owned manipulation scene and one scripted controller acceptance test."""

import argparse
import json
import os
from pathlib import Path
import time
from xml.etree import ElementTree as ET

import numpy as np

from tron2_sim import NAMES, VMPool
from tron2_sim.backends import MODEL_XML
from tron2_sim.reset import ResetSpec
from tron2_sim.trajectory import JointTrajectory


FINGERS = ("finger_L", "finger_R")
FINGER_TAU = np.array([0.01, -0.01])
MARKER = np.array([1.25, 0.25, 0.15])


def arguments(backend):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results") / ("embedded-" + backend))
    parser.add_argument("--fixed-head", action="store_true",
                        help="weld the two head joints at zero in the host model")
    parser.add_argument("--xml", type=Path, default=MODEL_XML["dach"])
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    return args


def weld_head(root):
    """Use the zero-pose link transforms and remove both head DOFs and their inputs."""
    for parent in root.iter():
        for child in list(parent):
            if ((child.tag == "joint" and child.get("name") in NAMES[14:])
                    or child.get("joint") in NAMES[14:]):
                parent.remove(child)


def add_fingers(root):
    """Add two small independent slide drives as host-owned gripper DOFs.

    These drives let the host check that external controls survive each step.
    """
    for side, name in zip(("L", "R"), FINGERS):
        wrist = root.find(f".//body[@name='wrist_roll_{side}_Link']")
        body = ET.SubElement(wrist, "body", name=name + "_body", pos="-0.0317 0 -0.13")
        ET.SubElement(body, "inertial", pos="0 0 0", mass="0.002", diaginertia="1e-6 1e-6 1e-6")
        ET.SubElement(body, "joint", name=name, type="slide", axis="1 0 0",
                      range="-0.02 0.02", stiffness="4", damping="0.2")
        ET.SubElement(body, "geom", type="box", size="0.004 0.005 0.012", contype="0", conaffinity="0")
        ET.SubElement(root.find("actuator"), "motor", name=name + "_motor", joint=name,
                      ctrllimited="true", ctrlrange="-1 1", gear="1")


def _path(frame, group, delta):
    start = np.array(frame.q[:7 if group == 0 else 14])
    end = start.copy()
    end[3] += delta
    if group == 2:
        end[10] += delta * 0.8
    q = np.linspace(start, end, 5)
    return JointTrajectory(q, [0., 0.25, 0.6, 0.85, 1.2], target_group=group)


def run(host, out):
    adapter = host.adapter
    accel = "kvm" if os.getenv("USE_KVM") == "1" else "hvf" if os.getenv("USE_HVF") == "1" else "tcg"
    print(host.engine, host.version, accel, out, flush=True)
    log = dict(engine=host.engine, version=host.version, acceleration=accel,
               fixed_head=adapter.fixed_head, controlled=adapter.controlled_names, indices=adapter.indices.tolist(),
               actions=[], snapshots=[], status="failed")

    def check_world():
        np.testing.assert_allclose(host.marker(), MARKER, atol=1e-6)
        np.testing.assert_allclose(host.gripper_efforts(), FINGER_TAU, atol=1e-6)

    def begin(elbows, seed):
        nonlocal deadline
        q = np.zeros(14)
        q[[3, 10]] = elbows
        t = host.time
        session.begin_episode(initial=ResetSpec(arm_q=q, seed=seed))
        frame = session.runtime.snapshot()
        if frame.step_id or host.time != t:
            raise RuntimeError("activation advanced the host world")
        np.testing.assert_allclose(frame.q[:14], q, rtol=0, atol=1e-5)
        check_world()
        log["snapshots"].append(frame.to_dict())
        deadline = time.monotonic()

    def step():
        nonlocal deadline
        # The benchmark owns both the pacing and the only step of this world.
        delay = deadline - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        deadline = max(deadline + adapter.dt, time.monotonic())
        host.control_fingers()
        session.before_step(sim_time_s=host.time)
        host.step()
        frame = session.after_step(sim_time_s=host.time)
        if adapter.fixed_head is not None and frame.q[14:] != adapter.fixed_head:
            raise RuntimeError("fixed head feedback changed")
        return frame

    def record(handle, expected):
        result = handle.result()
        log["actions"].append(result.to_dict())
        if result.status != expected:
            raise RuntimeError(f"expected {expected}, got {result.status}: {result.reason}")

    def move(group, delta):
        frame = session.runtime.snapshot()
        handle = session.runtime.submit_trajectory(_path(frame, group, delta), observed=frame)
        initial_right = np.asarray(frame.q[7:14])
        drift = 0.
        while not handle.done():
            current = step()
            if group == 0:
                drift = max(drift, float(np.max(np.abs(current.q[7:14] - initial_right))))
        record(handle, "reached")
        log["snapshots"].append(session.runtime.snapshot().to_dict())
        if group == 0:
            log["right_drift_rad"] = drift
            if drift > 0.01:
                raise RuntimeError(f"inactive arm drifted by {drift} rad")
        check_world()

    deadline = 0.
    try:
        host.control_fingers()
        check_world()
        with VMPool() as pool, pool.attach(adapter) as session:
            begin((-0.10, -0.08), 42)
            move(0, -0.06)

            before = session.runtime.snapshot()
            start = time.monotonic()
            while time.monotonic() - start < 5:
                step()
            after = session.runtime.snapshot()
            log["wait"] = dict(wall_s=time.monotonic() - start, sim_s=after.sim_time_s - before.sim_time_s,
                               command_delta=after.command_seq - before.command_seq)
            if (after.episode_id != before.episode_id or after.command_seq <= before.command_seq
                    or after.sim_time_s <= before.sim_time_s):
                raise RuntimeError("feedback did not progress during inference")
            move(2, -0.05)

            old = session.runtime.snapshot()
            interrupted = session.runtime.submit_trajectory(_path(old, 2, 0.06), observed=old)
            while session.runtime.snapshot().sim_time_s - old.sim_time_s < 0.6:
                step()
            session.end_episode()
            record(interrupted, "reset")
            begin((-0.14, -0.12), 43)
            try:
                session.runtime.submit_trajectory(_path(old, 2, 0.06), observed=old)
            except RuntimeError as exc:
                if "STALE_OBSERVATION" not in str(exc):
                    raise
                log["old_request"] = str(exc)
            else:
                raise RuntimeError("previous episode's request crossed reset")
            move(2, 0.04)
            session.end_episode()

        check_world()
        t = host.time
        for _ in range(100):
            host.control_fingers()
            host.step()
        check_world()
        np.testing.assert_allclose(host.time - t, 100 * adapter.dt, atol=1e-6)
        log.update(status="passed", host_steps=host.steps, post_release_steps=100)
        print("EMBEDDED_PASS", out / "result.json", flush=True)
    except Exception as exc:
        log["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        (out / "result.json").write_text(json.dumps(log, indent=2, allow_nan=False) + "\n")

"""One batched MuJoCo DACH world with real isolated stock guests. No rendering."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import time
from unittest.mock import patch
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from tron2_sim import JointState, MuJoCoAdapter, NAMES, ResetSpec, VMPool
from tron2_sim.backends import MODEL_XML
from tron2_sim.shared_world import SharedWorld


def _prefix(tree, prefix):
    out = deepcopy(tree)
    for element in out.iter():
        for attr in ("name", "joint"):
            if element.get(attr):
                element.set(attr, prefix + element.get(attr))
    return out


class Batch:
    """Share the mesh asset table and gather/scatter once per physics frame."""

    def __init__(self, size):
        xml = MODEL_XML["dach"]
        root = ET.parse(xml).getroot()
        root.find("compiler").set("meshdir", str((xml.parent / "../meshes").resolve()))
        world, motors = root.find("worldbody"), root.find("actuator")
        base = world.find("body[@name='base_Link']")
        base.remove(base.find("joint[@type='free']"))
        original = list(motors)
        world.clear()
        motors.clear()
        root.remove(root.find("sensor"))
        contact = ET.SubElement(root, "contact")
        self.env_ids = tuple(range(size))
        for i in self.env_ids:
            prefix = f"row{i}_"
            robot = _prefix(base, prefix)
            robot.set("pos", f"{i * 2.5} 0 1.21")
            world.append(robot)
            for side in ("L", "R"):
                ET.SubElement(contact, "exclude", body1=prefix+"base_Link",
                              body2=f"{prefix}proximal_pitch_{side}_Link")
            for motor in original:
                motors.append(_prefix(motor, prefix))
        self.model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.data = mj.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.rows = [MuJoCoAdapter(self.model, self.data, name_map={n: f"row{i}_{n}" for n in NAMES})
                     for i in self.env_ids]
        self.qi, self.vi, self.act = [np.stack([getattr(r, name) for r in self.rows])
                                      for name in ("qi", "vi", "act")]
        self.initials = {}
        for i in self.env_ids:
            q = np.zeros(14)
            q[[3, 10]] = [-.065 - i * .002, -.05]
            self.initials[i] = ResetSpec(q)
        self.writes = 0

    def for_env(self, i):
        return self.rows[i]

    def read_states(self, *, sim_time_s):
        d = self.data
        return tuple(JointState(*row) for row in zip(d.qpos[self.qi], d.qvel[self.vi],
                                                     d.qacc[self.vi], d.qfrc_actuator[self.vi]))

    def write_efforts(self, tau, *, sim_time_s):
        self.data.ctrl[self.act] = tau
        self.writes += 1

    def tick(self, world):
        d = self.data
        world.before_step(sim_time_s=d.time)
        mj.mj_step(self.model, d)
        if d.warning.number.any():
            raise RuntimeError("physics_unstable")
        for i in world.inactive_ids:
            self.rows[i].set_initial_state(self.initials[i])
        world.after_step(sim_time_s=d.time)


def measure(size, report, *, boot_parallelism=2, inject_timeout=False):
    scene = Batch(size)
    start = time.monotonic()
    with VMPool(size, boot_parallelism=boot_parallelism) as pool, SharedWorld(pool, scene) as world:
        report["boot_s"] = time.monotonic() - start
        world.begin(initials=scene.initials)
        deadline = time.monotonic()

        def advance(count=0):
            nonlocal deadline
            end = time.monotonic() + 60
            while world.inactive_ids or count > 0:
                if time.monotonic() > end:
                    raise TimeoutError("activation timeout")
                if any(row["state"] == "fault" for row in world.status().values()):
                    raise RuntimeError("controller fault")
                remaining = deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                deadline = max(time.monotonic(), deadline + scene.dt)
                scene.tick(world)
                count -= 1

        try:
            advance()
            advance(50)
            t = time.monotonic()
            sim = scene.data.time
            start_status = world.status()
            advance(500)
            report["wall_s"] = time.monotonic() - t
            report["rtf"] = (scene.data.time - sim) / report["wall_s"]
            before = report["before_reset"] = world.status()
            report["exchange_hz"] = [(before[i]["exchanges"] - start_status[i]["exchanges"])
                                     / report["wall_s"] for i in scene.env_ids]
            report["max_arm_drift_rad"] = max(float(np.max(np.abs(
                np.subtract(world.runtime(i).snapshot().q[:14], scene.initials[i].arm_q)))) for i in scene.env_ids)
            world.reset(0, initial=scene.initials[0])
            advance()
            advance(20)
            after = world.status()
            report["reset_isolated"] = (
                after[0]["episode_id"] != before[0]["episode_id"]
                and all(after[i]["episode_id"] == before[i]["episode_id"]
                        and after[i]["exchanges"] > before[i]["exchanges"]
                        and after[i]["steps"] > before[i]["steps"] for i in scene.env_ids[1:]))
            if not report["reset_isolated"] or report["max_arm_drift_rad"] > .01 or min(report["exchange_hz"]) <= 0:
                raise RuntimeError("shared scene acceptance failed")
            if inject_timeout:
                # Delay only the selected VM's next real socket call. The other
                # leases continue exchanging actual V2.8.7 motor feedback.
                slow = world._rows[1].bridge
                exchange = slow.exchange

                def delayed(state):
                    time.sleep(.35)
                    return exchange(state)

                healthy = world.runtime(0)
                start_step = healthy.snapshot().step_id
                with patch.object(slow, "exchange", delayed):
                    limit = time.monotonic() + 2.
                    while not world.inactive_ids and time.monotonic() < limit:
                        scene.tick(world)
                        time.sleep(.0005)
                report["injected"] = world.status()
                report["healthy_steps_during_stall"] = healthy.snapshot().step_id - start_step
                if (world.inactive_ids != (1,) or report["healthy_steps_during_stall"] <= 0
                        or not report["injected"][1]["error"]):
                    raise RuntimeError("failed to isolate injected timeout")
                world.reset(1, initial=scene.initials[1])
                advance()
                advance(20)
                if world.runtime(0) is not healthy or world.status()[1]["generation"] != 2:
                    raise RuntimeError("failed to independently recover delayed guest")
            report["passed"] = True
        finally:
            report.update(status=world.status(), steps=round(scene.data.time/scene.dt), writes=scene.writes)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", type=int, nargs="+", default=[4])
    parser.add_argument("--inject-timeout", action="store_true")
    parser.add_argument("--out", type=Path, default=Path("results/p1/shared-mujoco"))
    parser.add_argument("--boot-parallelism", type=int, default=2)
    args = parser.parse_args()
    if min(args.sizes) < 2:
        parser.error("at least two guests required")
    args.out.mkdir(parents=True, exist_ok=True)
    failed = False
    for size in args.sizes:
        record = dict(size=size, passed=False, backend="MuJoCo", version=mj.__version__, firmware="2.8.7")
        try:
            measure(size, record, boot_parallelism=args.boot_parallelism, inject_timeout=args.inject_timeout)
        except Exception as exc:
            record.update(passed=False, error=f"{type(exc).__name__}: {exc}")
            failed = True
        (args.out / f"world-{size}.json").write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
        print(size, record["passed"], record.get("rtf"), record.get("error"), flush=True)
    if failed:
        raise SystemExit(1)

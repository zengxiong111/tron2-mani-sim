"""Stock V2.8.7 ServoJ, a contact gripper and two free objects in a single host world."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import json
from pathlib import Path
import time
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from tron2_sim import JointTrajectory, MuJoCoAdapter, ResetSpec, VMPool
from tron2_sim.backends import MODEL_XML
from tron2_sim.gripper import MuJoCoParallelGripper, add_parallel_gripper
from tron2_sim.initial_state import MuJoCoInitialState
from tron2_sim.observation import MuJoCoRGBD, add_wrist_cameras
from tron2_sim.reset import arm_limits
from tron2_sim.timing import HostTiming


class PickupFailure(RuntimeError):
    """An observed task failure, distinct from a controller or physics outage."""


def pose(roll):
    # Counter-rotate the wrist so the two fingers stay vertical along the arc.
    return [0., roll, 0., -.18, 0., .18, -roll]


def build_scene(xml=MODEL_XML["dach"], *, obstruction=False, cameras=False):
    root = ET.parse(xml).getroot()
    compiler = root.find("compiler")
    compiler.set("meshdir", str((xml.parent / compiler.get("meshdir", ".")).resolve()))
    world = root.find("worldbody")
    base = world.find("body[@name='base_Link']")
    base.remove(base.find("joint[@type='free']"))
    # Welding the floating base changes MuJoCo's parent-child collision filter.
    # Retain the stock exclusion for the two overlapping shoulder sockets.
    contact = ET.SubElement(root, "contact")
    for side in ("L", "R"):
        ET.SubElement(contact, "exclude", body1="base_Link", body2=f"proximal_pitch_{side}_Link")
    wrist = base.find(".//body[@name='wrist_roll_L_Link']")
    wrist.remove(wrist.find("body[@name='grasper_L_Link']"))
    add_parallel_gripper(root, wrist, pos="-.0317 0 -.0812")
    wrist.find("body[@name='grip']/geom").set("mass", ".44")  # retain stock .53 kg hand mass
    if cameras:
        add_wrist_cameras(root)
        right = base.find(".//body[@name='grasper_R_Link']")
        ET.SubElement(right, "site", name="right_tcp", pos="0 0 -.045", size=".002")
    # Fixed fixture in the DACH base frame. At roll=.23 the open pads straddle
    # the target with clearance above the tabletop. Both objects are unrestrained.
    ET.SubElement(world, "geom", type="box", name="table", size=".18 .28 .02",
                  pos=".043093 .45 .51584", margin="0", rgba=".38 .35 .32 1")
    for name, x, color in (("target", .043093, ".88 .27 .1 1"), ("distractor", .16, ".1 .56 .71 1")):
        body = ET.SubElement(world, "body", name=name, pos=f"{x} .301994 .55784")
        ET.SubElement(body, "freejoint", name=name)
        ET.SubElement(body, "geom", type="box", name=name, size=".022 .022 .022",
                      margin="0", mass=".09", solref=".003 1", rgba=color)
    if obstruction:
        # An unanticipated, transient obstacle comes into the path only after
        # preflight. It meets the palm above the target, then withdraws.
        guard = ET.SubElement(world, "body", name="guard", mocap="true", pos="2 2 2")
        ET.SubElement(guard, "geom", name="guard", type="box", size=".045 .012 .010",
                      margin="0", solref=".04 1", solimp=".2 .4 .005", rgba=".9 .1 .05 1")
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    adapter = MuJoCoAdapter(model, data)
    adapter.joint_limits, adapter.velocity_limits = arm_limits(adapter.joint_limits, xml)
    adapter.set_initial_state(ResetSpec(pose(.23) + [0., 0., 0., -.1, 0., 0., 0.]))
    mj.mj_forward(model, data)
    return adapter


def run(adapter, session, timing, delay, log, *, initial, obstruct=False, handoff=None, rig=None):
    from tron2_sim.path_validation import MuJoCoCollisionCheck, PathValidator

    m, d = adapter.model, adapter.data
    grip = MuJoCoParallelGripper(m, d)
    reset_at = time.monotonic()
    if handoff is None:
        log["errors"] = initial.activate(session, clear=(grip.reset,))
        log["reset_s"] = time.monotonic() - reset_at
    else:
        session, stats = handoff(clear=(grip.reset,))
        log.update(stats)
    rt = session.runtime
    log["first"] = rt.snapshot().to_dict()
    deadline = time.monotonic()
    log.update(episode_id=rt.episode_id, status="failed", actions=[], trace=[])

    pending = None
    if rig is not None:
        log["rgbd"] = dict(captures=[], skipped=0)

    def capture(frame):
        nonlocal pending
        if pending is not None:
            if not pending.done():
                log["rgbd"]["skipped"] += 1
                return
            obs = pending.result()
            if obs.episode_id != rt.episode_id:
                raise RuntimeError("stale RGB-D exposure")
            sample = dict(step=obs.step_id, sim_s=obs.sim_time_s,
                          valid_pixels={k: int(np.isfinite(v.depth_m).sum()) for k, v in obs.cameras.items()})
            log["rgbd"]["captures"].append(sample)
        # Right grasper is fixed in this rig and has no encoder.
        pending = rig.try_capture(d, episode_id=rt.episode_id, step_id=frame.step_id,
                                  left_gripper=grip.get_state(), right_gripper={})

    def scene():
        return dict(tcp=d.site("grip_tcp").xpos.tolist(), gripper=grip.get_state(),
                    contact=grip.get_contact(), object_pose=d.joint("target").qpos.tolist(),
                    distractor_pose=d.joint("distractor").qpos.tolist())

    def step():
        nonlocal deadline
        if timing.mode == "realtime" or rt.health().active_action_id is not None:
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            deadline = max(deadline + timing.dt, time.monotonic())
        session.before_step(sim_time_s=d.time)
        mj.mj_step(m, d)
        mj.mj_forward(m, d)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise RuntimeError("physics_unstable")
        grip.update()
        frame = session.after_step(sim_time_s=d.time)
        if rig is not None and timing.due(frame.step_id, render=True):
            capture(frame)
        if timing.due(frame.step_id):
            log["trace"].append(dict(step=frame.step_id, sim_s=frame.sim_time_s,
                                     q=frame.q, command_age_ms=rt.health().command_age_ms, **scene()))
        return frame

    def settle(duration):
        for _ in range(timing.steps_for(duration)):
            step()

    def move(roll, *, inject=False, retreat_from=None):
        frame = rt.snapshot()
        path = JointTrajectory.rest_to_rest(frame.q[:7], pose(roll), 2., target_group=0)
        check.update_scene(d)
        validator = PathValidator(check)
        handle = rt.submit_trajectory(path, observed=frame, path_validator=validator,
                                      require_path_validator=True, retreat_from=retreat_from,
                                      acceleration_limits=np.full(7, 3.), jerk_limits=np.full(7, 10.))
        expect_stop = inject
        if inject:
            guard_id = m.geom("guard").id
            guard = d.mocap_pos[m.body("guard").mocapid[0]]
            guard[:] = (.043, .390, .624)
        while not handle.done():
            current = step()
            if inject:
                for index, contact in enumerate(d.contact):
                    if guard_id not in contact.geom:
                        continue
                    wrench = np.empty(6)
                    mj.mj_contactForce(m, d, index, wrench)
                    if wrench[0] > .1:
                        log["obstruction"] = dict(force_n=float(wrench[0]), step=current.step_id,
                                                  object_pose=scene()["object_pose"])
                        rt.report_blocked(handle.action_id, "guard contact")
                        guard[:] = (2., 2., 2.)
                        inject = False
                        break
        result = handle.result()
        log["actions"].append(result.to_dict())
        if not result.reached and not (expect_stop and result.diagnostics.get("stop_confirmed")):
            raise RuntimeError(f"motion failed: {result.status} {result.reason}")
        return result

    settle(.4)
    log["ready_with_settle_s"] = time.monotonic() - reset_at
    log["start"] = scene()
    grip.close()
    settle(.35)
    log["grasp"] = scene()
    if not grip.is_holding() or "target" not in grip.get_contact():
        raise PickupFailure("grasp_failed")
    check = MuJoCoCollisionCheck(m, d, obstacle_geoms=["table", "distractor", "target"]
                                  + (["guard"] if obstruct else []))
    check.attach("target", tool_body="grip", touch_geoms=["grip_a", "grip_b"],
                 support_tolerance_m={"table": .0005})
    log["retries"] = int(obstruct)
    if obstruct:
        stop = move(.82, inject=True)
        if stop.status != "blocked" or not stop.diagnostics["stop_confirmed"]:
            raise RuntimeError("stop unconfirmed")
        step()
        move(.23, retreat_from=stop.action_id)
    move(.82)
    with ThreadPoolExecutor(1) as executor:
        _, log["wait"] = timing.wait(rt, executor.submit(time.sleep, delay), step, scene=scene,
                                     timeout_s=delay + 5.)
    lifted = log["lift"] = scene()
    log["rise_m"] = lifted["object_pose"][2] - log["start"]["object_pose"][2]
    log["distractor_rise_m"] = lifted["distractor_pose"][2] - log["start"]["distractor_pose"][2]
    log["reward"] = int(log["rise_m"] >= .10 and log["distractor_rise_m"] < .10
                        and grip.is_holding() and "target" in grip.get_contact())
    grip.open()
    settle(.65)
    check.release(d)
    log["release"] = scene()
    if (grip.is_holding() or grip.get_state()["opening"] < .99
            or abs(d.joint("target").qpos[2] - log["start"]["object_pose"][2]) > .005):
        raise PickupFailure("release_failed")
    if rig is not None:
        log["rgbd"]["pending_at_end"] = pending is not None
        if not log["rgbd"]["captures"]:
            raise RuntimeError("missing synchronized exposure")
    log["status"] = "passed" if log["reward"] else "dropped"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/tron2-pickup"))
    parser.add_argument("--mode", choices=("realtime", "continuous"), default="realtime")
    parser.add_argument("--delay", type=float, default=.5)
    parser.add_argument("--rgbd", action="store_true", help="also capture three cameras on a separate GL process")
    parser.add_argument("--obstruct", action="store_true", help="introduce a transient physical obstacle and recover")
    args = parser.parse_args()
    if not np.isfinite(args.delay) or args.delay < 0:
        parser.error("expected a finite nonnegative delay")
    args.out.mkdir(parents=True, exist_ok=True)
    adapter = build_scene(obstruction=args.obstruct, cameras=args.rgbd)
    initial = MuJoCoInitialState.capture(adapter.model, adapter.data)
    log = dict(initial_state_id=initial.initial_state_id, mode=args.mode)
    try:
        renderer = (MuJoCoRGBD(adapter.model, tcp_sites=("grip_tcp", "right_tcp"), process=True)
                    if args.rgbd else nullcontext())
        with renderer as rig, VMPool() as pool, pool.attach(adapter) as session:
            run(adapter, session, HostTiming(args.mode), args.delay, log,
                initial=initial, obstruct=args.obstruct, rig=rig)
        if not log["reward"]:
            raise RuntimeError(log["status"])
        print("PICKUP_PASS", log["rise_m"], args.out)
    except PickupFailure as exc:
        log.update(status=str(exc), reward=0)
        raise
    except Exception as exc:
        log["error"] = str(exc)
        raise
    finally:
        (args.out / "episode.json").write_text(json.dumps(log, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()

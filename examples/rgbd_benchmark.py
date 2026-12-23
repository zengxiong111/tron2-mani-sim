"""Render one tabletop marker on DACH at rest and during dual-arm motion.

Run with python -m examples.rgbd_benchmark after preparing the DACH MJCF.
This tests simulated calibration and synchronization, using a short inertial
motion under gravity compensation. It needs no firmware or model inference.
"""

import argparse
import json
from pathlib import Path
import time
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from tron2_sim.adapters import MuJoCoAdapter
from tron2_sim.backends import MODEL_XML
from tron2_sim.gripper import MuJoCoParallelGripper, add_parallel_gripper
from tron2_sim.observation import MuJoCoRGBD, add_wrist_cameras
from tron2_sim.reset import ResetSpec


MARKER = np.array([.48, 0., .30])  # center of the visible top surface in m


def build_scene(xml=MODEL_XML["dach"]):
    root = ET.parse(xml).getroot()
    compiler = root.find("compiler")
    compiler.set("meshdir", str((xml.parent / compiler.get("meshdir", ".")).resolve()))
    world = root.find("worldbody")
    for body in world.findall("body[@mocap='true']"):
        world.remove(body)
    base = world.find("body[@name='base_Link']")
    base.remove(base.find("joint[@type='free']"))
    contact = ET.SubElement(root, "contact")
    for side, name in (("L", "left"), ("R", "right")):
        ET.SubElement(contact, "exclude", body1="base_Link", body2=f"proximal_pitch_{side}_Link")
        wrist = base.find(f".//body[@name='wrist_roll_{side}_Link']")
        wrist.remove(wrist.find(f"body[@name='grasper_{side}_Link']"))
        add_parallel_gripper(root, wrist, name=name, pos="-.0317 0 -.0812")
    add_wrist_cameras(root)
    ET.SubElement(world, "geom", type="box", size=".3 .4 .015", pos=".48 0 .2845", rgba=".42 .45 .48 1")
    ET.SubElement(world, "geom", name="marker", type="box", size=".024 .024 .0002",
                  pos=".48 0 .2998", rgba="1 0 1 1", contype="0", conaffinity="0")
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    adapter = MuJoCoAdapter(m, d)
    arm = [-.18, 0., 0., -.25, 0., .43, 0.]
    adapter.set_initial_state(ResetSpec(arm * 2, head_q=[1., 0.]))
    mj.mj_forward(m, d)
    return adapter


def detect_marker(frame):
    """Use RGB pixels only to find the marker. Ground truth is for scoring."""
    r, g, b = frame.rgb.astype(float).transpose(2, 0, 1)
    v, u = np.where((r > 80) & (b > 80) & (g < np.minimum(r, b) * .4))
    if len(u) < 8:
        raise RuntimeError(f"marker not visible ({len(u)} pixels)")
    uv = np.array([u.mean(), v.mean()])
    return frame.to_world(uv), len(u), uv


def measure(obs, truth, mount):
    row = dict(episode_id=obs.episode_id, step=obs.step_id, sim_time_s=obs.sim_time_s,
               q=obs.joint_positions.tolist(), dq=obs.joint_velocities.tolist(),
               q_error_rad=float(np.max(abs(obs.joint_positions - truth["q"]))),
               dq_error_rad_s=float(np.max(abs(obs.joint_velocities - truth["dq"]))),
               left_tcp=obs.left_tcp.tolist(), right_tcp=obs.right_tcp.tolist(),
               left_gripper=obs.left_gripper, right_gripper=obs.right_gripper, cameras={})
    for i, (name, frame) in enumerate(obs.cameras.items()):
        xyz, count, uv = detect_marker(frame)
        metrics = dict(K=frame.K.tolist(), T_world_camera=frame.T_world_camera.tolist(),
                       capture_time_s=frame.capture_time_s, skew_s=abs(frame.capture_time_s - truth["time"]),
                       marker_pixel=uv.tolist(), marker_pixels=count, marker_estimate_m=xyz.tolist(),
                       projection_error_px=float(np.linalg.norm(frame.to_pixel(MARKER) - uv)),
                       backprojection_error_m=float(np.linalg.norm(MARKER - xyz)))
        if i:
            tcp = (obs.left_tcp, obs.right_tcp)[i - 1]
            metrics["tcp_error_m"] = float(np.linalg.norm(tcp[:3, 3] - truth[name]))
            if name not in mount:
                # One static extrinsic calibration, then predict TCP from the
                # moving optical frame and compare to host FK at exposure.
                mount[name] = np.linalg.inv(frame.T_world_camera) @ tcp
            predicted = frame.T_world_camera @ mount[name]
            metrics["mount_error_m"] = float(np.linalg.norm(predicted[:3, 3] - truth[name]))
        row["cameras"][name] = metrics
    return row


def run(out, *, process=False):
    adapter = build_scene()
    model, data = adapter.model, adapter.data
    left = MuJoCoParallelGripper(model, data, name="left")
    right = MuJoCoParallelGripper(model, data, name="right")
    out.mkdir(parents=True, exist_ok=True)
    rows, mount = [], {}
    with MuJoCoRGBD(model, width=640, height=480, process=process) as rig:
        for index in range(6):
            truth = dict(time=data.time, q=data.qpos[adapter.qi], dq=data.qvel[adapter.vi],
                         d405_left=data.site("left_tcp").xpos.copy(), d405_right=data.site("right_tcp").xpos.copy())
            start = time.monotonic()
            future = rig.try_capture(data, episode_id=1, step_id=index * 40,
                                     left_gripper=left.get_state(), right_gripper=right.get_state())
            # While every image is in flight the host advances a full 25 Hz
            # observation interval. A stale/live transform will fail alignment.
            if index == 0:
                data.qvel[adapter.vi[[0, 7]]] = [-.6, .5]
                left.set_opening(.60)
                right.set_opening(.75)
            for _ in range(40):
                adapter.write_effort(data.qfrc_bias[adapter.vi])
                mj.mj_step(model, data)
                mj.mj_forward(model, data)
                left.update()
                right.update()
            obs = future.result(timeout=30)
            wall = time.monotonic() - start
            row = measure(obs, truth, mount)
            row.update(phase="moving" if index else "static", capture_and_step_wall_s=wall,
                       live_tcp_delta_m=float(np.linalg.norm(data.site("left_tcp").xpos - truth["d405_left"])))
            rows.append(row)
            np.savez_compressed(out / f"frame-{obs.step_id:04}.npz",
                                **{n + "_rgb": f.rgb for n, f in obs.cameras.items()},
                                **{n + "_depth_m": f.depth_m for n, f in obs.cameras.items()})
    report = dict(model="DACH", version=mj.__version__, marker_world_m=MARKER.tolist(),
                  joint_names=obs.joint_names,
                  clock="MuJoCo simulation seconds at exposure", frame="world, meters, optical right/down/forward",
                  calibration="MJCF d455_depth and illustrative D405 wrist offsets, ideal pinholes without noise",
                  rows=rows, max_errors={})
    for phase in ("static", "moving"):
        frames = [f for r in rows if r["phase"] == phase for f in r["cameras"].values()]
        report["max_errors"][phase] = {k: max(f.get(k, 0.) for f in frames) for k in
                                      ("backprojection_error_m", "projection_error_px", "tcp_error_m",
                                       "mount_error_m", "skew_s")}
    # These tolerances apply to the synthetic marker fixture only.
    report["passed"] = all(
        e["backprojection_error_m"] < .005 and e["tcp_error_m"] < 1e-8
        and e["mount_error_m"] < 1e-8 and e["skew_s"] < 1e-9
        for e in report["max_errors"].values()
    ) and all(r["q_error_rad"] == r["dq_error_rad_s"] == 0 and r["live_tcp_delta_m"] > .001
              for r in rows)
    (out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/p1/rgbd"))
    parser.add_argument("--process", action="store_true", help="spawn an isolated GL process")
    args = parser.parse_args()
    result = run(args.out, process=args.process)
    print(result["max_errors"])
    if not result["passed"]:
        raise SystemExit("RGB-D alignment failed")

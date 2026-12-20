"""Drive, turn and lift a DAM_TRON2A while moving both elbows."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
from pathlib import Path
import time

import numpy as np

from tron2_sim import ControllerClient, MotorBridge
from tron2_sim.backends import add_connection_arguments, create_plant
from tron2_sim.runner import SimulationLoop


def run(plant, tick, viewer=None):
    """Measure motion from simulated poses, allowing time to brake after each leg."""
    base = plant.mobile
    wall_start = time.monotonic()
    sim_start = next_frame = plant.time
    stopped_speeds = []

    def advance(seconds, *, check_stop=False):
        nonlocal next_frame
        end = plant.time + seconds
        while plant.time < end:
            tick()
            # A single quiet sample can hide oscillation while braking.
            if check_stop and plant.time >= end - 0.2:
                stopped_speeds.append(base.state().wheel_speeds)
            if viewer and plant.time >= next_frame:
                if not viewer.is_running():
                    raise SystemExit("Viewer closed")
                viewer.sync()
                next_frame = plant.time + 1 / 60
                time.sleep(max(0, wall_start + plant.time - sim_start - time.monotonic()))
        return base.state()

    start = advance(0.3)
    base.set_lift(0.12)
    base.set_velocity(0.18, 0, 0)
    advance(1.5)
    base.set_velocity(0, 0, 0)
    forward = advance(0.5)
    base.set_velocity(0, 0.15, 0)
    advance(1.5)
    base.set_velocity(0, 0, 0)
    left = advance(0.5)
    base.set_lift(0.0)
    base.set_velocity(0, 0, 0.4)
    advance(1.5)
    base.set_velocity(0, 0, 0)
    end = advance(1.0, check_stop=True)

    return {
        "forward_m": float(forward.chassis_pose[0] - start.chassis_pose[0]),
        "left_m": float(left.chassis_pose[1] - forward.chassis_pose[1]),
        "turn_rad": end.yaw - left.yaw,
        "lowered_m": float(start.base_pose[2] - forward.base_pose[2]),
        "lift_return_m": end.lift,
        "stopped_max_wheel_rad_s": float(np.max(np.abs(end.wheel_speeds))),
        "stop_window_peak_rad_s": float(np.max(np.abs(stopped_speeds))),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), default="mujoco")
    parser.add_argument("--xml", type=Path)
    parser.add_argument("--offline", action="store_true", help="local MuJoCo arm PD, no ARM guest")
    parser.add_argument("--viewer", action="store_true", help="display the MuJoCo simulation")
    add_connection_arguments(parser)
    parser.add_argument("--out", type=Path, default=Path("results/mobile.json"))
    args = parser.parse_args()
    if (args.offline or args.viewer) and args.backend != "mujoco":
        parser.error("--offline and --viewer require MuJoCo")

    with ExitStack() as stack:
        plant = create_plant(args.backend, args.xml, model="dam")
        stack.callback(plant.close)
        viewer = None
        if args.viewer:
            from mujoco.viewer import launch_passive
            viewer = stack.enter_context(launch_passive(
                plant.model, plant.data, show_left_ui=False, show_right_ui=False,
            ))
            viewer.cam.lookat[:] = [0.1, 0.1, 0.8]
            viewer.cam.distance = 2.7
            viewer.cam.azimuth = 145
            viewer.cam.elevation = -15
        goal = np.zeros(16)
        goal[[3, 10]] = [-0.22, -0.19]
        if args.offline:
            def tick():
                state = plant.state()
                effort = (100 * (goal - state.positions) - 3 * state.velocities
                          + plant.data.qfrc_bias[plant.vi])
                plant.step(np.clip(effort, *plant.limits.T), np.zeros(16))
        else:
            bridge = stack.enter_context(MotorBridge(args.host, args.port))
            controller = ControllerClient(args.host, args.control_port)
            executor = stack.enter_context(ThreadPoolExecutor(max_workers=1))
            tick = SimulationLoop(plant, bridge).tick
            ready = executor.submit(controller.wait_ready, 30)
            while not ready.done():
                tick()
            ready.result()
            move = executor.submit(controller.move_j, goal[:14], 2.0)

        metrics = run(plant, tick, viewer)
        if not args.offline:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                tick()
                if move.done() and np.max(np.abs(plant.state().positions[:14] - goal[:14])) < 0.03:
                    break
            move.result(timeout=0)
        metrics["arm_error_rad"] = float(np.max(np.abs(plant.state().positions[:14] - goal[:14])))
        passed = (0.15 < metrics["forward_m"] < 0.40 and 0.10 < metrics["left_m"] < 0.35
                  and 0.25 < metrics["turn_rad"] < 0.85 and abs(metrics["lowered_m"] - 0.12) < 0.01
                  and abs(metrics["lift_return_m"]) < 0.01 and metrics["stop_window_peak_rad_s"] < 0.1
                  and metrics["arm_error_rad"] < 0.03)
        result = dict(model=plant.variant, engine=plant.engine, version=plant.version,
                      arm_controller="local PD" if args.offline else "V2.8.7",
                      **metrics, warning_count=plant.warning_count, passed=passed)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        if not passed:
            raise RuntimeError("mobile manipulation checks did not pass")


if __name__ == "__main__":
    main()

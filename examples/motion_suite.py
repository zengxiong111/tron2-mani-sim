"""Live V2.8.7 regression for MoveJ, MoveP, MoveL, ServoJ and ServoP."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import numpy as np

from tron2_sim import ControllerClient, MotorBridge
from tron2_sim.backends import add_connection_arguments, add_model_arguments, create_plant
from tron2_sim.motion import cartesian_waypoint
from tron2_sim.runner import SimulationLoop


def angular_error(actual, target):
    dot = np.sum(actual[:, 3:] * target[:, 3:], axis=1)
    return np.asarray(2 * np.arccos(np.clip(np.abs(dot), 0, 1)))


class MotionSuite:
    def __init__(self, loop, controller, executor):
        self.loop = loop
        self.controller = controller
        self.executor = executor

    @property
    def q(self):
        return np.asarray(self.loop.plant.state().positions)[:14].copy()

    def wait_ready(self):
        pending = self.executor.submit(self.controller.wait_ready, 30, servo=True)
        while not pending.done():
            self.loop.tick()
        return pending.result()

    def move_j(self, goal, duration=3.0):
        pending = self.executor.submit(self.controller.move_j, goal, duration)
        deadline = time.monotonic() + 40
        settled = None
        while time.monotonic() < deadline:
            feedback = self.loop.tick()
            if not pending.done() or feedback.command is None:
                continue
            response = pending.result()
            err = float(np.max(np.abs(self.q - goal)))
            ref_error = np.max(np.abs(feedback.command.positions[:14] - goal))
            if err < 0.03 and ref_error < 0.002:
                if settled is None:
                    settled = self.loop.plant.time
                if self.loop.plant.time - settled >= 0.4:
                    return {"response": response, "target_rad": goal.tolist(), "actual_rad": self.q.tolist(),
                            "error_rad": err, "passed": True}
            else:
                settled = None
        raise TimeoutError("MoveJ did not settle")

    def move_cartesian(self, start, target, groups, command, linear=False):
        initial_joints = self.q
        pending = self.executor.submit(command)
        path = []
        deadline = time.monotonic() + 105
        settled = None
        while time.monotonic() < deadline:
            feedback = self.loop.tick()
            if feedback.pose_count:
                xyz = np.asarray([feedback.left_ee_xyz, feedback.right_ee_xyz])
                path.append(xyz)
            if not pending.done() or not path:
                continue
            response = pending.result()
            position_error = np.linalg.norm(path[-1][groups] - target[groups, :3], axis=1)
            if np.max(position_error) < 0.012:
                if settled is None:
                    settled = self.loop.plant.time
                if self.loop.plant.time - settled >= 0.4:
                    final = self.controller.get_ee_pose()
                    angle = angular_error(final[groups], target[groups])
                    error = np.linalg.norm(final[groups, :3] - target[groups, :3], axis=1)
                    shift = float(np.max(np.abs(self.q - initial_joints)))
                    if np.max(angle) < 0.1 and np.max(error) < 0.012 and shift > 0.003:
                        result = {
                            "response": response, "groups": groups, "start_poses": start.tolist(),
                            "target_poses": target.tolist(), "actual_poses": final.tolist(),
                            "position_errors_m": error.tolist(), "orientation_errors_rad": angle.tolist(),
                            "joint_excursion_rad": shift, "pose_samples": len(path), "passed": True,
                        }
                        if linear:
                            trajectory = np.asarray(path)[:, groups, :]
                            origin = start[groups, :3]
                            direction = target[groups, :3] - origin
                            unit = direction / np.linalg.norm(direction, axis=1)[:, None]
                            diff = trajectory - origin
                            deviation = diff - np.sum(diff * unit, axis=2)[:, :, None] * unit
                            result["max_cross_track_error_m"] = np.max(np.linalg.norm(deviation, axis=2), axis=0).tolist()
                            if max(result["max_cross_track_error_m"]) >= 0.02:
                                raise RuntimeError(f"MoveL cross-track error exceeded 20 mm: {result}")
                        return result
            else:
                settled = None
        raise TimeoutError("Cartesian Move did not settle")

    def stream(self, operation, start, target, group, ramp=2.0, hold=2.0, rate=40):
        def publish():
            sent = 0
            t0 = time.monotonic()
            with self.controller.servo_stream() as stream:
                method = getattr(stream, operation)
                while time.monotonic() - t0 < ramp + hold:
                    alpha = min(1.0, (time.monotonic() - t0) / ramp)
                    values = start + alpha * (target - start)
                    if not method(values, target_group=group):
                        raise RuntimeError("servo frame was not published")
                    sent += 1
                    time.sleep(max(0.0, t0 + sent / rate - time.monotonic()))
            return {"frames": sent, "wall_s": time.monotonic() - t0}
        pending = self.executor.submit(publish)
        while not pending.done():
            self.loop.tick()
        return pending.result()

    def coast(self, wall_seconds):
        deadline = time.monotonic() + wall_seconds
        while time.monotonic() < deadline:
            self.loop.tick()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), required=True)
    add_model_arguments(parser)
    add_connection_arguments(parser)
    parser.add_argument("--out", type=Path, default=Path("results/motion-suite.json"))
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    plant = create_plant(args.backend, args.xml, model=args.model)
    controller = ControllerClient(args.host, args.control_port)
    results = {"firmware": "2.8.7", "model": plant.variant, "engine": plant.engine, "version": plant.version, "tests": {}}

    def log(name, result):
        results["tests"][name] = result
        args.out.write_text(json.dumps(results, indent=2) + "\n")
        print(name, json.dumps(result), flush=True)

    try:
        with MotorBridge(args.host, args.port) as bridge, ThreadPoolExecutor(max_workers=1) as executor:
            suite = MotionSuite(SimulationLoop(plant, bridge), controller, executor)
            suite.wait_ready()
            q = np.zeros(14)
            q[[0, 1, 3, 7, 8, 10]] = [-0.25, 0.10, -1.10, -0.25, -0.10, -1.10]
            log("move_j", suite.move_j(q))
            suite.coast(0.5)

            state = controller.get_joint_state()
            error = float(np.max(np.abs(np.asarray(state.positions) - np.asarray(plant.state().positions))))
            log("state_query", {"channels": len(state.positions), "max_position_difference_rad": error,
                                "passed": bool(error < 0.03)})
            if not results["tests"]["state_query"]["passed"]:
                raise RuntimeError("joint feedback query differed from the simulator state")

            start = controller.get_ee_pose()
            print("FK after warmup:", start.tolist(), flush=True)
            target = start.copy()
            target[0, 0] += 0.025
            log("move_p", suite.move_cartesian(
                start, target, [0], lambda: controller.move_p(target[0], duration=1.5, target_group=0)
            ))
            suite.coast(0.5)

            start = controller.get_ee_pose()
            midpoint = start.copy()
            midpoint[:, 0] += 0.012
            target = start.copy()
            target[:, 0] += 0.030
            waypoints = [
                cartesian_waypoint(midpoint.ravel(), execution_duration=0.8, blending_radius=0.003),
                cartesian_waypoint(target.ravel(), execution_duration=1.0),
            ]
            log("move_l", suite.move_cartesian(
                start, target, [0, 1], lambda: controller.move_l_waypoints(waypoints), linear=True
            ))
            suite.coast(0.5)

            for name, group, timing in (
                ("move_l_speed", 0, {"speed": 0.04}),
                ("move_l_acceleration", 1, {"acceleration": 0.2}),
            ):
                start = controller.get_ee_pose()
                target = start.copy()
                target[group, 0] -= 0.018
                log(name, suite.move_cartesian(
                    start, target, [group],
                    lambda: controller.move_l(target[group], target_group=group, **timing), linear=True
                ))
                suite.coast(0.5)

            start_q = suite.q
            target_q = start_q.copy()
            target_q[[3, 10]] -= [0.08, 0.06]
            result = suite.stream("servo_j", start_q, target_q, 2)
            actual_q = suite.q
            error = float(np.max(np.abs(actual_q - target_q)))
            excursion = float(np.max(np.abs(actual_q - start_q)))
            log("servo_j", {**result, "target_rad": target_q.tolist(), "actual_rad": actual_q.tolist(),
                            "error_rad": error, "excursion_rad": excursion,
                            "passed": bool(error < 0.03 and excursion > 0.04)})
            if not results["tests"]["servo_j"]["passed"]:
                raise RuntimeError("ServoJ did not track the streamed target")
            suite.coast(0.5)

            start_q = suite.q[:7]
            target_q = start_q.copy()
            target_q[4] += 0.04
            result = suite.stream("servo_j", start_q, target_q, 0)
            actual_q = suite.q[:7]
            error = float(np.max(np.abs(actual_q - target_q)))
            excursion = float(np.max(np.abs(actual_q - start_q)))
            log("servo_j_single", {**result, "target_rad": target_q.tolist(), "actual_rad": actual_q.tolist(),
                                    "error_rad": error, "excursion_rad": excursion,
                                    "passed": bool(error < 0.03 and excursion > 0.02)})
            if not results["tests"]["servo_j_single"]["passed"]:
                raise RuntimeError("Single-arm ServoJ did not track the streamed target")
            suite.coast(0.5)

            start = controller.get_ee_pose()
            target = start.copy()
            target[1, 0] += 0.025
            result = suite.stream("servo_p", start[1], target[1], 1)
            actual = controller.get_ee_pose()
            error = float(np.linalg.norm(actual[1, :3] - target[1, :3]))
            excursion = float(np.linalg.norm(actual[1, :3] - start[1, :3]))
            rotation_error = float(angular_error(actual[1:2], target[1:2])[0])
            log("servo_p", {**result, "start_poses": start.tolist(), "target_poses": target.tolist(),
                            "actual_poses": actual.tolist(), "error_m": error, "excursion_m": excursion,
                            "orientation_error_rad": rotation_error,
                            "passed": bool(error < 0.012 and excursion > 0.012 and rotation_error < 0.1)})
            if not results["tests"]["servo_p"]["passed"]:
                raise RuntimeError("ServoP did not track the streamed target")
            suite.coast(0.5)

            start = controller.get_ee_pose()
            target = start.copy()
            target[:, 0] += 0.020
            result = suite.stream("servo_p", start.ravel(), target.ravel(), 2)
            actual = controller.get_ee_pose()
            error = np.linalg.norm(actual[:, :3] - target[:, :3], axis=1)
            excursion = np.linalg.norm(actual[:, :3] - start[:, :3], axis=1)
            rotation_error = angular_error(actual, target)
            log("servo_p_dual", {**result, "start_poses": start.tolist(), "target_poses": target.tolist(),
                                  "actual_poses": actual.tolist(), "position_errors_m": error.tolist(),
                                  "excursions_m": excursion.tolist(), "orientation_errors_rad": rotation_error.tolist(),
                                  "passed": bool(np.max(error) < 0.012 and np.min(excursion) > 0.01
                                                 and np.max(rotation_error) < 0.1)})
            if not results["tests"]["servo_p_dual"]["passed"]:
                raise RuntimeError("Dual-arm ServoP did not track the streamed target")
            results["passed"] = all(test["passed"] for test in results["tests"].values())
            results["warning_count"] = plant.warning_count
            args.out.write_text(json.dumps(results, indent=2) + "\n")
            print("MOTION_SUITE_PASS", flush=True)
    finally:
        plant.close()


if __name__ == "__main__":
    main()

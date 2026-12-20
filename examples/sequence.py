"""Minimal benchmark loop: submit and verify two distinct MoveJ goals."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import numpy as np

from tron2_sim import ControllerClient, MotorBridge
from tron2_sim.backends import add_connection_arguments, add_model_arguments, create_plant
from tron2_sim.runner import SimulationLoop


def move_and_wait(loop, controller, executor, target, duration=2.0):
    # Service calls occur independently while motor feedback continues.
    pending = executor.submit(controller.move_j, target, duration)
    deadline = time.monotonic() + 30
    settled_since = None
    while time.monotonic() < deadline:
        feedback = loop.tick()
        if not pending.done() or feedback.command is None:
            continue
        response = pending.result()
        q = np.asarray(loop.plant.state().positions)[:14]
        error = float(np.max(np.abs(q - target)))
        target_error = np.max(np.abs(feedback.command.positions[:14] - target))
        if target_error < 0.002 and error < 0.03:
            if settled_since is None:
                settled_since = loop.plant.time
            if loop.plant.time - settled_since >= 0.4:
                return {
                    "target_rad": target.tolist(), "actual_rad": q.tolist(),
                    "max_error_rad": error, "response": response,
                }
        else:
            settled_since = None
    raise TimeoutError("MoveJ did not settle")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), default="mujoco")
    add_model_arguments(parser)
    add_connection_arguments(parser)
    parser.add_argument("--out", type=Path, default=Path("results/sequence.json"))
    args = parser.parse_args()
    plant = create_plant(args.backend, args.xml, model=args.model)
    controller = ControllerClient(args.host, args.control_port)
    try:
        with MotorBridge(args.host, args.port) as bridge, ThreadPoolExecutor(max_workers=1) as executor:
            loop = SimulationLoop(plant, bridge)
            ready = executor.submit(controller.wait_ready, 30)
            while not ready.done():
                loop.tick()
            ready.result()
            goals = []
            first = np.zeros(14)
            first[[3, 10]] = [-0.14, -0.12]
            second = np.zeros(14)
            second[[0, 3, 4, 7, 10, 11]] = [-0.04, -0.30, 0.05, -0.04, -0.25, -0.05]
            for goal in (first, second):
                goals.append(move_and_wait(loop, controller, executor, goal))
            result = {
                "firmware": "2.8.7", "model": plant.variant, "engine": plant.engine, "goals": goals, "passed": True,
            }
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(result, indent=2))
    finally:
        plant.close()


if __name__ == "__main__":
    main()

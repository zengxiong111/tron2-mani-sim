"""Run a built-in simulation plant or the acceptance experiment."""

import argparse
from pathlib import Path
import time

from .backends import create_plant
from .client import ControllerClient, MotorBridge
from .protocol import CONTROL_PORT, PORT
from .runner import SimulationLoop
from .validation import run_validation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), required=True)
    parser.add_argument("--xml", type=Path, default=Path("runtime/build/model/xml/robot.xml"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--control-port", type=int, default=CONTROL_PORT)
    parser.add_argument("--out", type=Path, default=Path("results/validation"))
    parser.add_argument("--probe", action="store_true")
    parser.add_argument("--serve", action="store_true", help="stream state until interrupted; accept external MoveJ clients")
    args = parser.parse_args()
    if args.probe and args.serve:
        parser.error("--probe is a validation scenario and cannot be combined with --serve")
    plant = create_plant(args.backend, args.xml)
    try:
        with MotorBridge(args.host, args.port) as bridge:
            if args.serve:
                loop = SimulationLoop(plant, bridge)
                next_report = time.monotonic()
                try:
                    while True:
                        feedback = loop.tick()
                        if time.monotonic() >= next_report:
                            print(f"sim {plant.time:.3f}s controller_rx={feedback.receive_count}", flush=True)
                            next_report = time.monotonic() + 5
                except KeyboardInterrupt:
                    pass
            else:
                controller = ControllerClient(args.host, args.control_port)
                run_validation(plant, bridge, controller, args.out, args.probe)
    finally:
        plant.close()


if __name__ == "__main__":
    main()

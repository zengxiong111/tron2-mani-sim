"""Run a built-in simulation plant or the acceptance experiment."""

import argparse
from pathlib import Path
import time

from .backends import add_connection_arguments, add_model_arguments, create_plant
from .client import ControllerClient, MotorBridge
from .mobile_service import MOBILE_PORT, mobile_service
from .runner import SimulationLoop
from .validation import run_validation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mujoco", "isaac"), required=True)
    add_model_arguments(parser)
    add_connection_arguments(parser)
    parser.add_argument("--out", type=Path, default=Path("results/validation"))
    parser.add_argument("--probe", action="store_true")
    parser.add_argument("--serve", action="store_true", help="run the plant for external benchmark clients")
    parser.add_argument("--mobile-port", type=int, default=MOBILE_PORT, help="DAM --serve loopback port")
    args = parser.parse_args()
    if args.probe and args.serve:
        parser.error("--probe is a validation scenario and cannot be combined with --serve")
    plant = create_plant(args.backend, args.xml, model=args.model)
    try:
        with (mobile_service(plant.mobile if args.serve else None, args.mobile_port) as service,
              MotorBridge(args.host, args.port) as bridge):
            if args.serve:
                if service:
                    print(f"Mobile base on 127.0.0.1:{service.server_address[1]}", flush=True)
                loop = SimulationLoop(plant, bridge)
                next_report = time.monotonic()
                try:
                    while True:
                        feedback = loop.tick()
                        if service:
                            service.snapshot = plant.mobile.state()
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

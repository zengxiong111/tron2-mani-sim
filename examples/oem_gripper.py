"""Report both OEM jaws at five commanded openings without starting the VM."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from tron2_sim.oem_gripper import (
    DEFAULT_ROOT,
    load_oem_model,
    measure_gripper,
    set_oem_pose,
)
from tron2_sim.protocol import NAMES


def sweep(root, q16, offset_mm):
    model = load_oem_model(root)
    data = mj.MjData(model)
    rows = []
    for opening in (0.0, 0.25, 0.5, 0.75, 1.0):
        set_oem_pose(model, data, q16, [opening, opening])
        residual = data.efc_pos[data.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY]
        if residual.size != 20 or np.max(np.abs(residual)) > 1e-8:
            raise RuntimeError("OEM linkage constraint mismatch")
        rows.append({arm: measure_gripper(data, arm, grasp_offset_mm=offset_mm) for arm in ("left", "right")})
    return {"frame": "base_Link", "joint_names": NAMES, "q_rad": q16, "samples": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument(
        "--q", nargs=16, type=float, default=[0.0] * 16, help="left, right and head in radians"
    )
    parser.add_argument("--offset-mm", type=int, choices=(30, 42), default=30)
    args = parser.parse_args()
    print(json.dumps(sweep(args.root, args.q, args.offset_mm), allow_nan=False, indent=2))


if __name__ == "__main__":
    main()

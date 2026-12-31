"""Report the compiled DAM assembly at zero steering. No controller or hardware."""

import argparse
import json

import numpy as np

from tron2_sim.oem_dynamics import build_oem_scene


def audit(model):
    """Measure COM and inertia about COM in chassis axes, including wheels and sensors."""
    import mujoco as mj

    data = mj.MjData(model)
    mj.mj_forward(model, data)
    root = model.body("chassis_Link").id
    parts = [root]
    for i in range(root + 1, model.nbody):
        if model.body_parentid[i] in parts:
            parts.append(i)
    axes = data.xmat[root].reshape(3, 3)
    coords = (data.xipos[parts] - data.xpos[root]) @ axes
    masses = model.body_mass[parts]
    com = np.average(coords, weights=masses, axis=0)
    tensor = np.zeros((3, 3))
    for i, offset, mass in zip(parts, coords - com, masses):
        orientation = axes.T @ data.ximat[i].reshape(3, 3)
        tensor += orientation @ np.diag(model.body_inertia[i]) @ orientation.T
        tensor += mass * ((offset @ offset) * np.eye(3) - np.outer(offset, offset))
    wheel_centers = np.array(
        [data.body(f"wheel_{side}_{end}_Link").xpos for side in "LR" for end in "FB"]
    )
    span = np.ptp((wheel_centers - data.xpos[root]) @ axes, axis=0)
    return {
        "chassis_mass_kg": float(masses.sum()),
        "lift_stand_only_kg": float(model.body_mass[model.body("lift_stand_Link").id]),
        "wheelbase_mm": float(span[0] * 1000),
        "track_mm": float(span[1] * 1000),
        "com_m": com.tolist(),
        "inertia_at_com_kg_m2": tensor.tolist(),
        "components_kg": {model.body(i).name: float(model.body_mass[i]) for i in parts},
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--dam-xml", required=True)
    p.add_argument(
        "--chassis-mass-kg",
        type=float,
        help="Assumed mass excluding lift for sensitivity tests only",
    )
    args = p.parse_args()
    adapter, _ = build_oem_scene(**vars(args))
    print(
        json.dumps(
            dict(
                profile="OEM" if args.chassis_mass_kg is None else "sensitivity",
                **audit(adapter.model),
            ),
            indent=2,
            allow_nan=False,
        )
    )

"""Read-only conventions shared with Fast-RUA-TRON2. No SDK or motion calls."""

import numpy as np

from .motion import finite_values


def pose_matrix(xyz_wxyz):
    """Rigid transform for a pose in metres with a scalar-first quaternion."""
    values = finite_values(xyz_wxyz, 7, "pose")
    q = np.array(values[3:])
    norm = np.linalg.norm(q)
    if abs(norm - 1.) > .001:
        raise ValueError("expected a unit wxyz quaternion")
    w, x, y, z = q / norm
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    T = np.eye(4)
    T[:3, :3] += 2 * (w * skew + skew @ skew)
    T[:3, 3] = values[:3]
    return T


def sdk_grasp_point(ee_pose, *, offset_mm):
    """Project one controller FK sample into the deployment grasp point in base_Link.

    Fast-RUA-TRON2 uses 30 mm for prompt tron2 and defaults to 42 mm
    for v1. Never apply this offset to a fixture TCP or finger midpoint.
    """
    if finite_values([offset_mm], 1, "offset_mm")[0] not in (30, 42):
        raise ValueError("expected a 30 or 42 mm grasp offset")
    T = pose_matrix(ee_pose)
    return T[:3, 3] - (offset_mm / 1000.) * T[:3, 2]


def parallel_grip(sliders_m, *, requested_opening=None):
    """Project the 80 mm fixture's encoders, withholding simulated contact labels.

    Allow the small PhysX end-stop overshoot tolerated by RoboDojo. Width
    is the fixture gap, not the OEM four-bar estimate. Pass the most recent
    explicit goal (None before the first request), never the measured opening.
    """
    travel = finite_values(sliders_m, 2, "finger travel")
    if any(x < -1e-5 or x > .04 + 1e-5 for x in travel):
        raise ValueError("travel outside the 40 mm slider range")
    if requested_opening is not None:
        requested_opening, = finite_values([requested_opening], 1, "opening")
        if not 0 <= requested_opening <= 1:
            raise ValueError("expected requested opening in [0, 1]")
    width = max(0., min(.08, .08 - sum(travel)))
    return {"opening": width / .08, "width_m": width, "requested_opening": requested_opening,
            "holding": False if requested_opening == 1. else None}

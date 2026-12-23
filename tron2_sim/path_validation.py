"""Preflight for the DACH wrist constraint and host-scene collisions."""

from dataclasses import dataclass
from collections.abc import Mapping
import math
from typing import Callable

import numpy as np

from .motion import arm_indices
from .protocol import NAMES
from .trajectory import _interior_positions, _select


@dataclass(frozen=True)
class WristLimit:
    """Weighted |pitch| + |roll| bound, with angles and margin in radians.

    Defaults follow common.pink_ik.wrist_cbf in the V2.8.7
    tron2_manipulation_arm/tron2a/DACH_TRON2A/config.yaml. Independent
    joint ranges are still supplied to JointTrajectory.validate by the host.
    """

    limit: float = math.pi / 2
    safety_margin: float = 0.03
    pitch_weight: float = 1.
    roll_weight: float = 1.

    def __post_init__(self):
        if (not all(map(math.isfinite, (self.limit, self.safety_margin,
                                       self.pitch_weight, self.roll_weight)))
                or not 0 <= self.safety_margin < self.limit
                or min(self.pitch_weight, self.roll_weight) <= 0):
            raise ValueError("invalid coupled wrist limit")

    def _project(self, values):
        # The absolute values of the sum and difference cover all four
        # sign combinations. Project the *polynomial*, including velocities.
        p = self.pitch_weight * values[..., 5::7]
        r = self.roll_weight * values[..., 6::7]
        return np.concatenate((p + r, p - r), axis=-1)

    def _check(self, projected):
        if (not np.isfinite(projected).all()
                or np.any(np.abs(projected) > self.limit - self.safety_margin + 1e-12)):
            raise ValueError("COUPLED_WRIST_LIMIT")

    def validate_path(self, path):
        """Check every knot and the analytic extrema of all Hermite segments."""
        q = self._project(path.positions)
        self._check(q)
        if path.velocities is not None:
            coeffs = path._coefficients(slice(None), np.diff(path.timestamps)[:, None])
            for values in _interior_positions(q[:-1], *(self._project(c) for c in coeffs)):
                self._check(values)


@dataclass(frozen=True)
class PathValidator:
    """Pass as path_validator to submit_trajectory or JointTrajectory.validate.

    collision_check receives 14 arm angles in protocol order and elapsed
    trajectory time in seconds. It returns None for a clear pose or a string
    naming the collision. Use validate_pose for full-arm IK candidates.
    The caller must also check independent joint limits for standalone IK.

    Collision sampling is bounded in time and per-joint travel. It is not
    continuous collision detection. Set resolution and clearance according
    to tool geometry, obstacle size, tracking error and scene speed.
    """

    collision_check: Callable[[np.ndarray, float], str | None]
    wrist: WristLimit = WristLimit()
    max_step_rad: float = 0.01
    max_dt_s: float = 0.01
    max_samples: int = 100_000

    def __post_init__(self):
        if (not callable(self.collision_check) or not isinstance(self.wrist, WristLimit)
                or not all(math.isfinite(x) and x > 0 for x in (self.max_step_rad, self.max_dt_s))
                or type(self.max_samples) is not int or self.max_samples < 2):
            raise ValueError("invalid path validator configuration")

    def _collision(self, q, t):
        reason = self.collision_check(q.copy(), float(t))
        if reason is not None:
            raise ValueError(f"COLLISION_PREDICTED at {t:g} s: {reason}")

    def validate_pose(self, q, elapsed_s=0.):
        """Check one full pose, accepting an optional trailing head pair."""
        if not math.isfinite(elapsed_s) or elapsed_s < 0:
            raise ValueError("invalid elapsed time")
        q = _select(q, 2, "q")
        self.wrist._check(self.wrist._project(q))
        self._collision(q, elapsed_s)

    def validate_from(self, path, start_q):
        """Check measured start, its bridge to knot zero, then each segment."""
        q = _select(start_q, 2, "start_q").copy()
        self.validate_pose(q)
        axes = arm_indices(path.target_group)
        start = q[axes]
        gap = path.positions[0] - start
        dt = np.diff(path.timestamps)
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                self.wrist.validate_path(path)
                delta = np.diff(path.positions, axis=0)
                if path.velocities is None:
                    travel = np.abs(delta)
                else:
                    # In normalized time the Hermite derivative is a quadratic
                    # Bezier. Its three control values bound its magnitude even
                    # on a segment with equal endpoints and large overshoot.
                    v0 = path.velocities[:-1] * dt[:, None]
                    v1 = path.velocities[1:] * dt[:, None]
                    travel = np.maximum.reduce((abs(v0), abs(3 * delta - v0 - v1), abs(v1)))
                counts = np.ceil(np.maximum(dt / self.max_dt_s, travel.max(axis=1) / self.max_step_rad))
                bridge = math.ceil(np.max(np.abs(gap)) / self.max_step_rad)
                if 1 + bridge + counts.sum() > self.max_samples:
                    raise ValueError("PATH_SAMPLE_BUDGET_EXCEEDED")
        except (FloatingPointError, OverflowError) as exc:
            raise ValueError("unrepresentable validation resolution or trajectory") from exc

        # The wrist constraint is convex, so the linear bridge between the
        # measured state and first knot is covered by its endpoints.
        for j in range(1, bridge + 1):
            q[axes] = start + gap * (j / bridge)
            self._collision(q, 0.)
        for i, count in enumerate(counts.astype(int)):
            for j in range(1, count):
                t = path.timestamps[i] + dt[i] * (j / count)
                q[axes] = path.sample(t)
                self._collision(q, t)
            q[axes] = path.positions[i + 1]
            self._collision(q, path.timestamps[i + 1])


@dataclass(frozen=True)
class _Attachment:
    tool: int
    geoms: tuple
    positions: np.ndarray
    rotations: np.ndarray
    touch: set
    tolerance: dict


class MuJoCoCollisionCheck:
    """Signed distances between arms and to selected obstacle geoms, in metres.

    Construct on the host thread at the planning instant. A private MjData
    snapshots base, head, grippers, objects and mocap poses. A check never
    advances physics or touches live MjData. Use one instance per planner.
    Include the table explicitly in obstacle_geoms. Collision geoms below
    each shoulder include attached fingers. Visual-only geoms are excluded.

    For moving obstacles predict_obstacles(elapsed_s) may return a mapping
    of selected geom names to world poses (x, y, z, qw, qx, qy, qz), metres.
    Poses override the observation only at that sample. Call update_scene
    between plans to refresh the snapshot. Attachments affect only distance
    queries and never create a constraint in the simulator.
    """

    def __init__(self, model, data, *, obstacle_geoms, name_map=None, clearance_m=0.,
                 predict_obstacles=None):
        import mujoco as mj

        if predict_obstacles is not None and not callable(predict_obstacles):
            raise ValueError("predict_obstacles must be callable")
        if not math.isfinite(clearance_m) or clearance_m < 0:
            raise ValueError("invalid clearance_m")
        if isinstance(obstacle_geoms, str):
            raise ValueError("obstacle_geoms must be a sequence of geom names")
        aliases = dict(name_map or {})
        if set(aliases).difference(NAMES):
            raise ValueError("unknown controller joint in name_map")
        try:
            joints = [model.joint(aliases.get(name, name)).id for name in NAMES[:14]]
            obstacles = [model.geom(name).id for name in obstacle_geoms]
        except KeyError as exc:
            raise ValueError("missing robot joint or obstacle geom") from exc
        if len(set(joints)) != 14 or np.any(model.jnt_type[joints] != mj.mjtJoint.mjJNT_HINGE):
            raise ValueError("expected 14 distinct arm hinges")
        if not obstacles:
            raise ValueError("specify obstacle_geoms including the table")

        self._model = model

        def arm_geoms(ids):
            descendants = self._descendants(model.jnt_bodyid[ids[0]])
            if not set(model.jnt_bodyid[ids]) <= descendants:
                raise ValueError("arm joints must descend from the corresponding shoulder")
            return self._geoms(descendants)

        left, right = arm_geoms(joints[:7]), arm_geoms(joints[7:])
        if not left or not right or left & right or (left | right).intersection(obstacles):
            raise ValueError("expected disjoint collision geometry for both arms and obstacles")
        self._interarm = [(i, j) for i in sorted(left) for j in sorted(right)]
        self._arms = left | right
        self._obstacles = set(obstacles)
        self._qi = model.jnt_qposadr[joints]
        self._data = mj.MjData(model)
        self._clearance = clearance_m
        self._predict = predict_obstacles
        self._attachment = None
        self.update_scene(data)
        self._refresh_pairs()

    def _descendants(self, root):
        bodies = {root}
        for i in range(root + 1, self._model.nbody):
            if self._model.body_parentid[i] in bodies:
                bodies.add(i)
        return bodies

    def _geoms(self, bodies):
        m = self._model
        return {i for i, body in enumerate(m.geom_bodyid)
                if body in bodies and (m.geom_contype[i] or m.geom_conaffinity[i])}

    def update_scene(self, data):
        """Refresh observed scene state, preserving a rigid grasp if present."""
        if data.model is not self._model:
            raise ValueError("MjData does not belong to the supplied model")
        fields = ("qpos", "mocap_pos", "mocap_quat")
        snapshot = {key: getattr(data, key).copy() for key in fields}
        for key, values in snapshot.items():
            if not np.isfinite(values).all():
                raise ValueError(f"invalid collision scene {key}")
        for key, values in snapshot.items():
            getattr(self._data, key)[:] = values
        self._observed_q = snapshot["qpos"][self._qi]

    def _refresh_pairs(self):
        payload = self._attachment
        self._world = self._obstacles.difference(payload.geoms if payload else ())
        self._pairs = [(i, j, self._clearance) for i, j in self._interarm]
        self._pairs.extend((i, j, self._clearance) for i in sorted(self._arms)
                           for j in sorted(self._world))
        if payload:
            for i in payload.geoms:
                for j in sorted(self._world | (self._arms - payload.touch)):
                    threshold = -payload.tolerance[j] if j in payload.tolerance else self._clearance
                    self._pairs.append((i, j, threshold))

    def attach(self, object_body, *, tool_body, touch_geoms=(), support_tolerance_m=None):
        """Plan with a rigid payload captured at the last measured pose.

        The host confirms the grasp first. Only specified finger geoms may
        touch the payload. Optional per-support tolerances allow measured
        contact compression, e.g. {"table": 0.0005} for 0.5 mm. They apply
        only to payload/support pairs throughout this plan.
        """
        import mujoco as mj

        if self._attachment is not None:
            raise ValueError("release the previous payload before attaching another")
        m, d = self._model, self._data
        try:
            tool = m.body(tool_body).id
            body = m.body(object_body).id
            touch = {m.geom(name).id for name in touch_geoms}
            tolerance = {m.geom(name).id: value for name, value in (support_tolerance_m or {}).items()}
        except KeyError as exc:
            raise ValueError("unknown payload, tool or contact geometry") from exc
        tool_geoms = self._geoms(self._descendants(tool))
        if not tool_geoms or not tool_geoms <= self._arms or not touch <= tool_geoms:
            raise ValueError("touch_geoms must be on the selected arm tool")
        descendants = self._descendants(body)
        if (m.body_jntnum[body] != 1 or m.jnt_type[m.body_jntadr[body]] != mj.mjtJoint.mjJNT_FREE
                or np.any(m.body_weldid[list(descendants)] != body)):
            raise ValueError("expected a rigid free body as the payload")
        geoms = sorted(self._geoms(descendants))
        if not geoms or self._arms.intersection(geoms):
            raise ValueError("payload must have collision geometry separate from the robot")
        if (not set(tolerance) <= self._obstacles.difference(geoms)
                or not all(math.isfinite(v) and v >= 0 for v in tolerance.values())):
            raise ValueError("invalid support_tolerance_m")
        d.qpos[self._qi] = self._observed_q
        mj.mj_fwdPosition(m, d)
        # Capture T_tool_geom for every collision geom, including welded children.
        rotation = d.xmat[tool].reshape(3, 3)
        positions = (d.geom_xpos[geoms] - d.xpos[tool]) @ rotation
        rotations = rotation.T @ d.geom_xmat[geoms].reshape(-1, 3, 3)
        self._attachment = _Attachment(tool, tuple(geoms), positions, rotations, touch, tolerance)
        self._obstacles.update(geoms)
        self._refresh_pairs()

    def release(self, data):
        """Treat the released object as a world obstacle at its observed pose."""
        self.update_scene(data)
        self._attachment = None
        self._refresh_pairs()

    def _predicted_poses(self, elapsed_s):
        import mujoco as mj

        poses = self._predict(elapsed_s)
        if not isinstance(poses, Mapping):
            raise ValueError("expected obstacle pose mapping")
        for name, pose in poses.items():
            try:
                i = self._model.geom(name).id
            except KeyError as exc:
                raise ValueError("unknown obstacle geom") from exc
            pose = np.asarray(pose, dtype=float)
            if (i not in self._world or pose.shape != (7,) or not np.isfinite(pose).all()
                    or not math.isclose(np.linalg.norm(pose[3:]), 1., abs_tol=1e-6)):
                raise ValueError("expected selected obstacle and finite xyz + unit wxyz")
            self._data.geom_xpos[i] = pose[:3]
            mj.mju_quat2Mat(self._data.geom_xmat[i], pose[3:] / np.linalg.norm(pose[3:]))

    def __call__(self, q, elapsed_s):
        import mujoco as mj

        m, d = self._model, self._data
        d.qpos[self._qi] = q
        mj.mj_fwdPosition(m, d)
        if self._predict is not None:
            self._predicted_poses(elapsed_s)
        if self._attachment:
            p = self._attachment
            rotation = d.xmat[p.tool].reshape(3, 3)
            ids = list(p.geoms)
            d.geom_xpos[ids] = p.positions @ rotation.T + d.xpos[p.tool]
            d.geom_xmat[ids] = (rotation @ p.rotations).reshape(-1, 9)
        for i, j, threshold in self._pairs:
            distance = mj.mj_geomDistance(m, d, i, j, self._clearance + 1e-6, None)
            if not math.isfinite(distance):
                raise ValueError("invalid collision distance")
            # Ignore tiny roundoff at exact tangency.
            if distance < threshold - 1e-10:
                a = m.geom(i).name or m.body(m.geom_bodyid[i]).name
                b = m.geom(j).name or m.body(m.geom_bodyid[j]).name
                return f"{a} / {b} ({distance:.6g} m)"
        return None

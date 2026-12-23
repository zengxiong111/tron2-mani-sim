"""ServoJ preflight, with independent tests for interpolation and real geometry."""

from importlib.util import find_spec
import math
from pathlib import Path
import unittest

import numpy as np

from tron2_sim.backends import MODEL_XML
from tron2_sim.path_validation import MuJoCoCollisionCheck, PathValidator, WristLimit
from tron2_sim.protocol import NAMES
from tron2_sim.trajectory import JointTrajectory


LIMITS = np.tile([-math.pi, math.pi], (16, 1))
DACH = Path(__file__).resolve().parents[1] / MODEL_XML["dach"]


def clear(q, t):
    return None


class ValidationTests(unittest.TestCase):
    def test_wrist_signs_exact_boundary_and_right_arm_ik(self):
        validator = PathValidator(clear)
        for arm in (0, 1):
            for sp, sr in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                with self.subTest(arm=arm, pitch=sp, roll=sr):
                    q = np.zeros((2, 7))
                    q[1, 5:] = [.7 * sp, (math.pi / 2 - .03 - .7) * sr]
                    path = JointTrajectory(q, [0, .5], target_group=arm)
                    path.validate(LIMITS, start_q=np.zeros(16), path_validator=validator)
                    q[1, 6] += 1e-7 * sr
                    with self.assertRaisesRegex(ValueError, "COUPLED_WRIST_LIMIT"):
                        JointTrajectory(q, [0, .5], target_group=arm).validate(
                            LIMITS, start_q=np.zeros(16), path_validator=validator)
                    pose = np.zeros(14)
                    pose[arm * 7:arm * 7 + 7] = q[1]
                    with self.assertRaisesRegex(ValueError, "COUPLED_WRIST_LIMIT"):
                        validator.validate_pose(pose)

    def test_cubic_wrist_extremum_between_collision_samples(self):
        # Neither scalar joint violates its individual limit. Only the sum
        # exceeds the bound, at an interior time with unequal endpoint slopes.
        q = np.zeros((2, 14))
        q[:, 13] = -.8
        v = np.zeros_like(q)
        v[0, 12:14] = [2., -4.]
        path = JointTrajectory(q, [0, 1], v)
        path.validate(LIMITS, start_q=q[0])
        validator = PathValidator(clear, max_step_rad=20, max_dt_s=2)
        with self.assertRaisesRegex(ValueError, "COUPLED_WRIST_LIMIT"):
            path.validate(LIMITS, start_q=q[0], path_validator=validator)
        v[0, 12:14] = [1., -2.]
        JointTrajectory(q, [0, 1], v).validate(LIMITS, start_q=q[0], path_validator=validator)

    def test_measured_start_and_bridge_are_checked(self):
        path = JointTrajectory(np.zeros((2, 7)), [0, 1], target_group=1)
        start = np.zeros(14)
        start[7] = .018
        start[3] = .3
        for center in (.018, .009):
            def check(q, t):
                self.assertEqual(q[3], .3)
                if abs(q[7] - center) < 1e-12:
                    return "bridge"
            with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*bridge"):
                path.validate(LIMITS, start_q=start, path_validator=PathValidator(check))
        # With just the commanded arm, collision checking must fail closed.
        with self.assertRaisesRegex(ValueError, "start_q"):
            path.validate(LIMITS, start_q=np.zeros(7), path_validator=PathValidator(clear))

    def test_measured_wrist_and_untouched_arm_are_checked(self):
        q = np.zeros((2, 7))
        q[:, 5:] = [.6, .94]
        path = JointTrajectory(q, [0, 1], target_group=0)
        for i in (6, 13):
            start = np.tile(q[0], 2)
            start[i] += .01
            with self.assertRaisesRegex(ValueError, "COUPLED_WRIST_LIMIT"):
                path.validate(LIMITS, start_q=start, path_validator=PathValidator(clear))

    def test_cubic_collision_sampling_with_equal_endpoints(self):
        q = np.zeros((3, 7))
        v = np.zeros_like(q)
        v[:, 0] = [6., -6., 0.]
        path = JointTrajectory(q, [0, .25, 1], v, target_group=1)
        samples = []

        def check(values, t):
            samples.append((values[7], t))
            values[:] = -3.  # A callback cannot change the next candidate.

        path.validate(LIMITS, start_q=np.zeros(16), path_validator=PathValidator(check))
        self.assertGreater(max(val for val, t in samples), .37)
        self.assertIn((0., .25), samples)
        self.assertEqual(samples[-1], (0., 1.))
        self.assertTrue(np.all(np.abs(np.diff(samples, axis=0)) <= .01 + 1e-12))

    def test_invalid_configuration_and_budget(self):
        for kwargs in (dict(safety_margin=math.pi), dict(roll_weight=0), dict(limit=np.inf)):
            with self.assertRaises(ValueError):
                WristLimit(**kwargs)
        for kwargs in (dict(max_step_rad=0), dict(max_dt_s=np.nan), dict(max_samples=-1)):
            with self.assertRaises(ValueError):
                PathValidator(clear, **kwargs)
        path = JointTrajectory(np.zeros((2, 14)), [0, 1])
        with self.assertRaisesRegex(ValueError, "PATH_SAMPLE_BUDGET_EXCEEDED"):
            path.validate(LIMITS, start_q=np.zeros(16), path_validator=PathValidator(clear, max_samples=3))


@unittest.skipUnless(find_spec("mujoco"), "requires optional MuJoCo")
class GeometryTests(unittest.TestCase):
    @staticmethod
    def scene():
        import mujoco as mj

        # Each spherical tip sweeps a vertical arc. Both tips meet at q=0.
        def arm(offset, side):
            joints = "".join(f'<body><joint name="{name}" axis="0 1 0"/>'
                             '<inertial pos="0 0 0" mass=".1" diaginertia=".01 .01 .01"/>'
                             for name in NAMES[offset:offset + 7])
            return f"""<body pos="{side * .4} 0 .4">{joints}
                <geom type="sphere" size="1" contype="0" conaffinity="0"/>
                <body name="hand{offset}" pos="{-side * .4} 0 0">
                  <geom name="tip{offset}" type="sphere" size=".03"/>
                </body>
                {'</body>' * 7}</body>"""

        # Deliberately reverse the arms in the MJCF and include a free joint.
        xml = f"""<mujoco><worldbody>
          <body><freejoint/><geom type="sphere" size=".01"/></body>
          <geom name="table" type="box" size="1 1 .1"/>
          {arm(7, 1)}{arm(0, -1)}
          <body name="payload" pos="0 0 .3">
            <freejoint name="parcel"/>
            <geom name="parcel" type="box" size=".025 .025 .025"/>
          </body>
        </worldbody></mujoco>"""
        m = mj.MjModel.from_xml_string(xml)
        return m, mj.MjData(m)

    def test_table_crossing_at_intermediate_sample_and_host_ownership(self):
        m, d = self.scene()
        d.time = 9.
        d.qpos[7:] = .1
        original = d.qpos.copy()
        q = np.zeros((2, 14))
        q[:, 7] = math.pi / 2
        q[1, 0] = math.pi
        validator = PathValidator(MuJoCoCollisionCheck(m, d, obstacle_geoms=["table"]))
        for endpoint in q:
            validator.validate_pose(endpoint)
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*table"):
            JointTrajectory(q, [0, 1]).validate(LIMITS, start_q=q[0], path_validator=validator)
        np.testing.assert_array_equal(original, d.qpos)
        self.assertEqual(d.time, 9.)

    def test_interarm_and_table_tangency(self):
        m, d = self.scene()
        validator = PathValidator(MuJoCoCollisionCheck(m, d, obstacle_geoms=["table"]))
        pose = np.zeros(14)
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*tip0 / tip7"):
            validator.validate_pose(pose)
        pose[7] = math.pi / 2
        pose[0] = math.asin(.27 / .4)
        validator.validate_pose(pose)
        inflated = MuJoCoCollisionCheck(m, d, obstacle_geoms=["table"], clearance_m=.001)
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*table"):
            PathValidator(inflated).validate_pose(pose)

    def test_missing_or_invalid_scene_cannot_pass(self):
        m, d = self.scene()
        for obstacles in ([], ["missing"], ["tip0"]):
            with self.assertRaises(ValueError):
                MuJoCoCollisionCheck(m, d, obstacle_geoms=obstacles)
        d.qpos[0] = np.nan
        with self.assertRaises(ValueError):
            MuJoCoCollisionCheck(m, d, obstacle_geoms=["table"])

    def test_payload_follows_rotating_tool_and_release_refreshes_obstacles(self):
        m, d = self.scene()
        original = d.qpos.copy()
        check = MuJoCoCollisionCheck(m, d, obstacle_geoms=["table", "parcel"])
        validator = PathValidator(check)
        pose = np.zeros(14)
        pose[[0, 7]] = [.5, math.pi / 2]
        validator.validate_pose(pose)
        # attach must use the observed pose even after a different IK query.
        check.attach("payload", tool_body="hand0")
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*parcel / table"):
            validator.validate_pose(pose)
        np.testing.assert_array_equal(d.qpos, original)
        check.release(d)
        validator.validate_pose(pose)
        # After release the payload is an independently moving obstacle.
        d.joint("parcel").qpos[:3] = [-.4 + .4 * math.cos(.5), 0., .4 - .4 * math.sin(.5)]
        validator.validate_pose(pose)
        check.update_scene(d)
        with self.assertRaisesRegex(ValueError, "tip0 / parcel"):
            validator.validate_pose(pose)

    def test_dynamic_obstacle_between_two_clear_endpoints(self):
        m, d = self.scene()
        original = d.qpos.copy()
        q = np.zeros(14)
        q[7] = math.pi / 2

        def predict(t):
            return {"parcel": (0., 0., .3 + .4 * t * (1 - t), 1., 0., 0., 0.)}

        check = MuJoCoCollisionCheck(m, d, obstacle_geoms=["table", "parcel"], predict_obstacles=predict)
        validator = PathValidator(check)
        validator.validate_pose(q, 0.)
        validator.validate_pose(q, 1.)
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*parcel"):
            JointTrajectory([q, q], [0, 1]).validate(LIMITS, start_q=q, path_validator=validator)
        validator.validate_pose(q, 0.)
        np.testing.assert_array_equal(original, d.qpos)

    def test_payload_and_prediction_reject_invalid_pairs(self):
        m, d = self.scene()
        check = MuJoCoCollisionCheck(m, d, obstacle_geoms=["table", "parcel"])
        for kwargs in (dict(touch_geoms=["tip7"]), dict(support_tolerance_m={"tip0": .1}),
                       dict(support_tolerance_m={"table": -1.})):
            with self.assertRaises(ValueError):
                check.attach("payload", tool_body="hand0", **kwargs)
        check.attach("payload", tool_body="hand0")
        with self.assertRaises(ValueError):
            check.attach("payload", tool_body="hand0")
        for invalid in ({"tip0": [0.] * 7}, {"missing": [0.] * 7}, {"parcel": [0.] * 7}):
            check = MuJoCoCollisionCheck(m, d, obstacle_geoms=["parcel"], predict_obstacles=lambda t: invalid)
            with self.assertRaises(ValueError):
                check(np.zeros(14), 0.)

    @unittest.skipUnless(DACH.is_file(), "requires prepared V2.8.7 DACH model")
    def test_pickup_rig_carries_target_into_predicted_obstacle(self):
        from examples.tron2_pickup import build_scene, pose

        adapter = build_scene(DACH)
        m, d = adapter.model, adapter.data
        original = d.qpos.copy()
        start = adapter.read_state().positions
        path = JointTrajectory.rest_to_rest(start, pose(.82), 2., target_group=0)
        obstacles = ["target", "table", "distractor"]
        check = MuJoCoCollisionCheck(m, d, obstacle_geoms=obstacles)

        def attach(checker):
            checker.attach("target", tool_body="grip", touch_geoms=["grip_a", "grip_b"],
                           support_tolerance_m={"table": .0005})

        def validate(checker):
            path.validate(adapter.joint_limits, start_q=start, velocity_limits=adapter.velocity_limits,
                          acceleration_limits=np.full(7, 3.), jerk_limits=np.full(7, 10.),
                          path_validator=PathValidator(checker))

        # Clearance under the gripper is enough to pass unladen. The lower
        # edge of the carried target collides with the predicted distractor.
        attach(check)
        validate(check)
        check.release(d)
        dynamic = MuJoCoCollisionCheck(
            m, d, obstacle_geoms=obstacles,
            predict_obstacles=lambda t: {"distractor": (.043, .599, .694, 1., 0., 0., 0.)})
        validate(dynamic)
        attach(dynamic)
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*target / distractor"):
            validate(dynamic)
        np.testing.assert_array_equal(original, d.qpos)

    @unittest.skipUnless(DACH.is_file(), "requires prepared V2.8.7 DACH model")
    def test_dach_stock_collision_meshes(self):
        import mujoco as mj
        from tron2_sim.adapters import MuJoCoAdapter

        m = mj.MjModel.from_xml_path(str(DACH))
        d = mj.MjData(m)
        adapter = MuJoCoAdapter(m, d)
        validator = PathValidator(MuJoCoCollisionCheck(m, d, obstacle_geoms=["ground"]))
        q = np.zeros((2, 14))
        q[:, [0, 7]] = -1.
        q[1, [1, 8]] = [-.24, .24]
        validator.validate_pose(q[0])
        with self.assertRaisesRegex(ValueError, "COLLISION_PREDICTED.*grasper_L_Link / grasper_R_Link"):
            JointTrajectory(q, [0, 1]).validate(adapter.joint_limits, start_q=q[0],
                                               path_validator=validator, require_path_validator=True)


if __name__ == "__main__":
    unittest.main()

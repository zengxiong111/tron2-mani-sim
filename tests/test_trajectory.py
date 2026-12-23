"""Offline path preflight and interpolation tests, without a simulator."""

import unittest

import numpy as np

from tron2_sim.trajectory import JointTrajectory


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.limits = np.tile([-1., 1.], (16, 1))
        self.start = np.zeros(16)
        self.q = np.zeros((3, 7))
        self.q[:, 6] = [0, .1, .3]
        self.times = [0., .2, 1.]

    def test_nonuniform_knots_and_endpoint_hold(self):
        path = JointTrajectory(self.q, self.times, target_group=0)
        path.validate(self.limits, start_q=self.start)
        self.assertEqual(path.duration, 1.)
        for t, expected in [(-.1, 0), (0, 0), (.1, .05), (.2, .1), (.6, .2), (1, .3), (2, .3)]:
            with self.subTest(t=t):
                np.testing.assert_allclose(path.sample(t), [0.] * 6 + [expected], atol=1e-9, rtol=0)
        with self.assertRaisesRegex(ValueError, "finite"):
            path.sample(np.nan)

    def test_trajectory_cannot_be_modified_after_validation(self):
        v = np.zeros_like(self.q)
        path = JointTrajectory(self.q, self.times, v, 1)
        self.q[:] = 3
        self.times[2] = 9
        v[:] = 4
        self.assertEqual(path.duration, 1.)
        self.assertAlmostEqual(path.sample(.1)[-1], .05)
        for a in (path.positions, path.timestamps, path.velocities):
            with self.assertRaises(ValueError):
                a.setflags(write=True)

    def test_shape_and_time_checks(self):
        for t in ([0], [0, .2], [1, 2, 3], [0, .2, .2], [0, 2, 1],
                  [0, np.nan, 1], [0, .1, np.inf], [[0], [.2], [1]]):
            with self.subTest(t=t), self.assertRaises(ValueError):
                JointTrajectory(self.q, t, target_group=0)
        for g in (-1, True, 3, 2):
            with self.subTest(g=g), self.assertRaises(ValueError):
                JointTrajectory(self.q, self.times, target_group=g)
        for bad in (self.q[:, :6], np.full((3, 7), np.nan), self.q[..., None],
                    np.ones((3, 7), dtype=complex), np.zeros((3, 16))):
            with self.assertRaises(ValueError):
                JointTrajectory(bad, self.times, target_group=0)
            with self.assertRaises(ValueError):
                JointTrajectory(self.q, self.times, bad, 0)

    def test_right_and_dual_joint_limit_selection(self):
        right = JointTrajectory(self.q, self.times, target_group=1)
        left = JointTrajectory(self.q, self.times, target_group=0)
        dual = JointTrajectory(np.hstack((-self.q, self.q)), self.times)
        sample = dual.sample(.6)
        np.testing.assert_allclose(sample[[6, 13]], [-.2, .2], atol=1e-9)
        self.limits[13, 1] = .25
        left.validate(self.limits, start_q=self.start)
        for path in (right, dual):
            with self.assertRaisesRegex(ValueError, "JOINT_LIMIT"):
                path.validate(self.limits, start_q=self.start)
        self.limits[13, 1] = .5
        self.start[13] = .021
        left.validate(self.limits, start_q=self.start)
        with self.assertRaisesRegex(ValueError, "START_MISMATCH"):
            right.validate(self.limits, start_q=self.start)
        right.validate(self.limits, start_q=self.start, start_tolerance_rad=.025)

    def test_linear_and_cubic_speed_extrema(self):
        speeds = np.ones(16)
        speeds[13] = .49
        path = JointTrajectory(self.q, self.times, target_group=1)
        with self.assertRaisesRegex(ValueError, "VELOCITY_LIMIT"):
            path.validate(self.limits, start_q=self.start, velocity_limits=speeds)
        speeds[13] = .51
        path.validate(self.limits, start_q=self.start, velocity_limits=speeds)
        # Both endpoints have zero speed. The first segment peaks at .75 rad/s.
        cubic = JointTrajectory(self.q, self.times, np.zeros_like(self.q), 1)
        with self.assertRaisesRegex(ValueError, "VELOCITY_LIMIT"):
            cubic.validate(self.limits, start_q=self.start, velocity_limits=speeds)
        speeds[13] = .76
        cubic.validate(self.limits, start_q=self.start, velocity_limits=speeds)
        self.assertAlmostEqual(cubic.sample(.05)[-1], .015625)
        np.testing.assert_array_equal(cubic.sample(1.), self.q[-1])

    def test_internal_extrema_including_degenerate_quadratic(self):
        q = np.zeros((2, 7))
        for initial, final in [(5, -5), (8, 0), (0, 8), (-5, 5), (12, 12)]:
            v = np.zeros_like(q)
            v[:, 0] = [initial, final]
            path = JointTrajectory(q, [0, 1], v, 0)
            with self.subTest(velocities=(initial, final)), self.assertRaisesRegex(ValueError, "JOINT_LIMIT"):
                path.validate(self.limits, start_q=self.start)
        # Linear path represented as a cubic must not divide by zero.
        v[:] = 0
        v[:, 0] = .25
        q[1, 0] = .25
        JointTrajectory(q, [0, 1], v, 0).validate(self.limits, start_q=self.start)

    def test_host_checks_and_invalid_bounds(self):
        path = JointTrajectory(self.q, self.times, target_group=0)
        kwargs = dict(start_q=self.start, require_path_validator=True)
        with self.assertRaisesRegex(ValueError, "PATH_VALIDATOR_REQUIRED"):
            path.validate(self.limits, **kwargs)
        with self.assertRaisesRegex(ValueError, "PATH_REJECTED"):
            path.validate(self.limits, path_validator=lambda p: p.sample(.1)[-1] < .01, **kwargs)
        seen = []
        path.validate(self.limits, path_validator=seen.append, **kwargs)
        self.assertEqual(seen, [path])
        for bad in (np.zeros((16, 3)), self.limits[:, ::-1], np.full((16, 2), np.nan)):
            with self.assertRaises(ValueError):
                path.validate(bad, start_q=self.start)
        with self.assertRaises(ValueError):
            path.validate(self.limits, start_q=self.start, velocity_limits=np.zeros(16))
        with self.assertRaises(ValueError):
            path.validate(self.limits, start_q=self.start, start_tolerance_rad=np.nan)


class DynamicsTests(unittest.TestCase):
    def setUp(self):
        self.limits = np.tile([-2., 2.], (16, 1))
        self.start = np.zeros(16)
        self.target = np.zeros(7)
        self.target[-1] = 1.

    def test_rest_to_rest_derivatives_and_right_arm_selection(self):
        path = JointTrajectory.rest_to_rest(self.start, self.target, 3., target_group=1)
        np.testing.assert_allclose(path.sample(1.5), .5 * self.target, atol=1e-14)
        accel = np.full(16, .1)
        jerk = np.full(14, .1)
        accel[13], jerk[13] = 1., 2.
        path.validate(self.limits, start_q=self.start, acceleration_limits=accel,
                      jerk_limits=jerk, velocity_limits=np.full(7, .75))
        for what, allowed, reason in (("acceleration_limits", accel, "ACCELERATION_LIMIT"),
                                      ("jerk_limits", jerk, "JERK_LIMIT")):
            with self.subTest(limit=what), self.assertRaisesRegex(ValueError, reason):
                path.validate(self.limits, start_q=self.start, **{what: allowed * .999})

    def test_decimal_knots_at_analytic_limits(self):
        start = np.linspace(-.6, .6, 14)
        end = np.linspace(.59, -.59, 14)
        duration = 1.7
        path = JointTrajectory.rest_to_rest(start, end, duration)
        d = np.abs(end - start)
        path.validate(self.limits, start_q=start, velocity_limits=2.25 * d / duration,
                      acceleration_limits=9 * d / duration**2, jerk_limits=54 * d / duration**3)
        with self.assertRaisesRegex(ValueError, "VELOCITY_LIMIT"):
            path.validate(self.limits, start_q=start, velocity_limits=2.249999 * d / duration)

    def test_velocity_jumps_at_interior_or_held_endpoint(self):
        q = np.stack((self.start[:7], self.target, self.start[:7]))
        for v in (None, np.ones_like(q)):
            path = JointTrajectory(q, [0., .4, 1.], v, target_group=0)
            for what in ("acceleration_limits", "jerk_limits"):
                with self.assertRaisesRegex(ValueError, "VELOCITY_DISCONTINUITY"):
                    path.validate(self.limits, start_q=self.start, **{what: np.full(7, 1e5)})
        stationary = JointTrajectory(np.zeros_like(q), [0., .4, 1.], target_group=0)
        stationary.validate(self.limits, start_q=self.start, jerk_limits=np.ones(7))

    def test_jerk_rejects_acceleration_jump_even_if_segments_pass(self):
        # In the first case only the boundary holds are discontinuous.
        # In the second the outside accelerations are both zero but the
        # middle knot jumps from +1.5 to -1.5 rad/s².
        for q, v in (([0., .5], [0., 0.]), ([0., .25, .5], [0., .75, 0.])):
            path = JointTrajectory(np.outer(q, self.target), np.arange(len(q)),
                                   np.outer(v, self.target), 0)
            path.validate(self.limits, start_q=self.start, acceleration_limits=np.full(7, 3.))
            with self.assertRaisesRegex(ValueError, "ACCELERATION_DISCONTINUITY"):
                path.validate(self.limits, start_q=self.start, jerk_limits=np.full(7, 1e5))

    def test_invalid_limits_and_duration(self):
        for duration in (0., -1., np.inf):
            with self.assertRaises(ValueError):
                JointTrajectory.rest_to_rest(self.start, self.target, duration, target_group=0)
        path = JointTrajectory.rest_to_rest(self.start, self.target, 2., target_group=0)
        for what in ("acceleration_limits", "jerk_limits"):
            for bad in (np.ones(6), np.zeros(7), np.full(7, np.nan), np.full(7, np.inf)):
                with self.assertRaises(ValueError):
                    path.validate(self.limits, start_q=self.start, **{what: bad})


class PublicationTests(unittest.TestCase):
    def setUp(self):
        from contextlib import nullcontext
        from types import SimpleNamespace
        from tron2_sim.client import JointState
        from tron2_sim.runtime import ControlRuntime

        self.wall = 0.
        self.sent = []

        def send(q, target_group):
            self.sent.append((self.wall, target_group, q.copy()))
            if len(self.sent) == 1:
                self.wall += .087  # miss three wall slots before physics advances
            return True

        controller = SimpleNamespace(servo_stream=lambda: nullcontext(SimpleNamespace(servo_j=send)))
        idle = np.zeros(16)
        state = JointState(idle, idle, idle, idle)
        feedback = SimpleNamespace(command=SimpleNamespace(positions=idle), receive_count=1)
        self.runtime = ControlRuntime(controller, state, feedback, joint_limits=np.tile([-1., 1.], (16, 1)))
        self.addCleanup(self.runtime._io.shutdown)
        self.addCleanup(self.runtime._close)
        self.q = np.zeros((3, 14))
        self.q[:, 6] = [0., .1, .3]
        self.q[:, 13] = -self.q[:, 6]

    def test_skip_missed_wall_slots_and_hold_final_sim_target(self):
        from dataclasses import replace
        from types import SimpleNamespace
        from unittest.mock import patch

        path = JointTrajectory(self.q, [0., .2, 1.])
        self.runtime.submit_trajectory(path, rate_hz=40, hold_s=.1)
        action = self.runtime._action
        simulation = iter([0., .1, .2, .4, .6, .8, 1., 1.1])

        def advance(delay):
            self.assertGreater(delay, 0.)
            self.wall += delay
            self.runtime._frame = replace(self.runtime.snapshot(), sim_time_s=next(simulation))

        # Drive the real publisher synchronously with no background scheduling.
        fake = SimpleNamespace(monotonic=lambda: self.wall)
        with patch("tron2_sim.runtime.time", fake), patch.object(action.stop, "wait", advance):
            self.runtime._publish(action)
        self.assertEqual(action.missed, 3)
        wall, groups, values = zip(*self.sent)
        np.testing.assert_allclose(wall, [0., .1, .125, .15, .175, .2, .225, .25, .275])
        self.assertEqual(set(groups), {2})
        np.testing.assert_allclose(np.array(values)[:, 6], [0., 0., .05, .1, .15, .2, .25, .3, .3])
        np.testing.assert_array_equal(np.array(values)[:, 6], -np.array(values)[:, 13])

    def test_excessive_nominal_step_rejected_before_publication(self):
        path = JointTrajectory(self.q, [0., .2, 1.])
        with self.assertRaisesRegex(ValueError, "VELOCITY_LIMIT"):
            self.runtime.submit_trajectory(path, rate_hz=10, max_step_rad=.02)
        self.runtime.hold()
        self.assertEqual(self.sent, [])

    def test_rejected_path_does_not_occupy_slot_or_publish(self):
        for reason, times, change in [
            ("RETIME_REQUIRED", [0., .01, 1.], 0.),
            ("START_MISMATCH", [0., .2, 1.], .03),
            ("JOINT_LIMIT", [0., .2, 1.], 0.),
        ]:
            q = self.q.copy()
            q[0, 3] += change
            if reason == "JOINT_LIMIT":
                q[-1, 13] = 1.1
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError, reason):
                self.runtime.submit_trajectory(JointTrajectory(q, times))
            self.runtime.hold()
            self.assertEqual(self.sent, [])

    def test_runtime_checks_jerk_before_publication(self):
        path = JointTrajectory.rest_to_rest(self.q[0], self.q[-1], 1.)
        with self.assertRaisesRegex(ValueError, "JERK_LIMIT"):
            self.runtime.submit_trajectory(path, jerk_limits=np.ones(14))
        self.runtime.hold()
        self.assertEqual(self.sent, [])

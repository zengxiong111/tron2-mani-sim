"""Expose three images, TCP poses and proprioception from one simulation state."""

from importlib.util import find_spec
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

import numpy as np

from tron2_sim.backends import MODEL_XML
from tron2_sim.observation import CAMERAS, MuJoCoRGBD, RGBDFrame


class ProjectionTests(unittest.TestCase):
    def setUp(self):
        # Nontrivial rotation and translation. The principal point lies
        # between pixels for even dimensions.
        transform = np.array([[0., 0., 1., 1.], [-1., 0., 0., 2.],
                              [0., -1., 0., 3.], [0., 0., 0., 1.]])
        K = np.array([[100., 0., 3.5], [0., 100., 2.5], [0., 0., 1.]])
        self.frame = RGBDFrame(np.zeros((6, 8, 3)), np.full((6, 8), 2.), K, transform, .2)

    def test_metric_depth_optical_axes_and_round_trip(self):
        np.testing.assert_allclose(self.frame.to_world((3.5, 2.5)), [3., 2., 3.])
        np.testing.assert_allclose(self.frame.to_world((5.5, 3.5)), [3., 1.96, 2.98])
        uv = self.frame.to_pixel([3., 1.96, 2.98])
        np.testing.assert_allclose(uv, [5.5, 3.5])
        np.testing.assert_allclose(self.frame.to_world(uv, 1.), [2., 1.98, 2.99])

    def test_invalid_depth_and_out_of_image(self):
        frame = self.frame
        for depth in (0., -1., np.nan, np.inf):
            with self.assertRaises(ValueError):
                frame.to_world([3., 2.], depth)
        for pixel in ((-1, 1), (1, 6), (np.nan, 1)):
            with self.assertRaises(ValueError):
                frame.to_world(pixel)
        for point in ((0., 0., 0.), (np.inf, 0., 0.)):
            with self.assertRaises(ValueError):
                frame.to_pixel(point)


@unittest.skipUnless(find_spec("mujoco"), "requires optional MuJoCo Python package")
class ObservationTests(unittest.TestCase):
    @staticmethod
    def model():
        import mujoco as mj

        return mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <camera name="d455_depth" pos="0 0 1" fovy="90"/>
          <camera name="d405_right" pos="0 2 3"/>
          <site name="right_tcp"/>
          <body><joint name="roll"/><geom type="sphere" size=".1"/>
            <camera name="d405_left" pos="1 0 0"/>
            <site name="left_tcp" pos="1 0 -.1"/>
          </body>
        </worldbody></mujoco>""")

    def test_rig_rejects_invalid_layout_before_opening_gl(self):
        model = self.model()
        for args in (dict(cameras=CAMERAS[:2]), dict(cameras=CAMERAS[:1] * 3),
                     dict(tcp_sites=("left_tcp", "left_tcp")), dict(joints=("roll", "roll"))):
            with self.assertRaises(ValueError):
                MuJoCoRGBD(model, **args)
        model.cam_orthographic[0] = 1
        with self.assertRaisesRegex(ValueError, "perspective"):
            MuJoCoRGBD(model, joints=("roll",))

    def test_motion_during_render_does_not_shift_exposure_or_state(self):
        import mujoco as mj

        entered = threading.Event()
        release = threading.Event()

        class Renderer:
            depth = False

            def __init__(self, *args, **kwargs):
                pass

            def update_scene(self, data, camera):
                entered.set()
                if not release.wait(3):
                    raise TimeoutError
                self.value = CAMERAS.index(camera) + 1

            def render(self):
                if self.depth:
                    return np.full((6, 8), float(self.value))
                return np.full((6, 8, 3), self.value, np.uint8)

            def enable_depth_rendering(self):
                self.depth = True

            def disable_depth_rendering(self):
                self.depth = False

            def close(self):
                pass

        m = self.model()
        d = mj.MjData(m)
        d.qpos[0], d.qvel[0], d.time = np.pi / 2, .5, .04
        args = dict(episode_id=3, step_id=40, left_gripper={"opening": .25}, right_gripper={"opening": .75})
        with patch.object(mj, "Renderer", Renderer), MuJoCoRGBD(m, joints=("roll",)) as rig:
            future = rig.try_capture(d, **args)
            try:
                self.assertTrue(entered.wait(2))
                self.assertIsNone(rig.try_capture(d, **args))
                args["left_gripper"]["opening"] = 1.
                mj.mj_resetData(m, d)
            finally:
                release.set()
            obs = future.result(timeout=2)

        self.assertEqual((obs.episode_id, obs.step_id, obs.sim_time_s), (3, 40, .04))
        self.assertEqual(obs.left_gripper["opening"], .25)
        np.testing.assert_allclose(obs.joint_positions, [np.pi / 2])
        np.testing.assert_allclose(obs.joint_velocities, [.5])
        np.testing.assert_allclose(obs.left_tcp[:3, 3], [0., 1., -.1], atol=1e-12)
        np.testing.assert_allclose(obs.cameras["d405_left"].T_world_camera[:3, 3], [0., 1., 0.], atol=1e-12)
        np.testing.assert_allclose(obs.cameras["d455_depth"].K, [[3., 0., 3.5], [0., 3., 2.5], [0., 0., 1.]])
        for i, name in enumerate(CAMERAS, 1):
            frame = obs.cameras[name]
            self.assertEqual(frame.capture_time_s, obs.sim_time_s)
            np.testing.assert_array_equal(frame.rgb, i)
            np.testing.assert_array_equal(frame.depth_m, i)
        self.assertEqual(d.time, 0.)

    @unittest.skipUnless(os.getenv("TRON2_LIVE") == "1" and MODEL_XML["dach"].is_file(),
                         "requires DACH assets and a MuJoCo GL context")
    def test_rendered_marker_in_motion(self):
        from examples.rgbd_benchmark import run

        with TemporaryDirectory() as tmp:
            report = run(Path(tmp))
            self.assertTrue(report["passed"], report["max_errors"])
            self.assertEqual(len(list(Path(tmp).glob("frame-*.npz"))), 6)
            self.assertTrue(all(r["dq"][0] < 0 < r["dq"][7] for r in report["rows"][1:]))

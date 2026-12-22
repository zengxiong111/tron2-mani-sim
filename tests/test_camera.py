"""The render owner never observes live data, even when the GPU falls behind."""

from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import redirect_stderr
import io
import os
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from examples.benchmark_camera import wait_with_feedback
from examples.parallel_benchmark import options
from tron2_sim import MuJoCoCamera
from tron2_sim.backends.isaac import IsaacPlant


class CameraTests(unittest.TestCase):
    def test_bounded_capture_owns_gl_and_snapshot(self):
        entered, release = threading.Event(), threading.Event()
        owner = threading.get_ident()
        gl_threads = []
        model = object()
        data = SimpleNamespace(model=model, q=2)

        class Renderer:
            def __init__(self, *args, **kwargs):
                gl_threads.append(threading.get_ident())

            def update_scene(self, copy, camera):
                gl_threads.append(threading.get_ident())
                self.q = copy.q

            def render(self):
                gl_threads.append(threading.get_ident())
                return self.q

            def close(self):
                gl_threads.append(threading.get_ident())

        def snapshot(model, source, state, spec):
            self.assertEqual(threading.get_ident(), owner)
            state[0] = source.q

        def restore(model, dest, state, spec):
            entered.set()
            self.assertTrue(release.wait(2))
            self.assertIsNot(dest, data)
            dest.q = state[0]

        fake = SimpleNamespace(mjtState=SimpleNamespace(mjSTATE_INTEGRATION=1), Renderer=Renderer,
                               mj_stateSize=lambda *args: 1, MjData=lambda m: SimpleNamespace(),
                               mj_getState=snapshot, mj_setState=restore, mj_fwdPosition=lambda *args: None)
        with patch.dict(sys.modules, mujoco=fake), MuJoCoCamera(model) as camera:
            f = camera.try_capture(data)
            try:
                self.assertTrue(entered.wait(2))
                data.q = 9
                self.assertIsNone(camera.try_capture(data))
            finally:
                release.set()
            self.assertEqual(f.result(timeout=2), 2)
            self.assertEqual(camera.try_capture(data).result(timeout=2), 9)
            with self.assertRaisesRegex(ValueError, "share a model"):
                camera.try_capture(SimpleNamespace(model=object()))
            with ThreadPoolExecutor(1) as worker, self.assertRaisesRegex(RuntimeError, "physics thread"):
                worker.submit(camera.try_capture, data).result()
        self.assertEqual(len(set(gl_threads)), 1)
        self.assertNotEqual(gl_threads[0], owner)
        with self.assertRaisesRegex(RuntimeError, "closed"):
            camera.try_capture(data)
        camera.close()

    def test_slow_camera_skips_slots_and_keeps_feedback_live(self):
        clock = SimpleNamespace(t=0.)
        frame = Future()
        count = 0

        def tick():
            nonlocal count
            count += 1
            clock.t += .01
            if count == 28:
                frame.set_result(np.zeros((240, 320, 3), dtype=np.uint8))

        def snapshot():
            return SimpleNamespace(q=(0.,) * 16, episode_id=5, command_seq=count, sim_time_s=clock.t)

        env = SimpleNamespace(runtime=SimpleNamespace(hold=lambda: None, snapshot=snapshot),
                              loop=SimpleNamespace(tick=tick))
        capture = Mock(return_value=frame)
        row = {}
        with patch("examples.benchmark_camera.time", SimpleNamespace(monotonic=lambda: clock.t)):
            wait_with_feedback(env, row, capture, .25, 1.)
        capture.assert_called_once()
        self.assertEqual(row["skipped_frames"], 2)
        self.assertEqual(row["rendered_frames"], 1)
        self.assertEqual(row["wait_rx"], 28)
        self.assertAlmostEqual(row["wait_tick_max_ms"], 10.)

        for failure in (RuntimeError("render failed"), None):
            frame = Future()
            if failure:
                frame.set_exception(failure)
            else:
                frame.set_result(np.array([]))
            with patch("examples.benchmark_camera.time", SimpleNamespace(monotonic=lambda: clock.t)), \
                    self.assertRaisesRegex(RuntimeError, "render failed|missing RGB"):
                wait_with_feedback(env, {}, lambda: frame, .1, 1.)

    def test_inline_option_requires_mujoco_and_render(self):
        args = ["--matrix", "agent_wait", "--inline-render", "--backend"]
        self.assertTrue(options([*args, "mujoco", "--render"]).inline_render)
        for flags in (["mujoco"], ["isaac", "--render"]):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                options([*args, *flags])
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            options([*args, "mujoco", "--render", "--render-process"])

    @unittest.skipUnless(os.getenv("TRON2_LIVE") == "1", "requires a working MuJoCo GL context")
    def test_rgb_follows_snapshot_without_stepping_or_running_control(self):
        import mujoco as mj

        model = mj.MjModel.from_xml_string("""
            <mujoco><worldbody>
              <camera name="top" pos="0 0 2"/>
              <light pos="0 0 1.5"/>
              <body><joint type="slide" axis="1 0 0"/><geom type="sphere" size=".2"/></body>
            </worldbody></mujoco>
        """)
        data = mj.MjData(model)
        control = Mock()
        previous = mj.get_mjcb_control()
        self.addCleanup(mj.set_mjcb_control, previous)
        mj.set_mjcb_control(control)
        for process in (False, True):
            with self.subTest(process=process), MuJoCoCamera(model, camera="top", process=process) as camera:
                data.qpos[0] = -.4
                first = camera.try_capture(data)
                data.qpos[0] = .4
                left = first.result(timeout=10)
                right = camera.try_capture(data).result(timeout=10)
                self.assertEqual(left.shape, (240, 320, 3))
                self.assertGreater(left[:, :160].sum(), left[:, 160:].sum())
                self.assertGreater(right[:, 160:].sum(), right[:, :160].sum())
                self.assertEqual(data.time, 0.)
                self.assertEqual(data.qpos[0], .4)
        control.assert_not_called()

    def test_kit_shutdown_after_temporary_directory_error(self):
        plant = IsaacPlant.__new__(IsaacPlant)
        app = plant.app = Mock()
        plant.temp = Mock()
        plant.temp.cleanup.side_effect = OSError("cleanup")
        with self.assertRaises(OSError):
            plant.close()
        plant.close()
        app.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()

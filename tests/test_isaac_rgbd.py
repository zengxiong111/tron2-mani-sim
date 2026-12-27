"""Live RTX worker and bridge contracts, without starting Kit, QEMU or a robot."""

import base64
import io
import os
import unittest
from importlib.util import find_spec
from pathlib import Path
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

import numpy as np

from examples import isaac_rgbd as worker
from tron2_sim.backends import MODEL_XML
from tron2_sim.oem_gripper import DEFAULT_ROOT
from tron2_sim.oem_runtime import PREPARE

DAM = Path(os.environ.get("DAM_XML", MODEL_XML["dam"]))


def camera():
    return {
        "w": 64,
        "h": 48,
        "K": [[53.0, 0.0, 31.5], [0.0, 53.0, 23.5], [0.0, 0.0, 1.0]],
        "T": [[0, -1, 0, 1], [1, 0, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]],
    }


def sample():
    return {
        "step_id": 70,
        "sim_time_s": 0.07,
        "q": [*PREPARE, 0.78, 0],
        "base_pose": [-0.16, 0, 1.26, 0.8, 0, 0, 0.6],
        "mobile_q": [0.0] * 9,
        "mobile": {"lift_m": 0},
        "jaws_m": [0.034] * 4,
        "puck": [0.47, 0.14, 0.747, 1, 0, 0, 0],
        "openings": [1, 1],
        "requested_openings": [1, 1],
        "net_jaw_contacts_n": [0] * 4,
        "score": {"success": False},
        "contacts": [0, 0],
        "pad_forces_n": [[0, 0], [0, 0]],
    }


class CalibrationTests(unittest.TestCase):
    def test_centered_has_one_to_one_samples_and_correct_optical_axes(self):
        pose, (w, h), focal, (y, x) = worker.calibration(camera())
        np.testing.assert_array_equal(
            pose, [[0, 1, 0, 1], [1, 0, 0, 2], [0, 0, -1, 3], [0, 0, 0, 1]]
        )
        self.assertEqual(focal, 53)
        np.testing.assert_array_equal(x.ravel() - (w - 1) / 2, np.arange(64) - 31.5)
        np.testing.assert_array_equal(y.ravel() - (h - 1) / 2, np.arange(48) - 23.5)

    def test_offset_and_anisotropic_focal_lengths(self):
        for fx, fy in ((48, 55), (55, 48)):
            info = camera()
            info["K"] = [[fx, 0, 28.23], [0, fy, 26.92], [0, 0, 1]]
            _, dims, focal, (y, x) = worker.calibration(info)
            for axis, idx, n in ((0, x.ravel(), 64), (1, y.ravel(), 48)):
                self.assertGreaterEqual(idx.min(), 0)
                self.assertLess(idx.max(), dims[axis])
                self.assertTrue(np.all(np.diff(idx) > 0))
                rays = (idx - (dims[axis] - 1) / 2) / focal
                projected = rays * info["K"][axis][axis] + info["K"][axis][2]
                np.testing.assert_allclose(projected, np.arange(n), rtol=0, atol=0.5)

    def test_invalid_calibration(self):
        for field, i, j, bad in (
            ("K", 0, 0, 0),
            ("K", 0, 1, 0.2),
            ("T", 2, 2, -1),
            ("T", 3, 0, 0.1),
            ("T", 0, 3, np.nan),
        ):
            info = camera()
            info[field][i][j] = bad
            with self.subTest(field=field, i=i, j=j), self.assertRaises(ValueError):
                worker.calibration(info)

    @unittest.skipUnless(find_spec("PIL"), "requires Pillow")
    def test_rgb_and_optical_z_use_the_same_samples(self):
        from PIL import Image

        sensor = worker.Sensor.__new__(worker.Sensor)
        sensor.dims = (12, 8)
        sensor.pixels = np.ix_([2, 5], [1, 3, 6])
        sensor.rgb = Mock()
        sensor.depth = Mock()
        image = np.zeros((8, 12, 4), np.uint8)
        image[:, :, :3] = [200, 30, 50]
        depth = np.full((8, 12), 3.0)
        depth[sensor.pixels] = [[0.9586, np.inf, np.nan], [0, -1, 1.75]]
        sensor.rgb.get_data.return_value = image
        sensor.depth.get_data.return_value = depth
        result = sensor.capture()
        with Image.open(io.BytesIO(base64.b64decode(result["rgb"]))) as rgb:
            self.assertEqual((rgb.size, rgb.mode, rgb.format), ((3, 2), "RGB", "JPEG"))
            np.testing.assert_allclose(np.asarray(rgb)[0, 0], [200, 30, 50], atol=2)
        raw = base64.b64decode(result["depth"])
        self.assertEqual(raw[24:26], bytes([16, 0]))  # grayscale, 16 bits per sample
        with Image.open(io.BytesIO(raw)) as png:
            np.testing.assert_array_equal(np.asarray(png), [[959, 0, 0], [0, 0, 1750]])


class WorkerTests(unittest.TestCase):
    def test_live_subset_and_new_pose_every_request(self):
        server = worker.Worker.__new__(worker.Worker)
        server.apply = Mock()
        server.rep = Mock()
        server.app = Mock()
        server.subframes = 3
        server.stage = object()
        server.sensors = {}
        first = sample()
        first["cameras"] = {"head": camera(), "left_wrist": camera()}
        second = sample()
        second["puck"][0] = 0.25
        second["step_id"] = 71
        second["cameras"] = {"head": camera()}
        second["cameras"]["head"]["T"][0][3] = 2.5
        with patch.object(
            worker, "Sensor", side_effect=lambda *args: Mock(dims=args[-1])
        ) as sensor:
            for row in (first, second):
                out = server.capture(row)
                server.apply.assert_called_with(row)
                self.assertEqual(set(out), {"step_id", "frames"})
                self.assertEqual(out["step_id"], row["step_id"])
                self.assertEqual(out["frames"].keys(), row["cameras"].keys())
            self.assertEqual(sensor.call_count, 2)
        self.assertEqual(server.sensors["head"].capture.call_count, 2)
        self.assertEqual(server.sensors["left_wrist"].capture.call_count, 1)
        self.assertEqual(server.sensors["head"].update.call_args.args[0][0, 3], 2.5)
        self.assertEqual(server.rep.orchestrator.step.call_count, 2)
        for call in server.rep.orchestrator.step.call_args_list:
            self.assertEqual(call.kwargs["delta_time"], 0.0)
            self.assertTrue(call.kwargs["pause_timeline"])


@unittest.skipUnless(find_spec("scipy"), "bridge requires SciPy")
class BridgeTests(unittest.TestCase):
    def test_private_state_stays_in_the_worker_and_mismatched_frames_fail(self):
        from examples import native_bridge as bridge

        state = sample()
        request = {"op": "capture", "names": ["head"]}
        frame = {"rgb": "jpeg", "depth": "png"}
        for step, name in ((70, "head"), (71, "head"), (70, "right_wrist")):
            sensor = {"step_id": step, "frames": {name: frame}}
            with (
                patch.object(bridge, "camera_specs", return_value={"head": camera()}),
                patch.object(
                    bridge, "exchange", side_effect=[state, sensor]
                ) as exchange,
            ):
                if step != 70 or name != "head":
                    with self.assertRaises(ValueError):
                        bridge.handle(request, {}, None)
                    continue
                response = bridge.handle(request, {}, None)
                self.assertEqual(
                    exchange.call_args_list[0].args, ("isaac.sock", {"op": "state"})
                )
                path, payload = exchange.call_args.args
                self.assertEqual(path, "vision.sock")
                self.assertEqual(payload["puck"], state["puck"])
                self.assertNotIn("score", payload)
                self.assertFalse(
                    {"score", "puck", "contacts", "pad_forces_n"} & response.keys()
                )
                self.assertEqual(response["frames"]["head"], {**camera(), **frame})

    def test_joint_correction_is_applied_only_to_the_corrected_camera(self):
        from examples.native_bridge import camera_specs

        root = ET.fromstring(
            '<body name="base_Link"><body name="arm" pos="1 0 0"><joint name="proximal_roll_L_Joint" axis="0 0 1"/><body name="sensor" pos="1 0 0"/></body></body>'
        )
        row = sample()
        row["q"][1] = 0.0
        row["base_pose"] = [1, 2, 3, 1, 0, 0, 0]
        common = {
            "parent_link": "sensor",
            "T_parent_camera_cv": np.eye(4).tolist(),
            "camera_matrix": camera()["K"],
            "image_size": [64, 48],
            "joint_compensation": None,
        }
        correction = {"joint_name": "proximal_roll_L_Joint", "offset_rad": np.pi / 2}
        profile = {
            "cameras": {
                "left_wrist": {**common, "joint_compensation": correction},
                "head": common,
            }
        }
        specs = camera_specs(row, profile, root, ["left_wrist", "head"])
        np.testing.assert_allclose(np.array(specs["left_wrist"]["T"])[:3, 3], [2, 3, 3])
        np.testing.assert_allclose(np.array(specs["head"]["T"])[:3, 3], [3, 2, 3])
        self.assertEqual(row["q"][1], 0.0)

    @unittest.skipUnless(
        find_spec("mujoco")
        and DAM.is_file()
        and (DEFAULT_ROOT / "mujoco_meshes.json").is_file(),
        "requires OEM model and DAM XML",
    )
    def test_dam_fk_matches_mujoco_without_device_data(self):
        import mujoco as mj

        from examples.native_bridge import camera_specs
        from tron2_sim.oem_camera import camera_pose_cv, camera_profile
        from tron2_sim.oem_gripper import load_oem_model, set_oem_pose

        m = load_oem_model(cameras=True, calibration="nominal")
        d = mj.MjData(m)
        profile = camera_profile(m)
        root = ET.parse(DAM).find("worldbody/body[@name='base_Link']")
        rng = np.random.default_rng(42)
        for _ in range(5):
            row = sample()
            row["q"] = (np.asarray(row["q"]) + rng.uniform(-0.18, 0.18, 16)).tolist()
            d.qpos[:7] = row["base_pose"]
            set_oem_pose(m, d, row["q"], [1.0, 1.0])
            for name, spec in camera_specs(row, profile, root, worker.NAMES).items():
                np.testing.assert_allclose(
                    spec["T"], camera_pose_cv(m, d, name), atol=1e-7, rtol=0
                )

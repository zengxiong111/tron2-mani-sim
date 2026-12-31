"""Offline DAM checks. The final test also runs physics if prepared locally."""

from importlib.util import find_spec
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import numpy as np

from examples.mobile import run as run_mobile
from tron2_sim import MobileClient, NAMES
from tron2_sim.backends import MODEL_XML, create_plant, motor_order
from tron2_sim.backends.isaac import IsaacPlant, robot_articulation, robot_xml
from tron2_sim.mobile import MOBILE_NAMES, MobileBase
from tron2_sim.mobile_service import mobile_service


# Minimal geometry for unit tests without simulator packages or firmware.
XML = """<mujoco>
  <compiler meshdir="../meshes"/>
  <worldbody>
    <geom type="plane"/>
    <body name="base_Link" pos="0 0 1">
      <joint type="free"/>
      <inertial mass="20"/>
      <body name="lift_platform_Link" pos="-0.1 0 0">
        <inertial mass="5"/>
        <body name="lift_stand_Link" pos="-0.1 0 -0.8">
          <joint name="lift_Joint" type="slide" range="0 0.611"/>
          <inertial mass="30"/>
          <body name="chassis_Link" pos="0 0 -0.2">
            <body name="steering_L_F_Link" pos="0.2 0.15 0">
              <body name="wheel_L_F_Link"><geom type="cylinder" size="0.06 0.02"/></body>
            </body>
            <body name="steering_R_F_Link" pos="0.2 -0.15 0"/>
            <body name="steering_L_B_Link" pos="-0.2 0.15 0"/>
            <body name="steering_R_B_Link" pos="-0.2 -0.15 0"/>
          </body>
        </body>
      </body>
    </body>
    <body name="target"/>
  </worldbody>
  <sensor/>
</mujoco>"""


class MobileTests(unittest.TestCase):
    def setUp(self):
        self.q = np.zeros(9)
        self.v = np.zeros(9)
        limits = np.array([[-1000, 1000]] + [[-10, 10]] * 8)
        self.mobile = MobileBase(ET.fromstring(XML), limits, lambda: (
            self.q, self.v, np.array([1, 2, 1]), np.array([1, 0, 0, 1]) / np.sqrt(2),
        ))

    def step(self):
        return self.mobile.effort(self.q, self.v, 0.001)

    def test_motor_order(self):
        self.assertEqual(motor_order(NAMES[::-1], None), ("dach", NAMES))
        names = NAMES + MOBILE_NAMES
        self.assertEqual(len(names), 25)
        self.assertEqual(motor_order(names[::-1], None), ("dam", names))
        for invalid in (NAMES, names[:-1], names + ("extra",), names[:-1] + (names[0],)):
            with self.assertRaises(ValueError):
                motor_order(invalid, "dam")

    def test_forward_reverse_and_brake(self):
        for speed in (0.1, -0.1):
            self.mobile.set_velocity(speed, 0, 0)
            effort = self.step()
            np.testing.assert_allclose(effort[1:5], 0)
            self.assertTrue(np.all(speed * effort[5:] > 0))
        self.mobile.set_velocity(0, 0, 0)
        self.v[5:] = 2.0
        self.assertTrue(np.all(self.step()[5:] < 0))

    def test_strafe_turn_and_limits(self):
        self.mobile.set_velocity(0, 0.2, 0)
        self.q[1:5] = np.pi / 2
        self.assertTrue(np.all(self.step()[5:] > 0))
        self.q[:] = 0
        self.mobile.set_velocity(0, 0, 0.5)
        effort = self.step()
        np.testing.assert_array_equal(np.sign(effort[1:5]), [-1, 1, 1, -1])
        np.testing.assert_array_equal(np.sign(effort[5:]), [-1, 1, -1, 1])
        self.v[:] = 500
        np.testing.assert_array_equal(self.step(), self.mobile.limits[:, 0])
        with self.assertRaises(ValueError):
            self.mobile.set_velocity(0, np.inf, 0)

    def test_profiled_departure_keeps_speed_feedback_and_joint_limits(self):
        # Near-transverse wheels, followed by a diagonal departure command.
        self.q[1:5] = [1.83, 1.82, 1.83, 1.84]
        self.mobile.profile_steering()
        self.mobile.set_velocity(-0.1023, 0.0627, 0)
        at_rest = self.step()[1:5]
        self.assertTrue(np.all((at_rest > 0) & (at_rest < 9.99)))
        self.v[1:5] = 4
        np.testing.assert_allclose(self.step()[1:5], at_rest - 4 * 1.15)
        self.v[1:5] = 30
        np.testing.assert_allclose(self.step()[1:5], -10)
        with self.assertRaises(ValueError):
            self.mobile.profile_steering()
        self.mobile.reset()
        self.v.fill(0)
        self.mobile.set_velocity(-0.1023, 0.0627, 0)
        np.testing.assert_allclose(self.step()[1:5], 10)

    def test_profiled_rate_decays_near_target_and_brakes(self):
        self.mobile.profile_steering()
        self.mobile.set_velocity(-0.12, 0, 0)
        self.q[1:5] = np.pi - 0.001
        np.testing.assert_allclose(self.step()[1:5], 0.155, atol=0.0001)
        self.mobile.set_velocity(0, 0, 0)
        self.v[1:5] = 1
        self.assertTrue(np.all(self.step()[1:5] < 0))

    def test_lift_and_world_frames(self):
        self.assertAlmostEqual(self.step()[0], -25 * 9.81)
        self.mobile.set_lift(0.2)
        self.assertAlmostEqual(self.step()[0], -25 * 9.81 + 25000 * 0.00012)
        for invalid in (-1, 0.612, np.nan):
            with self.assertRaises(ValueError):
                self.mobile.set_lift(invalid)
        self.q[0] = 0.2
        state = self.mobile.state()
        np.testing.assert_allclose(state.chassis_pose[:3], [1, 1.8, 0.2])
        self.assertAlmostEqual(state.yaw, np.pi / 2)

    def test_reset_clears_mobile_targets_and_integrator(self):
        initial = self.step()
        self.mobile.set_lift(0.15)
        self.mobile.set_velocity(0.2, 0.1, -0.1)
        for _ in range(10):
            self.step()
        self.mobile.reset()
        np.testing.assert_array_equal(self.step(), initial)

    def test_mobile_service(self):
        with mobile_service(self.mobile, 0) as server:
            client = MobileClient(port=server.server_address[1])
            client.set_velocity(0.1, 0, 0)
            client.set_lift(0.1)
            self.assertTrue(np.all(self.step()[5:] > 0))
            self.q[0] = 0.1
            server.snapshot = self.mobile.state()
            self.assertAlmostEqual(client.state().lift, 0.1)
            with self.assertRaises(RuntimeError):
                client.set_lift(5)
            client.set_velocity(0, 0, 0)
            np.testing.assert_allclose(self.step()[5:], 0)

    def test_stop_check_captures_transient_before_final_sample(self):
        plant = SimpleNamespace(mobile=self.mobile, time=0.0)

        def tick():
            plant.time = round(plant.time + 0.01, 2)
            self.v[-1] = {6.5: 1.0, 6.7: -0.2}.get(plant.time, 0.0)

        metrics = run_mobile(plant, tick)
        self.assertEqual(metrics["stopped_max_wheel_rad_s"], 0.0)
        self.assertEqual(metrics["stop_window_peak_rad_s"], 0.2)

    def test_isaac_ignores_importer_world_articulation(self):
        robot = "/World/TRON2/base_Link/base_Link"
        world = "/World/TRON2/worldBody"
        self.assertEqual(robot_articulation([world, robot]), robot)
        self.assertEqual(robot_articulation([robot, world, "/World/other/base_Link/root"]), robot)
        for invalid in ([world], [robot, "/World/TRON2/base_Link/other"]):
            with self.assertRaises(RuntimeError):
                robot_articulation(invalid)

    def test_isaac_derivative(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, dest = Path(tmp) / "robot.xml", Path(tmp) / "import.xml"
            source.write_text(XML)
            for mobile in (False, True):
                robot_xml(source, dest, mobile=mobile)
                root = ET.parse(dest)
                self.assertIsNone(root.find("sensor"))
                self.assertEqual(len(root.find("worldbody")), 1)
                base = root.find("worldbody/body")
                self.assertEqual(base.get("pos"), "0 0 1" if mobile else "0 0 0")
                self.assertEqual(base.find("joint[@type='free']") is not None, mobile)

    def test_parallel_isaac_imports_have_private_mesh_directories(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "xml").mkdir()
            (root / "meshes").mkdir()
            (root / "meshes" / "test.STL").write_bytes(b"mesh")
            source = root / "xml" / "robot.xml"
            source.write_text(XML.replace("<worldbody>", '<asset><mesh file="test.STL"/></asset><worldbody>'))
            for worker in ("first", "second"):
                output = root / worker / "import.xml"
                output.parent.mkdir()
                robot_xml(source, output, mobile=False)
                meshdir = output.parent / ET.parse(output).find("compiler").get("meshdir")
                self.assertEqual(meshdir.parent, output.parent)
                self.assertEqual((meshdir / "test.STL").read_bytes(), b"mesh")
                (meshdir / "test_tmp").mkdir()
            self.assertFalse((root / "meshes" / "test_tmp").exists())

    def test_isaac_effort_order_and_arm_feedback(self):
        # Exercise the adapter independently of Kit and the PhysX runtime.
        plant = IsaacPlant.__new__(IsaacPlant)
        plant.soft_reset = False
        plant.robot, plant.world = Mock(), Mock()
        plant.indices = np.arange(25)[::-1]
        plant.qpos, plant.qvel = np.zeros(25), np.zeros(25)
        plant.mobile, plant.time = self.mobile, 0
        plant.robot.get_joint_velocities.return_value = np.arange(25, dtype=float)
        plant.robot.get_joint_positions.return_value = np.arange(25, dtype=float) / 10
        plant.mobile.set_velocity(0.1, 0, 0)
        plant.step(np.ones(16), np.ones(16) * 2)
        call = plant.robot.set_joint_efforts.call_args
        np.testing.assert_array_equal(call.kwargs["joint_indices"], plant.indices)
        np.testing.assert_array_equal(call.args[0][:16], 3)
        self.assertAlmostEqual(call.args[0][16], -25 * 9.81)
        self.assertTrue(np.all(call.args[0][21:] > 0))
        q, v, acc, effort = plant.state().arrays()
        np.testing.assert_array_equal(q, np.arange(16) / 10)
        np.testing.assert_array_equal(v, np.arange(16))
        np.testing.assert_array_equal(acc, v / plant.dt)
        np.testing.assert_array_equal(effort, np.ones(16))
        plant._initial_xyz = np.array([0., 0., 1.])
        plant.reset()
        plant.world.reset.assert_called_once_with(soft=False)
        plant.robot.set_linear_velocity.assert_called_once()
        plant.robot.set_angular_velocity.assert_called_once()
        np.testing.assert_array_equal(plant.robot.set_joint_efforts.call_args.args[0], np.zeros(25))
        self.assertEqual(plant.time, 0)
        for array in plant.state().arrays()[1:]:
            np.testing.assert_array_equal(array, np.zeros(16))

    def test_mobile_manifest(self):
        files = json.loads(Path("runtime/manifest.json").read_text())["mobile_model"]
        self.assertEqual(len(files), 43)
        self.assertTrue(all(p.startswith("etc/robot_description/tron2a/DAM_TRON2A/") for p in files))
        self.assertEqual(files["etc/robot_description/tron2a/DAM_TRON2A/xml/robot.xml"],
                         "9c21f6847ab27e680707453fd649770c3ba6444be49a0d4b02215e0a3f3eceb4")

    @unittest.skipUnless(find_spec("mujoco") and MODEL_XML["dam"].is_file(),
                         "requires MuJoCo and a prepared DAM model")
    def test_mujoco_mobile_plant(self):
        import mujoco as mj

        plant = create_plant("mujoco", MODEL_XML["dam"])
        self.addCleanup(plant.close)
        self.assertEqual(plant.variant, "DAM_TRON2A")
        self.assertEqual(plant.limits.shape, (16, 2))
        start = plant.mobile.state()
        plant.mobile.set_velocity(0.15, 0, 0)
        plant.mobile.set_lift(0.05)
        for _ in range(900):
            plant.step(plant.data.qfrc_bias[plant.vi], np.zeros(16))
        state = plant.mobile.state()
        self.assertGreater(state.chassis_pose[0] - start.chassis_pose[0], 0.08)
        self.assertAlmostEqual(state.lift, 0.05, delta=0.002)
        self.assertAlmostEqual(start.base_pose[2] - state.base_pose[2], 0.05, delta=0.005)
        mj.mj_forward(plant.model, plant.data)
        np.testing.assert_allclose(state.chassis_pose[:3], plant.data.body("chassis_Link").xpos, atol=1e-6)
        self.assertEqual(plant.state().arrays()[0].shape, (16,))
        self.assertEqual(plant.warning_count, 0)
        plant.data.qfrc_applied[:] = 3
        plant.reset()
        self.assertEqual(plant.time, 0)
        np.testing.assert_array_equal(plant.data.qfrc_applied, 0)
        np.testing.assert_array_equal(plant.data.qvel, 0)
        np.testing.assert_array_equal(plant.mobile.state().chassis_pose, start.chassis_pose)
        np.testing.assert_array_equal(plant.state().positions[[3, 10]], [-0.065, -0.05])

from contextlib import contextmanager
import json
import socketserver
import struct
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tron2_sim import ControllerClient, JointState, MotorBridge, MotorCommand
from tron2_sim import protocol
from tron2_sim import motion


@contextmanager
def listener(handler):
    with socketserver.TCPServer(("127.0.0.1", 0), handler) as server:
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join()


class FakeMotor(socketserver.BaseRequestHandler):
    def handle(self):
        wire = protocol.read_exact(self.request, protocol.STATE_PACKET.size)
        magic, seq, stamp, *state = protocol.STATE_PACKET.unpack(wire)
        self.server.received = (magic, state)
        arrays = [np.zeros(16), np.zeros(16), np.ones(16), np.ones(16) * 2, np.ones(16) * 3]
        payload = protocol.HEADER.pack(42, 0, 0, 0) + protocol.NAME_WIRE
        payload += b"".join(protocol.ARRAY.pack(16, *a) for a in arrays)
        payload += struct.pack("<I16BI", 16, *([0] * 16), 16)
        self.request.sendall(
            protocol.ACK.pack(b"CMD2", seq, stamp, 1, 1, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
            + struct.pack("<H", len(payload)) + payload
        )


class FakeService(socketserver.StreamRequestHandler):
    def handle(self):
        while (line := self.rfile.readline()):
            request = json.loads(line)
            self.server.received = request
            if request["op"] == "status":
                response = {"ok": True, "ready": True, "firmware": "2.8.7", "servo_ready": True}
            elif request["op"] in ("servo_j", "servo_p"):
                response = {"ok": True, "published": True}
            elif request["op"] == "get_ee_pose":
                response = {"ok": True, "count": 24, "poses": [[0.4, 0.2, -0.2, 1, 0, 0, 0],
                                                     [0.4, -0.2, -0.2, 1, 0, 0, 0]]}
            elif request["op"] == "get_joint_state":
                response = {"ok": True, "count": 78, **{key: [0.0] * 16 for key in (
                    "positions", "velocities", "accelerations", "efforts",
                )}}
            else:
                response = {"ok": True, "result": {"success": 1, "message": "accepted"}}
            self.wfile.write(json.dumps(response).encode("utf-8") + b"\n")


class ClientTests(unittest.TestCase):
    def test_state_and_command_round_trip(self):
        q = np.arange(16) / 10
        zero = np.zeros(16)
        with listener(FakeMotor) as server, MotorBridge(port=server.server_address[1]) as bridge:
            feedback = bridge.exchange(JointState(q, zero, zero, zero))
            self.assertEqual(server.received[0], b"STS1")
            np.testing.assert_allclose(server.received[1][:16], q, atol=1e-6)
            self.assertEqual(feedback.command.sequence, 42)
            self.assertEqual(feedback.left_ee_xyz, (0.1, 0.2, 0.3))
            effort = feedback.command.effort(q, zero, np.tile([-1, 1], (16, 1)))
            np.testing.assert_allclose(effort, np.clip(1 - 2 * q, -1, 1))

    def test_control_service_round_trip(self):
        with listener(FakeService) as server:
            controller = ControllerClient(port=server.server_address[1])
            self.assertTrue(controller.wait_ready(timeout=1)["ready"])
            self.assertEqual(controller.move_j(np.zeros(14), 1.5)["success"], 1)
            self.assertEqual(server.received, {
                "op": "move_j", "positions": [0.0] * 14, "duration": 1.5, "target_group": 2,
            })

    def test_cartesian_and_servo_client(self):
        pose = [0.4, 0.2, -0.2, 1, 0, 0, 0]
        with listener(FakeService) as server:
            controller = ControllerClient(port=server.server_address[1])
            self.assertTrue(controller.wait_ready(timeout=1, servo=True)["servo_ready"])
            self.assertEqual(controller.move_p(pose, 2, 0)["success"], 1)
            self.assertEqual(server.received["target_group"], 0)
            self.assertEqual(controller.move_l(pose, 1, 0)["success"], 1)
            self.assertEqual(server.received["waypoints"][0]["poses"], pose)
            self.assertEqual(controller.move_l(pose, target_group=0, speed=0.04)["success"], 1)
            self.assertEqual(server.received["waypoints"][0]["execution_duration"], 0.0)
            self.assertEqual(server.received["waypoints"][0]["execution_speed"], 0.04)
            self.assertEqual(controller.get_ee_pose().shape, (2, 7))
            self.assertEqual(len(controller.get_joint_state().positions), 16)
            fk, state = controller.get_ee_sample(), controller.get_joint_sample()
            self.assertEqual((fk.count, state.count), (24, 78))
            self.assertGreater(state.host_rx_ns, fk.host_rx_ns)
            with controller.servo_stream() as stream:
                self.assertTrue(stream.servo_j([0.0] * 7, 1))
                self.assertEqual(server.received["target_group"], 1)
                self.assertTrue(stream.servo_p(pose, 0))
                self.assertEqual(server.received["poses"], pose)

    def test_reject_invalid_shapes(self):
        controller = ControllerClient()
        with self.assertRaises(ValueError):
            controller.move_j([0] * 13)
        with self.assertRaises(ValueError):
            controller.move_j([0] * 14, float("nan"))
        with self.assertRaises(ValueError):
            JointState([0] * 16, [0] * 16, [0] * 16, [0] * 15).arrays()

    def test_guest_validates_joint_limits(self):
        with patch.dict("sys.modules", {"mros_io": protocol, "motion": motion}):
            from runtime.control_server import validate_goal
            validate_goal([0.0] * 14, 2, [(-1, 1)] * 14)
            with self.assertRaises(ValueError):
                validate_goal([2.0] + [0.0] * 13, 2, [(-1, 1)] * 14)

    def test_motion_wire_and_validation(self):
        values = protocol.pack_servo(motion.SERVO_J, 0, [0.0] * 7)
        self.assertEqual(struct.unpack_from("<III", values), (0, 0, 9))
        self.assertEqual(struct.unpack_from("<9d", values, 12), (0.0,) * 9)
        self.assertEqual((motion.MOVE_J, motion.MOVE_L, motion.MOVE_P), (0, 1, 3))
        frame = b"base_Link"
        raw = protocol.HEADER.pack(1, 0, 0, len(frame)) + frame
        raw += struct.pack("<I14d", 2, 1, 2, 3, 0, 0, 0, 1, 4, 5, 6, 0, 0, 0, 1)
        self.assertEqual(protocol.decode_pose_array(raw), ((1, 2, 3, 1, 0, 0, 0), (4, 5, 6, 1, 0, 0, 0)))
        with self.assertRaises(ValueError):
            motion.cartesian_waypoint([0.0] * 7, target_group=0)
        with self.assertRaises(ValueError):
            motion.timing(1, 1, 0)

    def test_manifest_pins_official_release(self):
        manifest = json.loads(Path("runtime/manifest.json").read_text())
        self.assertEqual(manifest["sha256"], "79da6d7ef144803e5cb2b62dc765e3eb10d970356d6f719b0ecf357c017f4ae4")
        self.assertEqual(len(manifest["controller"]), 33)
        self.assertEqual(len(manifest["model"]), 28)
        self.assertEqual(len(manifest["debian_arm64"]), 29)


if __name__ == "__main__":
    unittest.main()

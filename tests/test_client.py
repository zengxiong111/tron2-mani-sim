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
        request = json.loads(self.rfile.readline())
        self.server.received = request
        if request["op"] == "status":
            response = {"ok": True, "ready": True, "firmware": "2.8.7"}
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
                "op": "move_j", "positions": [0.0] * 14, "duration": 1.5,
            })

    def test_reject_invalid_shapes(self):
        controller = ControllerClient()
        with self.assertRaises(ValueError):
            controller.move_j([0] * 13)
        with self.assertRaises(ValueError):
            controller.move_j([0] * 14, float("nan"))
        with self.assertRaises(ValueError):
            JointState([0] * 16, [0] * 16, [0] * 16, [0] * 15).arrays()

    def test_guest_validates_joint_limits(self):
        with patch.dict("sys.modules", {"mros_io": protocol}):
            from runtime.control_server import validate_goal
            validate_goal([0.0] * 14, 2, [(-1, 1)] * 14)
            with self.assertRaises(ValueError):
                validate_goal([2.0] + [0.0] * 13, 2, [(-1, 1)] * 14)

    def test_manifest_pins_official_release(self):
        manifest = json.loads(Path("runtime/manifest.json").read_text())
        self.assertEqual(manifest["sha256"], "79da6d7ef144803e5cb2b62dc765e3eb10d970356d6f719b0ecf357c017f4ae4")
        self.assertEqual(len(manifest["controller"]), 33)
        self.assertEqual(len(manifest["model"]), 28)
        self.assertEqual(len(manifest["debian_arm64"]), 29)


if __name__ == "__main__":
    unittest.main()

"""MoveJ service for the single disposable ARM64 simulation guest."""

import json
import math
from pathlib import Path
import socketserver
import subprocess
import xml.etree.ElementTree as ET

from mros_io import CONTROL_PORT, NAMES, require_sandbox


READY = Path("/tmp/hil-ready")
URDF = Path("/opt/limx/install/etc/robot_description/tron2a/DACH_TRON2A/urdf/robot.urdf")


def joint_limits():
    root = ET.parse(URDF).getroot()
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    return [
        (float(joints[name].find("limit").attrib["lower"]),
         float(joints[name].find("limit").attrib["upper"]))
        for name in NAMES[:14]
    ]


def validate_goal(q, duration, limits):
    if not isinstance(q, list) or len(q) != 14:
        raise ValueError("MoveJ requires 14 arm joint positions")
    for value, (lower, upper), name in zip(q, limits, NAMES):
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{name}: expected a finite angle in radians")
        if not lower - 1e-6 <= value <= upper + 1e-6:
            raise ValueError(f"{name}: angle outside [{lower}, {upper}] rad")
    if type(duration) not in (int, float) or not math.isfinite(duration) or not 0 < duration <= 60:
        raise ValueError("duration must be in (0, 60] seconds")


def move_j(q, duration):
    message = {
        "motion_type": 0,
        "waypoints": [{
            "target_group": 2,
            "execution_duration": duration,
            "execution_speed": 0,
            "execution_acc": 0,
            "blending_radius": 0,
            "joint_positions": q,
            "poses": [],
        }],
    }
    result = subprocess.run(
        ["mrosservice", "call", "/arm/move/cmd", "controller_msgs/Move", json.dumps(message)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=12,
    )
    print(result.stdout, end="", flush=True)
    if result.returncode:
        raise RuntimeError(f"mrosservice exited {result.returncode}")
    for line in result.stdout.splitlines():
        if "response:" in line:
            response = json.loads(line.split("response:", 1)[1].strip())
            if response.get("success") != 1:
                raise RuntimeError(str(response))
            return response
    raise RuntimeError("missing MoveJ service response")


class RequestHandler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(3)
        try:
            raw = self.rfile.readline(16385)
            if not raw or len(raw) > 16384 or not raw.endswith(b"\n"):
                raise ValueError("invalid request")
            request = json.loads(raw)
            if not isinstance(request, dict):
                raise ValueError("expected a request object")
            operation = request.get("op")
            if operation == "status":
                response = {"ok": True, "ready": READY.is_file(), "firmware": "2.8.7"}
            elif operation == "move_j":
                if not READY.is_file():
                    raise RuntimeError("controller is not ready")
                q = request.get("positions")
                duration = request.get("duration")
                validate_goal(q, duration, self.server.limits)
                response = {"ok": True, "result": move_j(q, duration)}
            else:
                raise ValueError("unknown operation")
        except (ValueError, RuntimeError, OSError, subprocess.SubprocessError) as exc:
            response = {"ok": False, "error": str(exc)}
        self.wfile.write(json.dumps(response).encode("utf-8") + b"\n")


class ControlServer(socketserver.TCPServer):
    allow_reuse_address = True

    def __init__(self):
        require_sandbox()
        self.limits = joint_limits()
        super().__init__(("0.0.0.0", CONTROL_PORT), RequestHandler)

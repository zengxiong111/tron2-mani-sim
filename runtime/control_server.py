"""Arm motion and measured state service for the disposable ARM64 guest."""

import json
import os
from pathlib import Path
import socketserver
import subprocess
import threading
import xml.etree.ElementTree as ET

from mros_io import CONTROL_PORT, NAMES, require_sandbox
from motion import (
    MOVE_J, MOVE_L, MOVE_P, SERVO_J, SERVO_P,
    cartesian_poses, cartesian_waypoint, joint_positions, joint_waypoint,
)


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
    joint_waypoint(q, duration, limits=limits)


def move_service(motion_type, waypoints):
    message = {
        "motion_type": motion_type,
        "waypoints": waypoints,
    }
    result = subprocess.run(
        ["mrosservice", "call", "/arm/move/cmd", "controller_msgs/Move", json.dumps(message)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=90,
    )
    print(result.stdout, end="", flush=True)
    if result.returncode:
        raise RuntimeError(f"mrosservice exited {result.returncode}")
    for line in result.stdout.splitlines():
        if "response:" in line:
            response = json.loads(line.split("response:", 1)[1].strip())
            if not isinstance(response, dict) or response.get("success") != 1:
                raise RuntimeError(str(response))
            return response
    raise RuntimeError("missing Move service response")


def parse_waypoints(waypoints):
    if not isinstance(waypoints, list) or not 1 <= len(waypoints) <= 64:
        raise ValueError("MoveL requires between 1 and 64 waypoints")
    result = []
    for waypoint in waypoints:
        if not isinstance(waypoint, dict) or waypoint.get("joint_positions", []) != []:
            raise ValueError("MoveL waypoints must contain Cartesian poses")
        result.append(cartesian_waypoint(
            waypoint.get("poses"), waypoint.get("target_group", 2),
            waypoint.get("execution_duration", 0), waypoint.get("execution_speed", 0),
            waypoint.get("execution_acc", 0), waypoint.get("blending_radius", 0),
        ))
    return result


class RequestHandler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(5)
        while True:
            try:
                raw = self.rfile.readline(16385)
                if not raw or len(raw) > 16384 or not raw.endswith(b"\n"):
                    return
            except OSError:
                return
            try:
                request = json.loads(raw)
                if not isinstance(request, dict):
                    raise ValueError("expected a request object")
                response = {"ok": True, **self.server.dispatch(request)}
            except (ValueError, RuntimeError, OSError, subprocess.SubprocessError) as exc:
                response = {"ok": False, "error": str(exc)}
            try:
                self.wfile.write(json.dumps(response).encode("utf-8") + b"\n")
            except OSError:
                return


class ControlServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True

    def __init__(self, bus):
        require_sandbox()
        self.limits = joint_limits()
        self.bus = bus
        self.session = os.environ.get("HIL_SESSION")
        self.move_lock = threading.Lock()
        super().__init__(("0.0.0.0", CONTROL_PORT), RequestHandler)

    def dispatch(self, request):
        if request.get("session") != self.session:
            raise RuntimeError("wrong or expired simulation session")
        operation = request.get("op")
        if operation == "status":
            return {
                "ready": READY.is_file(), "firmware": "2.8.7",
                "servo_ready": bool(self.bus.pub_ok(self.bus.servo)),
            }
        if not READY.is_file():
            raise RuntimeError("controller is not ready")
        if operation == "get_ee_pose":
            snapshot = self.bus.pose_full
            if snapshot is None:
                raise RuntimeError("controller FK has not arrived")
            count, *poses = snapshot
            return {"count": count, "frame": "base_Link", "poses": poses}
        if operation == "get_joint_state":
            snapshot = self.bus.latest_state
            if snapshot is None:
                raise RuntimeError("joint feedback has not arrived")
            count, q, v, vd, tau = snapshot
            return {"count": count, "positions": q, "velocities": v, "accelerations": vd, "efforts": tau}

        group = request.get("target_group", 2)
        if operation == "servo_j":
            self.bus.send_servo(SERVO_J, group, joint_positions(request.get("positions"), group, self.limits))
            return {"published": True}
        if operation == "servo_p":
            self.bus.send_servo(SERVO_P, group, cartesian_poses(request.get("poses"), group))
            return {"published": True}

        if operation == "move_j":
            motion_type = MOVE_J
            waypoints = [joint_waypoint(request.get("positions"), request.get("duration"), group, self.limits)]
        elif operation == "move_p":
            motion_type = MOVE_P
            waypoints = [cartesian_waypoint(request.get("poses"), group, request.get("duration"))]
        elif operation == "move_l":
            motion_type = MOVE_L
            waypoints = parse_waypoints(request.get("waypoints"))
        else:
            raise ValueError("unknown operation")
        with self.move_lock:
            return {"result": move_service(motion_type, waypoints)}

"""Loopback interface for external benchmarks using a DAM plant in --serve mode."""

from contextlib import contextmanager
import json
import socket
import socketserver
import threading

from .client import exchange_control, vector
from .mobile import MobileState

MOBILE_PORT = 28481


class MobileClient:
    """Control the simulation host's chassis independently of the ARM guest."""

    def __init__(self, host="127.0.0.1", port=MOBILE_PORT):
        self.address = (host, port)

    def _call(self, op, **fields):
        with socket.create_connection(self.address, timeout=2) as conn, conn.makefile("rb") as stream:
            return exchange_control(conn, stream, {"op": op, **fields})

    def set_velocity(self, vx, vy, wz):
        velocity = vector([vx, vy, wz], 3, "chassis velocity")
        self._call("velocity", velocity=velocity.tolist())

    def set_lift(self, position):
        self._call("lift", position=float(position))

    def state(self):
        data = self._call("state")
        return MobileState(
            vector(data["chassis_pose"], 7, "chassis_pose"),
            vector(data["base_pose"], 7, "base_pose"),
            float(data["lift"]),
            vector(data["steering"], 4, "steering"),
            vector(data["wheel_speeds"], 4, "wheel_speeds"),
        )


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(1)
        try:
            raw = self.rfile.readline(1025)
            if len(raw) > 1024 or not raw.endswith(b"\n"):
                return
            request = json.loads(raw)
            op = request["op"]
            response = {"ok": True}
            if op == "velocity":
                self.server.mobile.set_velocity(*vector(request["velocity"], 3, "velocity"))
            elif op == "lift":
                self.server.mobile.set_lift(request["position"])
            elif op == "state":
                state = self.server.snapshot
                response.update(chassis_pose=state.chassis_pose.tolist(), base_pose=state.base_pose.tolist(),
                                lift=state.lift, steering=state.steering.tolist(),
                                wheel_speeds=state.wheel_speeds.tolist())
            else:
                raise ValueError("unknown mobile operation")
        except (TypeError, KeyError, ValueError, OverflowError) as exc:
            response = {"ok": False, "error": str(exc)}
        except OSError:
            return
        self.wfile.write(json.dumps(response).encode("utf-8") + b"\n")


class _Server(socketserver.TCPServer):
    allow_reuse_address = True


@contextmanager
def mobile_service(mobile, port):
    if mobile is None:
        yield None
        return
    # Only the physics thread reads simulator data. The worker replaces targets
    # atomically and returns the latest complete snapshot.
    with _Server(("127.0.0.1", port), _Handler) as server:
        server.mobile = mobile
        server.snapshot = mobile.state()
        thread = threading.Thread(target=server.serve_forever, args=(0.05,))
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join()

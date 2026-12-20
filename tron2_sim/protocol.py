"""Isolated V2.8.7 Arm-controller adapter. No connections to hardware topics."""

import ctypes as C
import math
import os
from pathlib import Path
import struct

DOMAIN = "hil287"
NAMES = tuple(
    f"{stem}_{side}_Joint"
    for side in ("L", "R")
    for stem in (
        "proximal_pitch",
        "proximal_roll",
        "proximal_yaw",
        "elbow",
        "wrist_yaw",
        "wrist_pitch",
        "wrist_roll",
    )
) + ("head_pitch_Joint", "head_yaw_Joint")


def text(s):
    b = s.encode()
    return struct.pack("<I", len(b)) + b


NAME_WIRE = struct.pack("<I", 16) + b"".join(map(text, NAMES))
ARRAY = struct.Struct("<I16f")
HEADER = struct.Struct("<4I")
STATE_SIG = b"0d1d997e638ba23ee585b83a152596fe"
CMD_SIG = b"4cdfcb8fe72a285fbf420eab84b4b860"
HEAD = b"std_msgs/Header header\nstring[] names\nfloat32[] q\nfloat32[] v\n"
TAIL = (
    b"uint32 na\n"
    + b"=" * 80
    + b"\nMSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n"
)
STATE_DEF = HEAD + b"float32[] vd\nfloat32[] tau\n" + TAIL
CMD_DEF = HEAD + b"float32[] tau\nfloat32[] kp\nfloat32[] kd\nuint8[] mode\n" + TAIL
SERVO_SIG = b"4b7d974086d4060e7db4613a7e6c3ba4"
SERVO_DEF = (
    b"std_msgs/MultiArrayLayout layout\nfloat64[] data\n"
    + b"=" * 80
    + b"\nMSG: std_msgs/MultiArrayLayout\nstd_msgs/MultiArrayDimension[] dim\nuint32 data_offset\n"
    + b"=" * 80
    + b"\nMSG: std_msgs/MultiArrayDimension\nstring label\nuint32 size\nuint32 stride\n"
)


def pack_servo(servo_type, target_group, values):
    data = [servo_type, target_group, *values]
    return struct.pack(f"<III{len(data)}d", 0, 0, len(data), *data)


def decode_pose_array(raw):
    """Read controller FK, converting ROS xyz+xyzw to SDK xyz+wxyz."""
    if len(raw) < 132:
        return None
    frame_len = HEADER.unpack_from(raw)[3]
    off = HEADER.size + frame_len
    if off + 116 != len(raw) or raw[HEADER.size : off].strip(b"/") != b"base_Link":
        return None
    count, *values = struct.unpack_from("<I14d", raw, off)
    if count != 2 or not all(map(math.isfinite, values)):
        return None
    return (
        (*values[:3], values[6], *values[3:6]),
        (*values[7:10], values[13], *values[10:13]),
    )


def pack_state(seq, stamp_ns, q, v, vd, tau):
    sec, ns = divmod(stamp_ns, 10**9)
    return (
        HEADER.pack(seq & 0xFFFFFFFF, sec, ns, 0)
        + NAME_WIRE
        + b"".join(ARRAY.pack(16, *a) for a in (q, v, vd, tau))
        + struct.pack("<I", 16)
    )


def require_sandbox():
    if (os.getenv("IS_SIM"), os.getenv("MROS_LOCALHOST_ONLY"), os.getenv("MROS_DOMAIN_ID")) != (
        "1",
        "1",
        DOMAIN,
    ):
        raise RuntimeError(
            "requires IS_SIM=1, MROS_LOCALHOST_ONLY=1 and isolated simulation domain hil287"
        )
    if not Path("/test/isolated-arm-lab").is_file():
        raise RuntimeError("use the dedicated test VM only")
    if Path("/opt/limx/install/etc/autolaunch/robot-ctrl.yaml").exists():
        raise RuntimeError("refusing a robot installation")


P = C.c_void_p
S = C.c_char_p
I = C.c_int
B = C.c_bool
Callback = C.CFUNCTYPE(None, P, I, P)


class Bus:
    def __init__(self):
        require_sandbox()
        self.lib = C.CDLL("libmrosrs.so")

        def bind(symbol, ret, *args):
            f = getattr(self.lib, "mros_" + symbol)
            f.argtypes = list(args)
            f.restype = ret
            return f

        initialize = bind("init", B, S)
        self.now = bind("time_now", C.c_int64)
        self.publish = bind("publisher_publish", I, P, S, C.c_size_t)
        self.create = bind("publisher_advertise", P, S, S, S, S, I)
        self.sub = bind("subscriber_subscribe", P, S, S, S, S, B, I, Callback, P)
        self.pub_ok = bind("publisher_negotiated", B, P)
        self.sub_ok = bind("subscriber_negotiated", B, P)
        self.destroy_pub = bind("publisher_destroy", None, P)
        self.destroy_sub = bind("subscriber_destroy", None, P)
        self.shutdown = bind("shutdown", None)
        self.latest = None
        self.latest_state = None
        self.rx = 0
        if not initialize(b"arm_lab_gateway"):
            raise RuntimeError("mros_init failed")

        @Callback
        def receive(ptr, n, _):
            if ptr and 0 < n <= 8192:
                self.rx += 1
                self.latest = (self.rx, C.string_at(ptr, n))

        # Read the controller's FK output, independently of our joint feedback.
        self.pose = (0,) + (0.0,) * 6
        self.pose_full = None

        @Callback
        def receive_pose(ptr, n, _):
            if not (ptr and 132 <= n <= 1024):
                return
            poses = decode_pose_array(C.string_at(ptr, n))
            if poses is not None:
                sequence = self.pose[0] + 1
                self.pose_full = (sequence, *poses)
                self.pose = (sequence, *poses[0][:3], *poses[1][:3])

        self.receive_pose = receive_pose
        self.pose_sub = self.sub(
            b"/arm/ee_pose_state",
            b"geometry_msgs/PoseArray",
            b"916c28c5764443f268b296bb671b9d97",
            b"",
            False,
            1,
            receive_pose,
            None,
        )
        self.receive = receive
        self.cmd = self.sub(
            b"/hil287/cmd", b"controller_msgs/JointCmd", CMD_SIG, CMD_DEF, False, 1, receive, None
        )
        self.state = self.create(
            b"/hil287/state", b"controller_msgs/JointState", STATE_SIG, STATE_DEF, 1
        )
        self.servo = self.create(
            b"/arm/servo/cmd", b"std_msgs/Float64MultiArray", SERVO_SIG, SERVO_DEF, 1
        )
        if not self.state or not self.cmd or not self.pose_sub or not self.servo:
            raise RuntimeError("failed to create MROS endpoints")

    def send(self, seq, q, v, vd, tau):
        buf = pack_state(seq, self.now(), q, v, vd, tau)
        rc = self.publish(self.state, buf, len(buf))
        if rc < 0:
            raise RuntimeError(f"MROS publish error {rc}")
        self.latest_state = (seq, q, v, vd, tau)

    def send_servo(self, servo_type, target_group, values):
        if not self.pub_ok(self.servo):
            raise RuntimeError("servo publisher has not negotiated")
        wire = pack_servo(servo_type, target_group, values)
        rc = self.publish(self.servo, wire, len(wire))
        if rc < 0:
            raise RuntimeError(f"MROS servo publish error {rc}")

    def close(self):
        self.destroy_sub(self.pose_sub)
        self.destroy_sub(self.cmd)
        self.destroy_pub(self.state)
        self.destroy_pub(self.servo)
        self.shutdown()


# Exact little-endian simulation contract for the 16 channels above.
STATE_PACKET = struct.Struct("<4sIQ64f")
ACK = struct.Struct("<4sIQII6d")
PORT = 28477
CONTROL_PORT = 28479


def decode_cmd(payload):
    """Reject a different shape, joint order, head layout, mode or controller revision."""
    if len(payload) != HEADER.size + len(NAME_WIRE) + ARRAY.size * 5 + 24:
        raise ValueError("unexpected JointCmd length")
    seq, sec, ns, flen = HEADER.unpack_from(payload)
    pos = HEADER.size
    if flen or payload[pos : pos + len(NAME_WIRE)] != NAME_WIRE:
        raise ValueError("unexpected header or joint names")
    pos += len(NAME_WIRE)
    arrays = []
    for _ in range(5):
        n, *a = ARRAY.unpack_from(payload, pos)
        if n != 16:
            raise ValueError("expected 16 joints")
        arrays.append(a)
        pos += ARRAY.size
    if struct.unpack_from("<I16BI", payload, pos) != (16,) + (0,) * 16 + (16,):
        raise ValueError("this demo only supports the 16-channel mode-zero frame")
    return seq, arrays


def read_exact(connection, n):
    data = bytearray()
    while len(data) < n:
        buf = connection.recv(n - len(data))
        if not buf:
            raise EOFError("peer disconnected")
        data.extend(buf)
    return bytes(data)

"""Live DAM RTX sensor worker, isolated from the controller and PhysX stage.

One JSON object per line on a private Unix socket. Send step_id, q, mobile_q,
base_pose, jaws_m, puck and a cameras map. Each entry supplies w, h, rectified
K and T (world from OpenCV camera). Frames contain base64 RGB JPEG and uint16
optical-Z PNG in millimetres. Zero depth is invalid. No trace file is read.
"""

import argparse
import base64
import io
import json
import os
import signal
import socket
import sys
import time
from pathlib import Path

import numpy as np

if __package__:
    from .isaac_replay import setup_stage
else:
    from isaac_replay import setup_stage

NAMES = {"head", "left_wrist", "right_wrist"}
CV_TO_USD = np.diag([1.0, -1.0, -1.0, 1.0])
MAX_REQUEST = 128 * 1024


def calibration(info):
    """Centered square-pixel frustum covering every target pixel center."""
    w, h = info["w"], info["h"]
    if any(type(v) is not int or not 1 <= v <= 4096 for v in (w, h)):
        raise ValueError("invalid image dimensions")
    K = np.array(info["K"], dtype=float)
    T = np.array(info["T"], dtype=float)
    if (
        K.shape != (3, 3)
        or not np.isfinite(K).all()
        or min(K[0, 0], K[1, 1]) <= 0
        or K[0, 1]
        or K[1, 0]
        or not np.allclose(K[2], [0, 0, 1])
    ):
        raise ValueError("expected rectified pinhole K")
    if (
        T.shape != (4, 4)
        or not np.isfinite(T).all()
        or not np.allclose(T[3], [0, 0, 0, 1])
        or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-5)
        or np.linalg.det(T[:3, :3]) < 0
    ):
        raise ValueError("expected rigid T_world_camera_cv")
    focal = max(K[0, 0], K[1, 1])
    indices = []
    dims = []
    for i, n in enumerate((w, h)):
        offset = (np.arange(n) - K[i, 2]) * focal / K[i, i]
        # For a centered square-pixel sensor this is n+2, with integer
        # sampling positions. A half-pixel tie on every ray would duplicate
        # alternate rows or columns under round-to-even.
        size = int(np.floor(2 * np.max(np.abs(offset)))) + 3
        if size > 4096:
            raise ValueError("overscan too large")
        indices.append(np.rint(offset + (size - 1) / 2).astype(int))
        dims.append(size)
    return T @ CV_TO_USD, tuple(dims), float(focal), np.ix_(indices[1], indices[0])


def encode(rgb, depth):
    from PIL import Image

    def save(data, fmt, **kwargs):
        target = io.BytesIO()
        Image.fromarray(data).save(target, fmt, **kwargs)
        return base64.b64encode(target.getvalue()).decode("ascii")

    mm = np.zeros(depth.shape, dtype=np.uint16)
    finite = np.isfinite(depth) & (depth > 0) & (depth <= 65.535)
    mm[finite] = np.rint(depth[finite] * 1000).astype(np.uint16)
    return {
        "rgb": save(rgb, "JPEG", quality=95, subsampling=0),
        "depth": save(mm, "PNG", compress_level=2),
    }


class Sensor:
    def __init__(self, stage, rep, name, dims):
        from pxr import Gf, UsdGeom

        self.dims = dims
        w, h = dims
        path = "/World/Sensors/" + name
        self.camera = UsdGeom.Camera.Define(stage, path)
        self.camera.CreateHorizontalApertureAttr(36.0)
        self.camera.CreateVerticalApertureAttr(36.0 * h / w)
        # The CAD head cover crosses the optical center at 9-11 mm and masks the top at 30 mm.
        # Clip only this near field so the shell stays visible to other cameras.
        self.camera.CreateClippingRangeAttr(
            Gf.Vec2f(0.06 if name == "head" else 0.005, 10.0)
        )
        self.camera.ClearXformOpOrder()
        self.transform = self.camera.AddTransformOp()
        self.product = rep.create.render_product(path, dims)
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        for a in (self.rgb, self.depth):
            a.attach([self.product])

    def update(self, T, focal, pixels):
        from pxr import Gf

        self.camera.GetFocalLengthAttr().Set(36.0 * focal / self.dims[0])
        self.transform.Set(Gf.Matrix4d(T.T.tolist()))
        self.pixels = pixels

    def capture(self):
        rgb = np.asarray(self.rgb.get_data())
        depth = np.asarray(self.depth.get_data())
        shape = self.dims[::-1]
        if (
            rgb.shape[:2] != shape
            or rgb.dtype != np.uint8
            or depth.size != np.prod(shape)
        ):
            raise RuntimeError(f"unexpected sensor output {rgb.shape}, {depth.shape}")
        return encode(rgb[:, :, :3][self.pixels], depth.reshape(shape)[self.pixels])

    def close(self):
        for a in (self.rgb, self.depth):
            a.detach([self.product])
        self.product.destroy()


class Worker:
    def __init__(self, app, opt):
        import omni.replicator.core as rep

        self.app, self.rep, self.subframes = app, rep, opt.subframes
        self.stage, self.apply = setup_stage(app, opt)
        self.sensors = {}
        rep.orchestrator.set_capture_on_play(False)

    def capture(self, row):
        names = row["cameras"]
        if (
            not isinstance(names, dict)
            or not names
            or not names.keys() <= NAMES
            or type(row["step_id"]) is not int
        ):
            raise ValueError(
                "expected step_id and head / left_wrist / right_wrist cameras"
            )
        for key, sizes in [
            ("q", (14, 16)),
            ("base_pose", (7,)),
            ("puck", (7,)),
            ("jaws_m", (4,)),
            ("mobile_q", (9,)),
        ]:
            value = np.asarray(row[key], dtype=float)
            if (
                value.ndim != 1
                or len(value) not in sizes
                or not np.isfinite(value).all()
            ):
                raise ValueError(f"invalid measured {key}")
        specs = {name: calibration(spec) for name, spec in names.items()}
        self.apply(row)
        new = False
        for name, (T, dims, focal, pixels) in specs.items():
            sensor = self.sensors.get(name)
            if sensor and sensor.dims != dims:
                self.sensors.pop(name).close()
                sensor = None
            if sensor is None:
                sensor = self.sensors[name] = Sensor(self.stage, self.rep, name, dims)
                new = True
            sensor.update(T, focal, pixels)
        if new:
            for _ in range(8):
                self.app.update()
        self.rep.orchestrator.step(
            rt_subframes=max(self.subframes, 6 if new else 1),
            pause_timeline=True,
            delta_time=0.0,
        )
        frames = {name: self.sensors[name].capture() for name in names}
        return {"step_id": row["step_id"], "frames": frames}

    def close(self):
        for sensor in self.sensors.values():
            sensor.close()


def serve(worker, path):
    with socket.socket(socket.AF_UNIX) as server:
        server.bind(str(path))
        try:
            path.chmod(0o600)
            server.listen(5)
            print("RTX RGB-D ready", path, flush=True)
            while True:
                conn, _ = server.accept()
                with conn, conn.makefile("rb") as stream:
                    conn.settimeout(60)
                    try:
                        while line := stream.readline(MAX_REQUEST + 1):
                            if len(line) > MAX_REQUEST or not line.endswith(b"\n"):
                                break
                            start = time.monotonic()
                            try:
                                result = worker.capture(json.loads(line))
                                print(
                                    "RGB-D",
                                    result["step_id"],
                                    list(result["frames"]),
                                    round(time.monotonic() - start, 3),
                                    flush=True,
                                )
                            except Exception as exc:  # noqa: BLE001 - isolate failures to a single request
                                print("Capture failed:", repr(exc), flush=True)
                                result = {"error": str(exc)}
                            conn.sendall(
                                json.dumps(result, separators=(",", ":")).encode()
                                + b"\n"
                            )
                    except OSError:
                        pass
        finally:
            path.unlink(missing_ok=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--robot", type=Path, default=Path("robot.usdc"))
    p.add_argument("--cabinet", type=Path, default=Path("cabinet.usdc"))
    p.add_argument("--socket", type=Path, default=Path("vision.sock"))
    p.add_argument("--gpu", type=int, default=0)
    p.add_argument("--subframes", type=int, default=3)
    opt = p.parse_args()
    opt.robot = opt.robot.resolve(strict=True)
    opt.cabinet = opt.cabinet.resolve(strict=True)
    opt.socket = opt.socket.absolute()
    os.environ["CUDA_VISIBLE_DEVICES"] = str(opt.gpu)
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "active_gpu": opt.gpu,
            "physics_gpu": 0,
            "multi_gpu": False,
            "disable_viewport_updates": True,
            "limit_cpu_threads": 4,
            "renderer": "RayTracedLighting",
        }
    )
    try:
        worker = Worker(app, opt)
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        try:
            serve(worker, opt.socket)
        except KeyboardInterrupt:
            pass
        finally:
            worker.close()
    finally:
        app.close()


if __name__ == "__main__":
    main()

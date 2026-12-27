"""Synchronized RGB-D and robot state in the MuJoCo world frame.

Transforms multiply column vectors. Optical axes are right, down, forward.
Pixels use (u, v) with the top left pixel center at (0, 0). Depth is optical Z
in meters. All capture times are MuJoCo simulation seconds at exposure.
"""

from collections.abc import Mapping
from copy import deepcopy
from dataclasses import dataclass, replace
from xml.etree import ElementTree as ET

import numpy as np

from .camera import MuJoCoCamera
from .oem_camera import _correct_pose, measured_profile
from .protocol import NAMES

CAMERAS = ("d455_depth", "d405_left", "d405_right")
_BASE_CAMERAS = dict(zip(("head", "left_wrist", "right_wrist"), CAMERAS))


def _rigid_transform(value, name):
    T = np.asarray(value)
    if (T.shape != (4, 4) or T.dtype.kind not in "fiu" or not np.isfinite(T).all()
            or not np.allclose(T[3], [0, 0, 0, 1], rtol=0, atol=1e-7)):
        raise ValueError(f"{name} must be a finite 4x4 rigid transform")
    T = T.astype(float, copy=False)
    R = T[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), rtol=0, atol=1e-6) or np.linalg.det(R) <= 0:
        raise ValueError(f"{name} must contain a proper rotation")
    return T


def add_wrist_cameras(root):
    """Add two *illustrative* D405 mounts to a DACH MJCF with d455_depth.

    The offsets, inward/downward cant and 60 degree vertical FOV are assumptions
    for a shared tabletop view. Use calibrated MJCF cameras for deployment.
    """
    for side, sign, name in zip(("L", "R"), (-1, 1), CAMERAS[1:]):
        wrist = root.find(f".//body[@name='wrist_roll_{side}_Link']")
        if wrist is None:
            raise ValueError(f"missing wrist {side}")
        forward = np.array([.21, sign * .17, -.33])
        right = np.cross(forward, [0., 0., 1.])
        up = np.cross(right, forward)
        ET.SubElement(wrist, "camera", name=name, pos=".035 0 -.04", fovy="60",
                      xyaxes=" ".join(map(str, np.r_[right, up])))


@dataclass(frozen=True)
class RGBDFrame:
    rgb: np.ndarray
    depth_m: np.ndarray
    K: np.ndarray
    T_world_camera: np.ndarray
    capture_time_s: float

    def in_base(self, T_world_base):
        """Express this exposure in base_Link using the base pose at capture.

        T_world_base maps base points into the original world, in metres.
        In the returned frame, 'world' in T_world_camera and to_world/to_pixel
        denotes base_Link. The image, depth and intrinsics arrays are shared.
        """
        base = _rigid_transform(T_world_base, "T_world_base")
        camera = _rigid_transform(self.T_world_camera, "T_world_camera")
        R = base[:3, :3].T
        T = _pose(R @ (camera[:3, 3] - base[:3, 3]), R @ camera[:3, :3])
        return replace(self, T_world_camera=T)

    def to_pixel(self, xyz):
        """Project a world point to continuous pixel coordinates."""
        T = self.T_world_camera
        point = np.asarray(xyz, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all():
            raise ValueError("expected a finite world point")
        x, y, z = self.K @ (T[:3, :3].T @ (point - T[:3, 3]))
        if z <= 0:
            raise ValueError("point behind camera")
        return np.array([x / z, y / z])

    def to_world(self, uv, depth_m=None):
        """Unproject a pixel using supplied Z or its nearest measured sample."""
        uv = np.asarray(uv, dtype=float)
        if uv.shape != (2,) or not np.isfinite(uv).all():
            raise ValueError("expected a finite pixel")
        u, v = uv
        h, w = self.depth_m.shape
        if not (-.5 <= u < w - .5 and -.5 <= v < h - .5):
            raise ValueError("pixel outside image")
        if depth_m is None:
            depth_m = self.depth_m[int(v + .5), int(u + .5)]
        if not np.isfinite(depth_m) or depth_m <= 0:
            raise ValueError("invalid depth")
        ray = np.linalg.solve(self.K, [u, v, 1.])
        T = self.T_world_camera
        return T[:3, :3] @ (ray * depth_m) + T[:3, 3]


@dataclass(frozen=True)
class RobotObservation:
    episode_id: int
    step_id: int
    sim_time_s: float
    joint_names: tuple
    joint_positions: np.ndarray
    joint_velocities: np.ndarray
    left_tcp: np.ndarray
    right_tcp: np.ndarray
    left_gripper: dict
    right_gripper: dict
    cameras: dict[str, RGBDFrame]

    def camera_in_base(self, name, T_world_base, *, camera_map=None):
        """Read head/left_wrist/right_wrist in base_Link without changing the scene.

        Supply a deployment-name to scene-name mapping for custom mounts. It
        replaces the defaults and may cover a subset. A name does not certify
        calibration or imply that an external camera is mounted on the robot.
        """
        if name not in _BASE_CAMERAS:
            raise ValueError(f"unknown deployment camera: {name}")
        names = _BASE_CAMERAS if camera_map is None else camera_map
        if (not isinstance(names, Mapping) or not names.keys() <= _BASE_CAMERAS.keys()
                or not all(isinstance(value, str) and value for value in names.values())
                or len(set(names.values())) != len(names)):
            raise ValueError("expected distinct scene names for known deployment cameras")
        if name not in names or names[name] not in self.cameras:
            raise ValueError(f"missing camera for {name}")
        return self.cameras[names[name]].in_base(T_world_base)


def _pose(position, matrix):
    transform = np.eye(4)
    transform[:3, :3] = matrix.reshape(3, 3)
    transform[:3, 3] = position
    return transform


def _observe(model, data, renderer, cameras, joints, sites, episode, step, left, right):
    frames = {}
    profile = measured_profile(model)
    specs = {c["name"]: c for c in profile["cameras"].values()} if profile else {}
    for name in cameras:
        cam = data.camera(name)
        transform = _pose(cam.xpos, cam.xmat)
        transform[:3, 1:3] *= -1  # OpenGL camera to computer vision optical axes
        spec = specs.get(name)
        render_args = {}
        if spec:
            import mujoco as mj

            option = mj.MjvOption()
            option.geomgroup[3] = int(name != "d455_depth")
            render_args["scene_option"] = option
        if spec and spec["joint_compensation"]:
            _correct_pose(model, data, transform, spec["joint_compensation"])
            # Change only the optical pose on the worker's private copy, and
            # restore even if rendering fails. The robot and TCP stay measured.
            xyz, matrix = cam.xpos.copy(), cam.xmat.copy()
            try:
                cam.xpos[:] = transform[:3, 3]
                cam.xmat[:] = (transform[:3, :3] * [1., -1., -1.]).ravel()
                renderer.update_scene(data, camera=name, **render_args)
            finally:
                cam.xpos[:], cam.xmat[:] = xyz, matrix
        else:
            renderer.update_scene(data, camera=name, **render_args)
        rgb = renderer.render()
        renderer.enable_depth_rendering()
        try:
            depth = renderer.render()
        finally:
            renderer.disable_depth_rendering()
        # On GL backends without ARB_clip_control a nominal 10 m sky
        # can decode as 9.99977 m. Do not backproject those clear pixels.
        far = model.vis.map.zfar * model.stat.extent
        depth[depth >= far * (.9999 if spec else .99999)] = np.nan
        h, w = depth.shape
        f = h / (2 * np.tan(np.deg2rad(model.cam_fovy[cam.id]) / 2))
        if spec:
            K = np.asarray(spec["camera_matrix"])
            # Map each rectified pixel to its nearest overscan sample. Use
            # identical rays for depth and RGB, without mixing depth edges.
            width, height = spec["image_size"]
            x = np.rint((np.arange(width) - K[0, 2]) * f / K[0, 0] + (w - 1) / 2).astype(int)
            y = np.rint((np.arange(height) - K[1, 2]) * f / K[1, 1] + (h - 1) / 2).astype(int)
            if x[0] < 0 or x[-1] >= w or y[0] < 0 or y[-1] >= h:
                raise ValueError("render size does not cover calibrated sensor")
            pixels = np.ix_(y, x)
            rgb, depth = rgb[pixels], depth[pixels]
        else:
            K = np.array([[f, 0., (w - 1) / 2], [0., f, (h - 1) / 2], [0., 0., 1.]])
        frames[name] = RGBDFrame(rgb, depth, K, transform, data.time)

    ids = [model.joint(name).id for name in joints]
    tcp = [_pose(data.site(s).xpos, data.site(s).xmat) for s in sites]
    return RobotObservation(episode, step, data.time, joints, data.qpos[model.jnt_qposadr[ids]],
                            data.qvel[model.jnt_dofadr[ids]], *tcp, left, right, frames)


class MuJoCoRGBD(MuJoCoCamera):
    """One bounded RGB-D capture worker for a head camera and two wrist cameras.

    Pass current gripper.get_state() readings on the physics owner thread.
    Each request copies those readings and one integration state. Rendering,
    TCP site FK and camera extrinsics share the same immutable exposure. Use
    episode_id and step_id to discard stale results after a reset.
    With an OEM deployment bundle each camera returns its native calibrated
    dimensions and rectified K. Width and height apply to nominal cameras.
    """

    def __init__(self, model, *, cameras=CAMERAS, tcp_sites=("left_tcp", "right_tcp"),
                 joints=NAMES, width=320, height=240, process=False):
        import mujoco as mj

        cameras, self._sites, self._joints = tuple(cameras), tuple(tcp_sites), tuple(joints)
        if len(cameras) != 3 or len(set(cameras)) != 3:
            raise ValueError("expected three distinct RGB-D cameras")
        if len(self._sites) != 2 or len(set(self._sites)) != 2:
            raise ValueError("expected two distinct TCP sites")
        if not self._joints or len(self._joints) != len(set(self._joints)):
            raise ValueError("expected unique joint names")
        for name in cameras:
            i = model.camera(name).id
            if model.cam_orthographic[i] or np.any(model.cam_sensorsize[i]):
                raise ValueError("expected centered perspective cameras configured with fovy")
        for name in self._sites:
            model.site(name)
        for name in self._joints:
            if model.jnt_type[model.joint(name).id] != mj.mjtJoint.mjJNT_HINGE:
                raise ValueError("robot joint must be a hinge")
        profile = measured_profile(model)
        if profile:
            if set(cameras) != set(CAMERAS):
                raise ValueError("calibrated OEM observations require the three bundle cameras")
            width, height = profile["render_size"]
        super().__init__(model, width=width, height=height, camera=cameras, process=process)

    def try_capture(self, data, *, episode_id, step_id, left_gripper, right_gripper):
        """Return a Future[RobotObservation] or None if the renderer is busy."""
        return self._submit(data, _observe, self._joints, self._sites, episode_id, step_id,
                            deepcopy(left_gripper), deepcopy(right_gripper))

"""Host-side lift and four-wheel steering control for the DAM_TRON2A MJCF."""

from dataclasses import dataclass
import math

import numpy as np

from .client import vector

CORNERS = ("L_F", "R_F", "L_B", "R_B")
MOBILE_NAMES = ("lift_Joint",) + tuple(
    f"{kind}_{corner}_Joint" for kind in ("steering", "wheel") for corner in CORNERS
)


@dataclass(frozen=True)
class MobileState:
    """World poses use xyz + wxyz. Wheel arrays use left/right front, left/right back."""

    chassis_pose: np.ndarray
    base_pose: np.ndarray
    lift: float
    steering: np.ndarray
    wheel_speeds: np.ndarray

    @property
    def yaw(self):
        w, x, y, z = self.chassis_pose[3:]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class MobileBase:
    """Effort controller for the nine DAM motors outside the Arm plugin."""

    def __init__(self, root, limits, read_state):
        self._read_state = read_state
        self.limits = limits
        base = root.find("worldbody/body[@name='base_Link']")
        platform = base.find("body[@name='lift_platform_Link']")
        stand = platform.find("body[@name='lift_stand_Link']")
        chassis = stand.find("body[@name='chassis_Link']")

        def pos(body):
            return np.fromstring(body.get("pos"), sep=" ")

        def mass(body):
            return sum(float(i.get("mass")) for i in body.iter("inertial"))

        # The free root is the torso. The slide moves the stand up relative
        # to it, so gravity loads the slide in the positive direction.
        self._weight = (mass(base) - mass(stand)) * 9.81
        self._offset = pos(platform) + pos(stand) + pos(chassis)
        slide = stand.find("joint[@name='lift_Joint']")
        self.lift_range = tuple(map(float, slide.get("range").split()))
        self._xy = np.array([pos(chassis.find(f"body[@name='steering_{c}_Link']"))[:2]
                             for c in CORNERS])
        wheel = chassis.find(".//body[@name='wheel_L_F_Link']/geom[@type='cylinder']")
        self._radius = float(wheel.get("size").split()[0])
        self.reset()

    def reset(self):
        """Clear all retained wheel, lift and steering commands between episodes."""
        self._lift_target = self._lift_ref = 0.0
        self._steering_ref = np.zeros(4)
        self._profiled_steering = False
        self._drive_integral = np.zeros(4)
        self._velocity = np.zeros(3)

    def profile_steering(self):
        """Enable rate-shaped steering at rest until the next reset."""
        if np.any(self._velocity):
            raise ValueError("stop driving before switching steering profiles")
        self._profiled_steering = True

    def set_velocity(self, vx, vy, wz):
        """Hold chassis-frame velocity (forward m/s, left m/s, CCW rad/s) until changed."""
        self._velocity = vector([vx, vy, wz], 3, "chassis velocity")

    def set_lift(self, position):
        """Set lift_Joint in metres. Increasing this coordinate lowers the torso."""
        low, high = self.lift_range
        if not np.isscalar(position) or not low <= position <= high:
            raise ValueError(f"lift position must be within [{low}, {high}] m")
        self._lift_target = float(position)

    def state(self):
        """Read a snapshot, including the moving base_Link used by the arm plugin."""
        q, v, xyz, quat = self._read_state()
        # All frames along this slide have the same orientation in DAM.
        offset = self._offset + [0, 0, q[0]]
        cross = 2 * np.cross(quat[1:], offset)
        chassis = xyz + offset + quat[0] * cross + np.cross(quat[1:], cross)
        return MobileState(np.concatenate((chassis, quat)), np.concatenate((xyz, quat)),
                           float(q[0]), q[1:5].copy(), v[5:].copy())

    def effort(self, q, v, dt):
        """Compute bounded lift force and steering/drive torques in MOBILE_NAMES order."""
        vx, vy, wz = self._velocity
        x = vx - wz * self._xy[:, 1]
        y = vy + wz * self._xy[:, 0]
        steering = q[1:5]
        # Equivalent steering angles differ by pi and a drive direction reversal.
        # Project onto the actual rolling axis while the modules are turning.
        angle = np.arctan2(y, x)
        error = (angle - steering + np.pi / 2) % np.pi - np.pi / 2
        moving = np.hypot(x, y) > 1e-8
        self._steering_ref = np.where(moving, steering + error, self._steering_ref)
        speed = (x * np.cos(steering) + y * np.sin(steering)) / self._radius
        # Compensate for contact drag during turns. Clear integral torque at rest.
        speed_error = speed - v[5:]
        self._drive_integral = np.where(
            moving, np.clip(self._drive_integral + 4.5 * dt * speed_error, -2, 2), 0.0
        )

        self._lift_ref += np.clip(self._lift_target - self._lift_ref, -0.12 * dt, 0.12 * dt)
        effort = np.empty(9)
        effort[0] = -self._weight + 25000 * (self._lift_ref - q[0]) - 1500 * v[0]
        angle_error = self._steering_ref - steering
        if self._profiled_steering:
            # Keep the same small-angle stiffness. For large direction
            # changes, request a finite steering speed instead of stepping
            # the position servo across up to pi/2 rad. Velocity feedback
            # still brakes overspeed. Keep tracking through the braking dwell.
            rate = 7.5 * np.tanh((155 / (1.15 * 7.5)) * angle_error)
            effort[1:5] = 1.15 * (rate - v[1:5])
        else:
            effort[1:5] = 155 * angle_error - 1.15 * v[1:5]
        effort[5:] = 1.35 * speed_error + self._drive_integral
        return np.clip(effort, self.limits[:, 0], self.limits[:, 1])

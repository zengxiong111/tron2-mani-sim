"""Simulation bridge to the official TRON 2 V2.8.7 dual-arm controller."""

from .client import ControllerClient, JointState, MotorBridge, MotorCommand, MotorFeedback, ServoStream
from .client import ControllerFault, ControlRejected, EESample, JointSample
from .adapters import IsaacAdapter, IsaacLabAdapter, MuJoCoAdapter, SceneAdapter
from .embedded import EmbeddedSession
from .camera import MuJoCoCamera
from .gripper import EndEffector, MuJoCoParallelGripper
from .initial_state import MuJoCoInitialState
from .path_validation import MuJoCoCollisionCheck, PathValidator, WristLimit
from .observation import MuJoCoRGBD, RGBDFrame, RobotObservation
from .standby import StandbyReset
from .shared_world import SharedWorld
from .timing import HostTiming
from .results import CompletionPolicy, FeedbackSnapshot, MotionResult
from .reset import ResetSpec
from .runtime import CancelRequest, ControlRuntime, HealthSnapshot, MotionHandle, UnsupportedClockMode
from .trajectory import JointTrajectory
from .mobile import MobileState
from .mobile_service import MobileClient
from .pool import VMPool
from .runner import SimulationLoop
from .protocol import NAMES

__all__ = [
    "ControllerFault", "ControlRejected", "EESample", "JointSample",
    "StandbyReset", "SharedWorld", "MuJoCoRGBD", "RGBDFrame", "RobotObservation",
    "EndEffector", "MuJoCoParallelGripper", "MuJoCoInitialState", "HostTiming",
    "PathValidator", "MuJoCoCollisionCheck", "WristLimit", "IsaacLabAdapter",
    "IsaacAdapter", "MuJoCoAdapter", "MuJoCoCamera", "SceneAdapter", "EmbeddedSession",
    "CompletionPolicy", "FeedbackSnapshot", "MotionResult", "ResetSpec", "JointTrajectory",
    "CancelRequest", "ControlRuntime", "HealthSnapshot", "MotionHandle", "UnsupportedClockMode",
    "ControllerClient", "JointState", "MotorBridge", "MotorCommand", "MotorFeedback", "ServoStream", "NAMES",
    "MobileClient", "MobileState", "VMPool", "SimulationLoop",
]

__version__ = "0.2.0"

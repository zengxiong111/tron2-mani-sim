"""Simulation bridge to the official TRON 2 V2.8.7 dual-arm controller."""

from .client import ControllerClient, JointState, MotorBridge, MotorCommand, MotorFeedback, ServoStream
from .client import ControllerFault, ControlRejected, EESample, JointSample
from .adapters import IsaacAdapter, MuJoCoAdapter, SceneAdapter
from .embedded import EmbeddedSession
from .camera import MuJoCoCamera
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
    "IsaacAdapter", "MuJoCoAdapter", "MuJoCoCamera", "SceneAdapter", "EmbeddedSession",
    "CompletionPolicy", "FeedbackSnapshot", "MotionResult", "ResetSpec", "JointTrajectory",
    "CancelRequest", "ControlRuntime", "HealthSnapshot", "MotionHandle", "UnsupportedClockMode",
    "ControllerClient", "JointState", "MotorBridge", "MotorCommand", "MotorFeedback", "ServoStream", "NAMES",
    "MobileClient", "MobileState", "VMPool", "SimulationLoop",
]

__version__ = "0.2.0"

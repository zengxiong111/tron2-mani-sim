"""Simulation bridge to the official TRON 2 V2.8.7 dual-arm controller."""

from .client import ControllerClient, JointState, MotorBridge, MotorCommand, MotorFeedback, ServoStream
from .mobile import MobileState
from .mobile_service import MobileClient
from .protocol import NAMES

__all__ = [
    "ControllerClient", "JointState", "MotorBridge", "MotorCommand", "MotorFeedback", "ServoStream", "NAMES",
    "MobileClient", "MobileState",
]

__version__ = "0.2.0"

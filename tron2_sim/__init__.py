"""Simulation bridge to the official TRON 2 V2.8.7 dual-arm controller."""

from .client import ControllerClient, JointState, MotorBridge, MotorCommand, MotorFeedback, ServoStream
from .protocol import NAMES

__all__ = [
    "ControllerClient", "JointState", "MotorBridge", "MotorCommand", "MotorFeedback", "ServoStream", "NAMES",
]

__version__ = "0.2.0"

"""armctl — unified Ethernet control for Universal Robots and UFactory arms.

The curated public API. Import from here rather than from submodules.
"""
from importlib import metadata as _metadata

from .control.loop import Command, LoopResult, Tick, run_loop
from .control.session import experiment
from .control.sources import DataSink, DataSource, Sample
from .core.base import RobotArm
from .core.exceptions import (
    ArmConnectionError,
    ArmError,
    BackendUnavailableError,
    ConfigurationError,
    MotionError,
    SafetyError,
)
from .core.types import JointState, MotionParams, Pose, ServoLimits, poses_from_flat
from .factory import available_backends, connect_arm

try:
    __version__ = _metadata.version("armctl")
except _metadata.PackageNotFoundError:
    __version__ = "0.0.0"

__all__ = [
    "__version__",
    # factory / loop
    "connect_arm",
    "available_backends",
    "run_loop",
    "experiment",
    # contracts
    "RobotArm",
    "DataSource",
    "DataSink",
    "Sample",
    "Tick",
    "Command",
    "LoopResult",
    # types
    "Pose",
    "JointState",
    "MotionParams",
    "ServoLimits",
    "poses_from_flat",
    # exceptions
    "ArmError",
    "ArmConnectionError",
    "MotionError",
    "SafetyError",
    "ConfigurationError",
    "BackendUnavailableError",
]

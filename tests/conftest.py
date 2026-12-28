"""Shared fakes so unit tests run with no hardware and no vendor SDKs."""
from __future__ import annotations

import time

import pytest

from armctl.control.sources import Sample
from armctl.core.base import RobotArm
from armctl.core.types import JointState, MotionParams, Pose


class FakeArm(RobotArm):
    """Models servo mode: servo_* raise MotionError outside begin_servo() /
    end_servo(), and stop() ends it. A servoed pose is reached instantly."""

    def __init__(self) -> None:
        self._connected = False
        self.commands: list[str] = []
        self.pose = Pose(0, 0, 0, 0, 0, 0)
        self.servo_periods: list[float | None] = []  # period_s of each begin_servo()
        self.stop_error: BaseException | None = None  # raised by stop() if set
        self.paces_servo_on_feedback = False  # tests set True to model the UR

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def enable(self) -> None: ...
    def disable(self) -> None: ...

    def move_joints(self, target, params: MotionParams) -> None:
        self.commands.append("move_joints")

    def move_pose(self, target, params: MotionParams) -> None:
        self.commands.append("move_pose")

    def begin_servo(self, *, period_s: float | None = None) -> None:
        self.commands.append("begin_servo")
        self.servo_periods.append(period_s)
        self._servo_active = True

    def end_servo(self) -> None:
        self.commands.append("end_servo")
        self._servo_active = False

    def servo_joints(self, target) -> None:
        self._require_servo("servo_joints")
        self.commands.append("servo_joints")

    def servo_pose(self, target) -> None:
        self._require_servo("servo_pose")
        self.commands.append("servo_pose")
        self.pose = target

    def level_treatment_head(self, params: MotionParams) -> None:
        self.commands.append("level_treatment_head")

    def get_joint_state(self) -> JointState:
        return JointState(positions=(0.0,) * 6)

    def get_pose(self) -> Pose:
        return self.pose

    def get_state_age(self) -> float | None:
        return 0.0

    def set_digital_output(self, index, value) -> None: ...
    def get_digital_input(self, index) -> bool:
        return False

    def stop(self) -> None:
        self.commands.append("stop")
        self._servo_active = False
        if self.stop_error is not None:
            raise self.stop_error


class FakeSource:
    """Returns a fresh Sample every call."""

    def __init__(self) -> None:
        self.started = False

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.started = False

    def latest(self) -> Sample:
        return Sample(data=0.0, timestamp=time.perf_counter())


class FakeDevice(FakeSource):
    """Both a DataSource and a DataSink: records everything sent to it."""

    def __init__(self) -> None:
        super().__init__()
        self.sent: list = []

    def send(self, data) -> None:
        self.sent.append(data)


@pytest.fixture
def fake_arm() -> FakeArm:
    return FakeArm()


@pytest.fixture
def fake_source() -> FakeSource:
    return FakeSource()


@pytest.fixture
def fake_device() -> FakeDevice:
    return FakeDevice()

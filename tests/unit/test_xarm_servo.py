"""XArmArm servo-mode and SDK-code handling against a recording fake SDK."""
from __future__ import annotations

import pytest

from armctl.backends.ufactory.config import XArm5Config
from armctl.backends.ufactory.driver import XArmArm, XARMModes, XARMStates
from armctl.core.exceptions import ArmConnectionError, MotionError
from armctl.core.types import JointState, Pose


class FakeSDK:
    """Records calls; mode takes effect immediately."""

    def __init__(self):
        self.calls: list[tuple] = []
        self.mode = 0
        self.state = 0
        self.error_code = 0
        self.warn_code = 0
        self.pose_code = 0
        self.servo_code = 0

    def set_mode(self, mode):
        self.calls.append(("set_mode", mode))
        self.mode = mode
        return 0

    def set_state(self, state):
        self.calls.append(("set_state", state))
        self.state = state
        return 0

    def get_state(self):
        return 0, self.state

    def get_position_aa(self):
        return self.pose_code, [400.0, 0.0, 300.0, 180.0, 0.0, 0.0]

    def get_servo_angle(self, is_radian=True):
        return self.pose_code, [0.0] * 7

    def set_servo_cartesian_aa(self, axis_angle_pose):
        self.calls.append(("servo", tuple(axis_angle_pose)))
        return self.servo_code

    def disconnect(self):
        self.calls.append(("disconnect",))


@pytest.fixture
def xarm():
    arm = XArmArm(XArm5Config(host="sim"))
    arm.native = FakeSDK()
    arm._connected = True
    return arm


def test_begin_servo_sets_mode_then_seeds_with_current_pose(xarm):
    xarm.begin_servo()
    calls = xarm.native.calls
    assert calls[:2] == [("set_mode", XARMModes.SERVO), ("set_state", XARMStates.MOTION)]
    assert calls[2][0] == "servo"
    assert calls[2][1] == pytest.approx((400.0, 0.0, 300.0, 180.0, 0.0, 0.0))
    assert xarm.servo_active


def test_end_servo_restores_position_control(xarm):
    xarm.begin_servo()
    xarm.native.calls.clear()
    xarm.end_servo()
    assert xarm.native.calls == [("set_state", XARMStates.STOP),
                                 ("set_mode", XARMModes.POSITION_CONTROL),
                                 ("set_state", XARMStates.MOTION)]
    assert not xarm.servo_active


def test_begin_servo_failure_restores_mode(xarm):
    xarm.native.servo_code = 9
    with pytest.raises(MotionError, match="set_servo_cartesian_aa"):
        xarm.begin_servo()
    assert xarm.native.mode == XARMModes.POSITION_CONTROL
    assert not xarm.servo_active


def test_servo_pose_requires_servo_mode(xarm):
    with pytest.raises(MotionError, match="begin_servo"):
        xarm.servo_pose(Pose(0.4, 0, 0.3, 0, 0, 0))


def test_stream_poses_restores_mode_on_error(xarm):
    xarm.get_joint_state = lambda: JointState((0.0,) * 7, velocities=(0.0,) * 7)
    start = xarm.get_pose()

    def poses():
        yield start
        raise RuntimeError("boom")

    with pytest.raises(RuntimeError):
        xarm.stream_poses(poses(), rate_hz=1000)
    assert xarm.native.mode == XARMModes.POSITION_CONTROL
    assert xarm.native.state == XARMStates.MOTION


def test_get_pose_and_joints_raise_on_sdk_code(xarm):
    xarm.native.pose_code = 3
    with pytest.raises(ArmConnectionError):
        xarm.get_pose()
    with pytest.raises(ArmConnectionError):
        xarm.get_joint_state()


def test_disconnect_clears_connected(xarm):
    xarm.disconnect()
    assert not xarm.is_connected


def test_stop_ends_servo(xarm):
    xarm.begin_servo()
    xarm.stop()
    assert not xarm.servo_active


def test_settle_times_out(xarm):
    xarm.get_joint_state = lambda: JointState((0.0,) * 7, velocities=(1.0,) * 7)
    with pytest.raises(MotionError, match="settle"):
        xarm._settle(timeout=0.02)


def test_state_age_unknown(xarm):
    assert xarm.get_state_age() is None

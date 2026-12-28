"""Hardware/simulator smoke tests: connect and read state. No motion is commanded
(leaving the `with` block calls stop(), as every session does).

Deselected by default. Run with the address of each robot to test; a test whose
variable is unset is skipped:

    ARMCTL_UR_HOST=<address> ARMCTL_XARM_HOST=<address> pytest -m hardware
"""
import os

import pytest

from armctl import connect_arm


@pytest.mark.hardware
@pytest.mark.parametrize("robot, env", [("ur", "ARMCTL_UR_HOST"), ("xarm", "ARMCTL_XARM_HOST")])
def test_connect_and_read_state(robot: str, env: str) -> None:
    host = os.environ.get(env)
    if not host:
        pytest.skip(f"set {env} to the robot's address")
    with connect_arm(robot, host=host) as arm:
        assert arm.is_connected
        assert len(arm.get_pose()) == 6
        assert len(arm.get_joint_state().positions) >= 5
    assert not arm.is_connected

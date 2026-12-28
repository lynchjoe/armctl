"""Exercises the wrist-only levelling loop against a simulated UR wrist.

The simulator is an idealised UR chain (J1 about z; J2/J3/J4 parallel about y;
J5 about z; J6 about y, with no fixed inter-frame rotations). That is the same
structure the driver's axis model claims, so these tests check the maths and
the guards — NOT the real robot's axis convention, which only
examples/ur_calibrate_wrist_axes.py can settle.

In this chain J6 (and so the flange normal) lies along the tool frame's y axis,
and a head bolted straight onto the flange points the same way. Levelling that
head then forces q5 to ~+/-90 deg, comfortably clear of the wrist singularity —
a real property of the geometry, not an artefact of the simulator.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from armctl.backends.universal_robots.config import URConfig
from armctl.backends.universal_robots.driver import URArm
from armctl.core.exceptions import MotionError
from armctl.core.transforms import angle_between, matrix_to_rotvec, rotx, roty, rotz
from armctl.core.types import JointState, MotionParams, Pose
from armctl.core.units import deg2rad

PARAMS = MotionParams(velocity=0.1, acceleration=0.5, blend_radius=0.0)

SIM_CONFIG = dict(
    host="sim",
    head_axis=(0.0, 1.0, 0.0),      # head points out of the flange
    flange_axis=(0.0, 1.0, 0.0),    # J6 axis in the tool frame, for this chain
    level_axis=(0.0, 0.0, -1.0),
    wrist_axis_n0=(0.0, 1.0, 0.0),
    wrist_axis_5_sign=1.0,
)


class SimURArm(URArm):
    """URArm with the RTDE layer replaced by closed-form kinematics."""

    def __init__(self, q, **overrides) -> None:
        super().__init__(URConfig(**{**SIM_CONFIG, **overrides}))
        self.q = np.asarray(q, dtype=float)
        self._connected = True
        self.moves = 0

    def _orientation(self) -> np.ndarray:
        q = self.q
        return rotz(q[0]) @ roty(q[1] + q[2] + q[3]) @ rotz(q[4]) @ roty(q[5])

    def get_pose(self) -> Pose:
        # Position is irrelevant to the levelling maths, which is purely angular.
        return Pose.from_vec((0.4, 0.1, 0.3, *matrix_to_rotvec(self._orientation())))

    def get_joint_state(self) -> JointState:
        return JointState(positions=tuple(self.q))

    def move_joints(self, target: JointState, params: MotionParams) -> None:
        self.q = np.asarray(target.positions, dtype=float)
        self.moves += 1

    def tilt(self) -> float:
        head = self._orientation() @ np.asarray(self.config.head_axis, dtype=float)
        return angle_between(head, self.config.level_axis)


def tilted_arm(j4_deg: float = 0.0, j5_deg: float = 0.0, q5_deg: float = 90.0,
               **overrides) -> SimURArm:
    """An arm whose head sits off level by a known amount.

    The head is level when q5 = +/-90 deg and q2+q3+q4 = -sign(q5)*90 deg, for
    any q1 and q6. Perturbing J4 tilts the head about the J4 axis; perturbing
    J5 tilts it about the orthogonal J5 axis. Tests want BOTH: a J4-only tilt
    is corrected by J4 alone and never touches the J5 column of the solve.
    """
    q1, q2, q3, q6 = 0.3, -1.2, 1.4, 0.4
    theta = -math.copysign(math.pi / 2, math.sin(deg2rad(q5_deg))) + deg2rad(j4_deg)
    q5 = deg2rad(q5_deg + j5_deg)
    return SimURArm([q1, q2, q3, theta - q2 - q3, q5, q6], **overrides)


def test_simulator_starts_at_the_requested_tilt():
    assert math.isclose(tilted_arm(j4_deg=3.0).tilt(), deg2rad(3.0), abs_tol=1e-9)
    assert math.isclose(tilted_arm(j5_deg=3.0).tilt(), deg2rad(3.0), abs_tol=1e-9)
    assert math.isclose(tilted_arm().tilt(), 0.0, abs_tol=1e-9)


def test_levels_within_tolerance():
    arm = tilted_arm(j4_deg=2.0, j5_deg=2.0)
    assert arm.tilt() > arm.config.level_tol_rad
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.tilt() <= arm.config.level_tol_rad


def test_moves_only_the_wrist():
    arm = tilted_arm(j4_deg=3.0, j5_deg=3.0)
    before = arm.q.copy()
    arm.level_treatment_head(PARAMS, verbose=False)
    assert np.allclose(arm.q[:3], before[:3])
    assert not np.allclose(arm.q[3:], before[3:])


def test_converges_in_a_few_steps():
    arm = tilted_arm(j4_deg=4.0, j5_deg=4.0)
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves <= arm.config.level_max_iters


def test_no_op_when_already_level():
    arm = tilted_arm()
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 0


def test_refuses_a_large_initial_tilt():
    arm = tilted_arm(j4_deg=25.0)
    with pytest.raises(MotionError, match="off level"):
        arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 0


def test_wrong_axis_sign_aborts_after_the_probe_step():
    """The point of the capped first step: a flipped convention is caught after
    one small move instead of being driven to completion."""
    arm = tilted_arm(j4_deg=4.0, j5_deg=4.0, wrist_axis_5_sign=-1.0)
    start = arm.tilt()
    with pytest.raises(MotionError, match="did not take"):
        arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 1
    assert arm.tilt() > start                                    # it got worse...
    assert arm.tilt() - start <= arm.config.level_probe_rad + 1e-9   # ...but only by the probe


def test_j5_sign_follows_q5_sign():
    """cross(z4, z6) == sin(q5) * z5, so the same configured constant has to
    work on both sides of the singularity."""
    for q5_deg in (90.0, -90.0):
        arm = tilted_arm(j4_deg=2.0, j5_deg=2.0, q5_deg=q5_deg)
        arm.level_treatment_head(PARAMS, verbose=False)
        assert arm.tilt() <= arm.config.level_tol_rad, f"failed at q5={q5_deg}"


def test_head_axis_offset_is_honoured():
    """A head bolted on at an angle levels that axis, not the flange."""
    skew = tuple(rotx(deg2rad(8.0)) @ np.array(SIM_CONFIG["head_axis"]))
    arm = tilted_arm(j4_deg=1.5, j5_deg=1.5, head_axis=skew)
    assert arm.tilt() > arm.config.level_tol_rad
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.tilt() <= arm.config.level_tol_rad


def test_wrist_axes_match_the_simulated_chain():
    """The axes the driver reconstructs must be the chain's actual axes."""
    arm = tilted_arm(j4_deg=2.0, j5_deg=2.0)
    q = arm.q
    B = rotz(q[0]) @ roty(q[1] + q[2] + q[3])
    expected = np.column_stack((
        rotz(q[0]) @ np.array([0.0, 1.0, 0.0]),      # z4
        B @ np.array([0.0, 0.0, 1.0]),               # z5
        B @ rotz(q[4]) @ np.array([0.0, 1.0, 0.0]),  # z6
    ))
    A, s = arm._wrist_axes(q, arm._orientation())
    assert np.allclose(A, expected, atol=1e-12)
    assert math.isclose(s, abs(math.sin(q[4])), abs_tol=1e-12)


@pytest.mark.parametrize("q5_deg", [0.0, 2.0, -2.0, 180.0])
def test_wrist_axes_refuse_the_singularity(q5_deg):
    arm = tilted_arm(j4_deg=2.0)
    arm.q[4] = deg2rad(q5_deg)
    with pytest.raises(MotionError, match="singularity"):
        arm._wrist_axes(arm.q, arm._orientation())

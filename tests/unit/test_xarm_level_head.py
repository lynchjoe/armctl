"""Exercises the xArm5 one-axle levelling routine against a simulated arm.

Simulated chain: J1 about base z; J2/J3/J4 parallel about the swung y axis;
a fixed half-turn about x so the flange hangs DOWN when q2+q3+q4 == 0; J5
about the flange normal. Orientation:

    R = Rz(q1) @ Ry(q2+q3+q4) @ Rx(twist) @ Rx(pi) @ Rz(q5)

`twist` is an optional kinematic error: a sideways lean of the flange normal
relative to the forearm (think bent wrist bracket). It tilts the head out of
the arm plane, which no joint can undo, so it must surface as `tilt_residual`.

The sim's J4 pin is Rz(q1) @ (0, 1, 0), so j4_axis_n0 = (0, 1, 0) is the
truth here. That says nothing about the real robot's sign; only hardware can.
Joint vectors are 7 long with the last two frozen at 0.0, as the SDK reports.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from armctl.backends.ufactory.config import XArm5Config
from armctl.backends.ufactory.driver import XArmArm
from armctl.core.exceptions import MotionError
from armctl.core.transforms import angle_between, matrix_to_rotvec, rotx, roty, rotz
from armctl.core.types import JointState, MotionParams, Pose
from armctl.core.units import deg2rad

PARAMS = MotionParams(velocity=0.1, acceleration=0.5, blend_radius=0.0)


class SimXArm5(XArmArm):
    """XArmArm with the SDK replaced by closed-form kinematics."""

    def __init__(self, q, twist_deg: float = 0.0, **overrides) -> None:
        super().__init__(XArm5Config(host="sim", **overrides))
        self.q = np.asarray(q, dtype=float)
        assert self.q.shape == (7,) and self.q[5] == 0.0 and self.q[6] == 0.0
        self.twist = deg2rad(twist_deg)
        self._connected = True
        self.moves = 0

    def _orientation(self) -> np.ndarray:
        q = self.q
        return (rotz(q[0]) @ roty(q[1] + q[2] + q[3])
                @ rotx(self.twist) @ rotx(math.pi) @ rotz(q[4]))

    def get_pose(self) -> Pose:
        # Position is irrelevant to the levelling maths, which is purely angular.
        return Pose.from_vec((0.44, 0.18, 0.14, *matrix_to_rotvec(self._orientation())))

    def get_joint_state(self) -> JointState:
        return JointState(positions=tuple(self.q))

    def move_joints(self, target: JointState, params: MotionParams) -> None:
        self.q = np.asarray(target.positions, dtype=float)
        self.moves += 1

    def tilt(self) -> float:
        head = self._orientation() @ np.asarray(self.config.head_axis, dtype=float)
        return angle_between(head, self.config.level_axis)


def tilted_arm(j4_deg: float = 0.0, **kw) -> SimXArm5:
    """Head off level by j4_deg within the arm plane (q2+q3+q4 == j4_deg)."""
    q1, q2, q3, q5 = 0.3, -1.2, 1.4, 0.4
    q4 = deg2rad(j4_deg) - q2 - q3
    return SimXArm5([q1, q2, q3, q4, q5, 0.0, 0.0], **kw)


# -- simulator sanity --------------------------------------------------------

def test_simulator_starts_at_the_requested_tilt():
    assert math.isclose(tilted_arm(3.0).tilt(), deg2rad(3.0), abs_tol=1e-9)
    assert math.isclose(tilted_arm().tilt(), 0.0, abs_tol=1e-9)
    assert math.isclose(tilted_arm(twist_deg=0.5).tilt(), deg2rad(0.5), abs_tol=1e-9)


# -- _split_correction -----------------------------------------------------

def test_split_correction_along_the_pin_is_all_dq4():
    """r exactly along the J4 pin: dq4 is +/-|r| and nothing is residual.
    Expected values are the construction itself (r = 0.01 * z4)."""
    arm = tilted_arm()
    z4 = rotz(arm.q[0]) @ np.array([0.0, 1.0, 0.0])
    for sign in (+1.0, -1.0):
        dq4, corr, resid = arm._split_correction(sign * 0.01 * z4, arm.q)
        assert math.isclose(dq4, sign * 0.01, abs_tol=1e-12)
        assert math.isclose(corr, 0.01, abs_tol=1e-12)
        assert math.isclose(resid, 0.0, abs_tol=1e-12)


def test_split_correction_across_the_pin_is_all_residual():
    """r along the in-plane horizontal (perpendicular to the pin): J4 can do
    nothing, so dq4 == 0 and the whole |r| is residual."""
    arm = tilted_arm()
    x_inplane = rotz(arm.q[0]) @ np.array([1.0, 0.0, 0.0])
    dq4, corr, resid = arm._split_correction(0.02 * x_inplane, arm.q)
    assert math.isclose(dq4, 0.0, abs_tol=1e-12)
    assert math.isclose(corr, 0.0, abs_tol=1e-12)
    assert math.isclose(resid, 0.02, abs_tol=1e-12)


def test_split_correction_is_pythagorean():
    """|r|^2 == corr^2 + resid^2 for a general r (orthogonal decomposition)."""
    arm = tilted_arm()
    r = np.array([0.004, -0.003, 0.0])
    dq4, corr, resid = arm._split_correction(r, arm.q)
    assert math.isclose(corr**2 + resid**2, float(r @ r), rel_tol=1e-9)


def test_wrist_twist_lands_in_residual_not_dq4():
    """A sideways flange lean is out of plane: the routine must report it as
    residual and leave J4 essentially alone."""
    arm = tilted_arm(0.0, twist_deg=0.5)
    r = arm._level_measurement()[0]
    dq4, corr, resid = arm._split_correction(r, arm.q)
    assert abs(dq4) < deg2rad(0.01)
    assert math.isclose(resid, deg2rad(0.5), abs_tol=1e-6)


# -- the routine end to end ---------------------------------------------------

def test_levels_within_tolerance():
    arm = tilted_arm(2.0)
    assert arm.tilt() > arm.config.level_tol_rad
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.tilt() <= arm.config.level_tol_rad


def test_single_axle_correction_is_exact():
    """One joint on one axle: no small-angle sum, so each move lands exactly.
    Under the 1.5 deg probe cap that is ONE move; over it, the capped probe
    plus ONE exact remainder, never a third."""
    arm = tilted_arm(1.0)
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 1 and arm.tilt() < 1e-9

    arm = tilted_arm(4.0)
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 2 and arm.tilt() < 1e-9


def test_moves_only_j4_and_keeps_the_seven_tuple():
    arm = tilted_arm(3.0)
    before = arm.q.copy()
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.q.shape == (7,)
    assert np.allclose(np.delete(arm.q, 3), np.delete(before, 3))
    assert not math.isclose(arm.q[3], before[3])


def test_no_op_when_already_level():
    arm = tilted_arm()
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 0


def test_refuses_a_large_initial_tilt():
    arm = tilted_arm(25.0)
    with pytest.raises(MotionError, match="off level"):
        arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 0


def test_level_axis_is_honoured():
    """Levelling against a non-vertical target (leaned tank) still converges
    when the lean lies in the arm plane."""
    arm = tilted_arm(2.0)
    target = rotz(arm.q[0]) @ roty(deg2rad(1.0)) @ np.array([0.0, 0.0, -1.0])
    arm.config.level_axis = tuple(target)
    arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.tilt() <= arm.config.level_tol_rad


# -- the post-move decision --------------------------------------------------

def test_wrong_axis_sign_aborts_after_the_probe_step():
    """Flipped j4_axis_n0: tilt grows on the first (capped) move, the
    did-not-take check fires, and the arm moved exactly once by <= probe."""
    arm = tilted_arm(4.0, j4_axis_n0=(0.0, -1.0, 0.0))
    start = arm.tilt()
    with pytest.raises(MotionError, match="did not take"):
        arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 1
    assert arm.tilt() > start
    assert arm.tilt() - start <= arm.config.level_probe_rad + 1e-9


def test_large_residual_raises_after_correcting_what_it_can():
    """Option A: J4 is corrected first, THEN the oversize residual raises."""
    arm = tilted_arm(1.0, twist_deg=2.0)           # residual 2 deg > 1 deg limit
    with pytest.raises(MotionError, match="residual"):
        arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 1
    assert math.isclose(arm.tilt(), deg2rad(2.0), abs_tol=1e-6)   # only the twist remains


def test_small_residual_is_tolerated():
    arm = tilted_arm(1.0, twist_deg=0.3)           # under the 1 deg limit
    arm.level_treatment_head(PARAMS, verbose=False)
    assert math.isclose(arm.tilt(), deg2rad(0.3), abs_tol=1e-6)


def test_residual_alone_raises_without_moving():
    """Already correctable-level but the residual is oversize: nothing to fix,
    so refuse before moving."""
    arm = tilted_arm(0.0, twist_deg=2.0)
    with pytest.raises(MotionError, match="residual"):
        arm.level_treatment_head(PARAMS, verbose=False)
    assert arm.moves == 0


def test_step_done_contract():
    """_level_step_done in isolation: True inside tolerance, False while
    converging, raises on a step that bought < 1/4 of what it commanded."""
    arm = tilted_arm()
    tol = arm.config.level_tol_rad
    assert arm._level_step_done(step=0.01, prev_corr=0.01, new_corr=0.5 * tol, resid=0.0) is True
    assert arm._level_step_done(step=0.01, prev_corr=0.02, new_corr=0.011, resid=0.0) is False
    with pytest.raises(MotionError, match="did not take"):
        arm._level_step_done(step=0.01, prev_corr=0.02, new_corr=0.019, resid=0.0)

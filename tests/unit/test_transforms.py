import math

import numpy as np
import pytest

from armctl.core.transforms import (
    angle_between,
    matrix_to_rotvec,
    normalize,
    rotation_between,
    rotvec_angle_between,
    rotvec_to_matrix,
    rotx,
    roty,
    rotz,
)


def test_rotvec_matrix_roundtrip():
    for r in [(0.1, -0.2, 0.3), (1.2, 0.0, 0.0), (0.0, 0.0, -2.9)]:
        back = matrix_to_rotvec(rotvec_to_matrix(r))
        assert np.allclose(back, r, atol=1e-9)


def test_rotvec_identity():
    assert np.allclose(rotvec_to_matrix((0, 0, 0)), np.eye(3))
    assert np.allclose(matrix_to_rotvec(np.eye(3)), np.zeros(3))


def test_matrix_to_rotvec_near_pi():
    """The antisymmetric part vanishes at theta = pi, so this hits the branch
    that recovers the axis from the symmetric part instead."""
    axis = normalize((1.0, -2.0, 0.5))
    r = axis * (math.pi - 1e-9)
    back = matrix_to_rotvec(rotvec_to_matrix(r))
    assert np.allclose(np.abs(back), np.abs(r), atol=1e-4)


def test_rotation_between_aligns_vectors():
    a, b = normalize((0.1, 0.2, 1.0)), normalize((0.0, 0.0, -1.0))
    R = rotvec_to_matrix(rotation_between(a, b))
    assert np.allclose(R @ a, b, atol=1e-12)


def test_rotation_between_is_minimal():
    """The correction must have no component about the axis being corrected —
    that is what keeps levelling from spending wrist travel on tool spin."""
    a, b = normalize((0.1, 0.2, 1.0)), normalize((0.0, 0.0, -1.0))
    assert abs(np.dot(rotation_between(a, b), a)) < 1e-12


def test_rotation_between_degenerate_cases():
    a = normalize((0.0, 0.0, 1.0))
    assert np.allclose(rotation_between(a, a), np.zeros(3))

    r = rotation_between(a, -a)                       # antiparallel
    assert math.isclose(float(np.linalg.norm(r)), math.pi, abs_tol=1e-9)
    assert np.allclose(rotvec_to_matrix(r) @ a, -a, atol=1e-12)


def test_angle_between():
    assert math.isclose(angle_between((1, 0, 0), (0, 1, 0)), math.pi / 2)
    assert math.isclose(angle_between((1, 0, 0), (1, 0, 0)), 0.0, abs_tol=1e-12)
    assert math.isclose(angle_between((1, 0, 0), (-1, 0, 0)), math.pi)


def test_normalize_rejects_zero():
    with pytest.raises(ValueError):
        normalize((0.0, 0.0, 0.0))


def test_rot_matrices_are_orthonormal():
    for R in (roty(0.7), rotz(-1.3)):
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-12)
        assert math.isclose(float(np.linalg.det(R)), 1.0, abs_tol=1e-12)


# -- rotvec_angle_between -----------------------------------------------------

def test_rotvec_angle_between_is_relative_rotation_angle():
    a = np.array([0.0, 0.0, 0.3])
    assert rotvec_angle_between(a, a) == pytest.approx(0.0, abs=1e-12)
    assert rotvec_angle_between(a, [0.0, 0.0, 0.3 + 1e-5]) == pytest.approx(1e-5, rel=1e-6)
    # 2 deg about x applied on top of a, via matrices
    b = matrix_to_rotvec(rotvec_to_matrix(a) @ rotx(np.radians(2)))
    assert rotvec_angle_between(a, b) == pytest.approx(np.radians(2))


def test_rotvec_angle_between_handles_sign_flip_near_pi():
    # same rotation written two ways: naive |a - b| would be ~2*pi
    t = np.pi - 1e-3
    a = np.array([t, 0.0, 0.0])
    b = -(2 * np.pi - t) * np.array([1.0, 0.0, 0.0])
    assert np.linalg.norm(a - b) > 6
    assert rotvec_angle_between(a, b) == pytest.approx(0.0, abs=1e-9)

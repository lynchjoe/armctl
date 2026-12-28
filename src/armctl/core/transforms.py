"""Rotation helpers, kept in one place so rotation-convention bugs have exactly
one home (the same reasoning as units.py).

CONVENTION: rotations are axis-angle rotation vectors in radians — the same
representation Pose uses for (rx, ry, rz) — and rotation matrices are 3x3
numpy arrays that map tool-frame vectors into the base frame.
"""
from __future__ import annotations

import numpy as np

# Below this angle a rotation is treated as identity and its axis as undefined.
_EPS = 1e-9


def normalize(v) -> np.ndarray:
    """Return v scaled to unit length. Raises on a zero-length vector."""
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    if n < _EPS:
        raise ValueError("cannot normalize a zero-length vector")
    return v / n


def rotx(theta: float) -> np.ndarray:
    """Rotation matrix for `theta` radians about the x axis."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1.0, 0.0, 0.0],
                     [0.0, c, -s],
                     [0.0, s, c]])


def roty(theta: float) -> np.ndarray:
    """Rotation matrix for `theta` radians about the y axis."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]])


def rotz(theta: float) -> np.ndarray:
    """Rotation matrix for `theta` radians about the z axis."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0.0],
                     [s,  c, 0.0],
                     [0.0, 0.0, 1.0]])


def rotvec_to_matrix(r) -> np.ndarray:
    """Axis-angle rotation vector (rad) -> 3x3 rotation matrix (Rodrigues)."""
    r = np.asarray(r, dtype=float)
    theta = float(np.linalg.norm(r))
    if theta < _EPS:
        return np.eye(3)
    k = r / theta
    K = np.array([[0.0, -k[2], k[1]],
                  [k[2], 0.0, -k[0]],
                  [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def matrix_to_rotvec(R) -> np.ndarray:
    """3x3 rotation matrix -> axis-angle rotation vector (rad).

    Handles both degenerate cases: theta near 0 (axis undefined, returns zero)
    and theta near pi (the antisymmetric part vanishes, so the axis is
    recovered from the symmetric part instead).
    """
    R = np.asarray(R, dtype=float)
    cos_theta = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    theta = float(np.arccos(cos_theta))

    if theta < 1e-8:
        return np.zeros(3)

    if np.pi - theta < 1e-6:
        # Near pi: (R + I)/2 == k k^T, so any nonzero column is k scaled by k[i].
        A = (R + np.eye(3)) / 2.0
        k_abs = np.sqrt(np.clip(np.diag(A), 0.0, 1.0))
        i = int(np.argmax(k_abs))
        k = A[:, i] / k_abs[i]
        return normalize(k) * theta

    axis = np.array([R[2, 1] - R[1, 2],
                     R[0, 2] - R[2, 0],
                     R[1, 0] - R[0, 1]]) / (2.0 * np.sin(theta))
    return axis * theta


def rotvec_angle_between(a, b) -> float:
    """Angle (rad, in [0, pi]) of the rotation taking rotation vector a to b,
    i.e. of R(a)^T R(b). Not |a - b|: rotvecs near pi can flip sign (r and
    -(2pi - |r|) r/|r| are the same rotation). atan2 keeps small angles exact."""
    R = rotvec_to_matrix(a).T @ rotvec_to_matrix(b)
    s = np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2.0
    c = (np.trace(R) - 1.0) / 2.0
    return float(np.arctan2(s, c))


def angle_between(a, b) -> float:
    """Angle in radians between two vectors. atan2 form stays accurate for the
    small angles that matter when checking how close to level something is."""
    a, b = normalize(a), normalize(b)
    return float(np.arctan2(np.linalg.norm(np.cross(a, b)), np.dot(a, b)))


def rotation_between(a, b) -> np.ndarray:
    """Rotation vector (rad) for the *minimal* rotation taking direction a onto
    direction b.

    Minimal matters: the result has no component about `a` itself, so applying
    it corrects the tilt without spending any motion spinning about the tool's
    own axis.

    For exactly antiparallel inputs the rotation is a half turn about an
    arbitrary perpendicular axis — genuinely ambiguous, so one is picked and
    the caller is expected to reject a correction that large on its magnitude.
    """
    a, b = normalize(a), normalize(b)
    c = np.cross(a, b)
    s = float(np.linalg.norm(c))
    theta = float(np.arctan2(s, np.dot(a, b)))

    if s < _EPS:
        if theta < np.pi / 2.0:          # already aligned
            return np.zeros(3)
        # Antiparallel: any axis perpendicular to a will do.
        seed = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        return normalize(np.cross(a, seed)) * theta

    return (c / s) * theta

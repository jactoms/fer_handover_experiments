"""
Rotations of the simulated hand, on scipy.spatial.transform (Rotation, Slerp).

A turn is a rotation vector phi (axis * angle, rad, in the hand's world frame), the rotation
exp([phi]x). At rest the hand frame is aligned with the world frame (timeline.py composes the
turns of the units).

Quaternions are (x, y, z, w), as in ROS messages and scipy's default (scalar last). The functions
keep the names the scenario code uses; each is a thin call into scipy.
"""
from __future__ import annotations

from typing import Sequence

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def skew(v: Sequence[float]) -> np.ndarray:
    """Return the cross-product matrix [v]x."""
    x, y, z = (float(c) for c in v)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def quat_from_rotvec(phi: Sequence[float]) -> np.ndarray:
    """Return the unit quaternion (x, y, z, w) of the rotation vector phi."""
    return Rotation.from_rotvec(np.asarray(phi, float)).as_quat()


def rotvec_from_quat(q: Sequence[float]) -> np.ndarray:
    """Return the rotation vector (angle in [0, pi]) of the unit quaternion q (x, y, z, w)."""
    return Rotation.from_quat(np.asarray(q, float)).as_rotvec()


def matrix_from_quat(q: Sequence[float]) -> np.ndarray:
    """Return the rotation matrix of the unit quaternion q (x, y, z, w)."""
    return Rotation.from_quat(np.asarray(q, float)).as_matrix()


def quat_multiply(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """Return the product a * b of quaternions (x, y, z, w): first b, then a."""
    return (Rotation.from_quat(np.asarray(a, float))
            * Rotation.from_quat(np.asarray(b, float))).as_quat()


def quat_conjugate(q: Sequence[float]) -> np.ndarray:
    """Return the inverse of a unit quaternion (x, y, z, w)."""
    return Rotation.from_quat(np.asarray(q, float)).inv().as_quat()


def angle_between(a: Sequence[float], b: Sequence[float]) -> float:
    """Return the angle (rad, [0, pi]) of the rotation between unit quaternions a and b."""
    return float((Rotation.from_quat(np.asarray(b, float))
                  * Rotation.from_quat(np.asarray(a, float)).inv()).magnitude())


def slerp(a: Sequence[float], b: Sequence[float], u: float) -> np.ndarray:
    """
    Interpolate spherically from a (u = 0) to b (u = 1), the short way round.

    The result's sign is chosen on a's side, so a sequence of interpolations stays continuous.
    """
    a = np.asarray(a, float)
    q = Slerp([0.0, 1.0], Rotation.from_quat([a, np.asarray(b, float)]))([u]).as_quat()[0]
    return -q if float(np.dot(q, a)) < 0.0 else q

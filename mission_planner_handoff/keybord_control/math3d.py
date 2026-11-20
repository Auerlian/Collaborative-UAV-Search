"""Quaternion and start-frame pose math; quaternion order is always x, y, z, w."""

from __future__ import annotations

import math
from typing import Iterable

import numpy as np


def normalized_quaternion(value: Iterable[float]) -> np.ndarray:
    q = np.asarray(tuple(value), dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("quaternion must contain four finite values")
    norm = float(np.linalg.norm(q))
    if norm < 1e-12:
        raise ValueError("zero quaternion is invalid")
    return q / norm


def quaternion_conjugate(q: Iterable[float]) -> np.ndarray:
    x, y, z, w = normalized_quaternion(q)
    return np.array((-x, -y, -z, w), dtype=float)


def quaternion_multiply(a: Iterable[float], b: Iterable[float]) -> np.ndarray:
    ax, ay, az, aw = normalized_quaternion(a)
    bx, by, bz, bw = normalized_quaternion(b)
    return normalized_quaternion(
        (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )
    )


def rotate_vector(q: Iterable[float], vector: Iterable[float]) -> np.ndarray:
    """Rotate a vector without normalizing the vector as a quaternion."""
    x, y, z, w = normalized_quaternion(q)
    vector_array = np.asarray(tuple(vector), dtype=float)
    q_vector = np.array((x, y, z), dtype=float)
    return vector_array + 2.0 * np.cross(q_vector, np.cross(q_vector, vector_array) + w * vector_array)


def quaternion_to_euler(q: Iterable[float]) -> tuple[float, float, float]:
    """Return roll, pitch, yaw for R = Rz(yaw) Ry(pitch) Rx(roll)."""
    x, y, z, w = normalized_quaternion(q)
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sin_pitch) if abs(sin_pitch) >= 1.0 else math.asin(sin_pitch)
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return roll, pitch, yaw


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Build x,y,z,w quaternion using the documented Z-Y-X convention."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return normalized_quaternion(
        (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )
    )


def quaternion_slerp(a: Iterable[float], b: Iterable[float], fraction: float) -> np.ndarray:
    """Shortest-arc spherical interpolation, including antipodal quaternions."""
    q0 = normalized_quaternion(a)
    q1 = normalized_quaternion(b)
    t = min(1.0, max(0.0, float(fraction)))
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        return normalized_quaternion(q0 + t * (q1 - q0))
    angle = math.acos(min(1.0, max(-1.0, dot)))
    scale = math.sin(angle)
    return normalized_quaternion(
        math.sin((1.0 - t) * angle) / scale * q0 + math.sin(t * angle) / scale * q1
    )


def relative_pose(
    origin_position: Iterable[float],
    origin_quaternion: Iterable[float],
    world_position: Iterable[float],
    world_quaternion: Iterable[float],
) -> tuple[np.ndarray, np.ndarray]:
    """Compute T_SB = inverse(T_WB0) * T_WB without subtracting Euler angles."""
    q_inverse = quaternion_conjugate(origin_quaternion)
    delta = np.asarray(tuple(world_position), dtype=float) - np.asarray(tuple(origin_position), dtype=float)
    return rotate_vector(q_inverse, delta), quaternion_multiply(q_inverse, world_quaternion)


def pose_record(position: Iterable[float], quaternion: Iterable[float]) -> dict[str, object]:
    q = normalized_quaternion(quaternion)
    p = np.asarray(tuple(position), dtype=float)
    roll, pitch, yaw = quaternion_to_euler(q)
    return {
        "position_m": {"x": float(p[0]), "y": float(p[1]), "z": float(p[2])},
        "quaternion_xyzw": {"x": float(q[0]), "y": float(q[1]), "z": float(q[2]), "w": float(q[3])},
        "euler_rpy_rad": {"rx": roll, "ry": pitch, "rz": yaw},
    }


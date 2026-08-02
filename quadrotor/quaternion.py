"""Quaternion operations for rigid body attitude representation."""

from __future__ import annotations

import math
from typing import Iterable, Tuple

Quaternion = Tuple[float, float, float, float]


def normalize(q: Iterable[float]) -> Quaternion:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0:
        raise ValueError("Zero quaternion cannot be normalized")
    return (w / n, x / n, y / n, z / n)


def conjugate(q: Iterable[float]) -> Quaternion:
    w, x, y, z = q
    return (w, -x, -y, -z)


def multiply(q1: Iterable[float], q2: Iterable[float]) -> Quaternion:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def rotate_vector(q: Iterable[float], v: Iterable[float]) -> Tuple[float, float, float]:
    qn = normalize(q)
    vx, vy, vz = v
    qp = (0.0, vx, vy, vz)
    qv = multiply(multiply(qn, qp), conjugate(qn))
    return (qv[1], qv[2], qv[3])


def from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)
    q = (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
    return normalize(q)

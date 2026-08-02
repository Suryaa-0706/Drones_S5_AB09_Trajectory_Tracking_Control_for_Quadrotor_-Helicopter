"""Decoupling quaternion parametrization utilities."""

from __future__ import annotations

from typing import Iterable, Tuple

from .quaternion import conjugate, multiply, normalize


def attitude_error(current_q: Iterable[float], desired_q: Iterable[float]) -> Tuple[float, float, float, float]:
    """Compute quaternion tracking error q_e = q_d * q_c^{-1}."""
    qe = multiply(normalize(desired_q), conjugate(normalize(current_q)))
    if qe[0] < 0.0:
        qe = tuple(-v for v in qe)
    return qe  # shortest-arc representation


def decoupled_coordinates(error_q: Iterable[float]) -> Tuple[float, float, float]:
    """Return vector part of attitude error as decoupled coordinates."""
    _, ex, ey, ez = normalize(error_q)
    return (ex, ey, ez)

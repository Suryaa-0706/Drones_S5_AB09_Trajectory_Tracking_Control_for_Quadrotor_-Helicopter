"""Reference trajectory generators."""

from __future__ import annotations

import math
from typing import Callable, Dict, Tuple

TrajectoryPoint = Dict[str, Tuple[float, float, float] | float]


def hover_trajectory(position: Tuple[float, float, float] = (0.0, 0.0, 1.0), yaw: float = 0.0) -> Callable[[float], TrajectoryPoint]:
    def _traj(_: float) -> TrajectoryPoint:
        return {"position": position, "velocity": (0.0, 0.0, 0.0), "acceleration": (0.0, 0.0, 0.0), "yaw": yaw}

    return _traj


def circular_trajectory(radius: float = 1.0, altitude: float = 1.0, period: float = 8.0) -> Callable[[float], TrajectoryPoint]:
    w = 2.0 * math.pi / period

    def _traj(t: float) -> TrajectoryPoint:
        x = radius * math.cos(w * t)
        y = radius * math.sin(w * t)
        z = altitude
        vx = -radius * w * math.sin(w * t)
        vy = radius * w * math.cos(w * t)
        ax = -radius * (w**2) * math.cos(w * t)
        ay = -radius * (w**2) * math.sin(w * t)
        return {
            "position": (x, y, z),
            "velocity": (vx, vy, 0.0),
            "acceleration": (ax, ay, 0.0),
            "yaw": math.atan2(vy, vx) if vx or vy else 0.0,
        }

    return _traj

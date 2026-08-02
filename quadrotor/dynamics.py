"""Minimal quadrotor dynamics model using quaternion attitude."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

from .config import QuadrotorConfig
from .quaternion import multiply, normalize, rotate_vector


@dataclass
class QuadrotorState:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    q: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    wx: float = 0.0
    wy: float = 0.0
    wz: float = 0.0


@dataclass
class ControlInput:
    thrust: float
    moments: Tuple[float, float, float]


class QuadrotorDynamics:
    """Time-discrete rigid-body quadrotor model."""

    def __init__(self, cfg: QuadrotorConfig) -> None:
        self.cfg = cfg

    def step(self, state: QuadrotorState, control: ControlInput, dt: float) -> QuadrotorState:
        thrust_world = rotate_vector(state.q, (0.0, 0.0, control.thrust))
        ax = thrust_world[0] / self.cfg.mass
        ay = thrust_world[1] / self.cfg.mass
        az = thrust_world[2] / self.cfg.mass - self.cfg.gravity

        vx = state.vx + ax * dt
        vy = state.vy + ay * dt
        vz = state.vz + az * dt

        x = state.x + vx * dt
        y = state.y + vy * dt
        z = state.z + vz * dt

        mx, my, mz = control.moments
        wx = state.wx + (mx / self.cfg.jx) * dt
        wy = state.wy + (my / self.cfg.jy) * dt
        wz = state.wz + (mz / self.cfg.jz) * dt

        omega = (0.0, wx, wy, wz)
        q_dot = multiply(state.q, omega)
        q_new = normalize(
            (
                state.q[0] + 0.5 * q_dot[0] * dt,
                state.q[1] + 0.5 * q_dot[1] * dt,
                state.q[2] + 0.5 * q_dot[2] * dt,
                state.q[3] + 0.5 * q_dot[3] * dt,
            )
        )

        return QuadrotorState(x=x, y=y, z=z, vx=vx, vy=vy, vz=vz, q=q_new, wx=wx, wy=wy, wz=wz)

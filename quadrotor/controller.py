"""Backstepping-inspired trajectory tracking controller."""

from __future__ import annotations

import math
from typing import Dict, Tuple

from .config import QuadrotorConfig
from .decoupled_param import attitude_error, decoupled_coordinates
from .dynamics import ControlInput, QuadrotorState
from .quaternion import from_euler


class BacksteppingController:
    """Controller based on translational/attitude error backstepping structure."""

    def __init__(self, cfg: QuadrotorConfig) -> None:
        self.cfg = cfg

    def control(self, state: QuadrotorState, reference: Dict[str, Tuple[float, float, float] | float]) -> ControlInput:
        px, py, pz = reference["position"]
        vx_ref, vy_ref, vz_ref = reference["velocity"]
        ax_ref, ay_ref, az_ref = reference["acceleration"]
        yaw_ref = float(reference["yaw"])

        ex = px - state.x
        ey = py - state.y
        ez = pz - state.z
        evx = vx_ref - state.vx
        evy = vy_ref - state.vy
        evz = vz_ref - state.vz

        ux = ax_ref + self.cfg.kx * ex + self.cfg.kv * evx
        uy = ay_ref + self.cfg.kx * ey + self.cfg.kv * evy
        uz = az_ref + self.cfg.kx * ez + self.cfg.kv * evz + self.cfg.gravity

        thrust = self.cfg.mass * max(0.0, uz)

        phi_d = math.atan2(-uy, uz)
        theta_d = math.atan2(ux, uz)
        q_des = from_euler(phi_d, theta_d, yaw_ref)

        qe = attitude_error(state.q, q_des)
        eqx, eqy, eqz = decoupled_coordinates(qe)

        mx = self.cfg.kq * eqx - self.cfg.kw * state.wx
        my = self.cfg.kq * eqy - self.cfg.kw * state.wy
        mz = self.cfg.kq * eqz - self.cfg.kw * state.wz

        return ControlInput(thrust=thrust, moments=(mx, my, mz))

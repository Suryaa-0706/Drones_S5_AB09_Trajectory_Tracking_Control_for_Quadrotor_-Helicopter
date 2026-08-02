"""Simulation orchestration for trajectory tracking."""

from __future__ import annotations

from dataclasses import asdict
from typing import Callable, Dict, List

from .config import QuadrotorConfig, SimulationConfig
from .controller import BacksteppingController
from .dynamics import QuadrotorDynamics, QuadrotorState


def simulate(
    trajectory: Callable[[float], Dict[str, object]],
    sim_cfg: SimulationConfig = SimulationConfig(),
    quad_cfg: QuadrotorConfig = QuadrotorConfig(),
    initial_state: QuadrotorState | None = None,
) -> List[Dict[str, object]]:
    state = initial_state or QuadrotorState()
    dynamics = QuadrotorDynamics(quad_cfg)
    controller = BacksteppingController(quad_cfg)

    history: List[Dict[str, object]] = []
    steps = int(sim_cfg.duration / sim_cfg.dt)
    for k in range(steps + 1):
        t = k * sim_cfg.dt
        ref = trajectory(t)
        u = controller.control(state, ref)
        history.append({"t": t, "state": asdict(state), "reference": ref, "control": asdict(u)})
        state = dynamics.step(state, u, sim_cfg.dt)
    return history

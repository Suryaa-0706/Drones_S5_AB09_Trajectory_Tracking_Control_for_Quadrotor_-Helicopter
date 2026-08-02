"""Run a sample trajectory-tracking simulation."""

from quadrotor.config import SimulationConfig
from quadrotor.simulation import simulate
from quadrotor.trajectory import circular_trajectory
from quadrotor.visualization import plot_position


if __name__ == "__main__":
    history = simulate(circular_trajectory(), sim_cfg=SimulationConfig(duration=6.0, dt=0.01))
    plot_position(history)

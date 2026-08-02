from dataclasses import dataclass, field
import numpy as np


@dataclass
class PhysicalParams:
    mass: float = 1.2
    gravity: float = 9.81
    inertia: np.ndarray = field(default_factory=lambda: np.diag([0.02, 0.02, 0.04]))


@dataclass
class ControllerGains:
    k_p: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 8.0]))
    k_v: np.ndarray = field(default_factory=lambda: np.array([4.5, 4.5, 5.0]))
    k_q: np.ndarray = field(default_factory=lambda: np.array([8.0, 8.0, 4.0]))
    k_w: np.ndarray = field(default_factory=lambda: np.array([0.8, 0.8, 0.6]))


@dataclass
class SimulationConfig:
    dt: float = 0.01
    duration: float = 20.0


@dataclass
class TrajectoryConfig:
    radius: float = 2.0
    omega: float = 0.5
    z_base: float = 1.0
    z_amp: float = 0.5
    z_omega: float = 0.25
    yaw_rate: float = 0.2

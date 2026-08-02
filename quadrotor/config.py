"""Configuration models for quadrotor simulation and control."""

from dataclasses import dataclass


@dataclass(frozen=True)
class QuadrotorConfig:
    """Physical and control parameters for a quadrotor."""

    mass: float = 1.0
    gravity: float = 9.81
    jx: float = 0.02
    jy: float = 0.02
    jz: float = 0.04
    kx: float = 4.0
    kv: float = 3.0
    kq: float = 8.0
    kw: float = 1.5


@dataclass(frozen=True)
class SimulationConfig:
    """Numerical integration settings."""

    dt: float = 0.01
    duration: float = 10.0

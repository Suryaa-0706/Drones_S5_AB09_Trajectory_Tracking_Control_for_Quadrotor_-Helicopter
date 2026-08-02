from dataclasses import dataclass
import numpy as np
from quadrotor.config import TrajectoryConfig


@dataclass
class DesiredTrajectory:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    yaw: float
    yaw_rate: float


class HelicalTrajectory:
    def __init__(self, config: TrajectoryConfig):
        self.config = config

    def sample(self, t: float) -> DesiredTrajectory:
        c = self.config
        x = c.radius * np.cos(c.omega * t)
        y = c.radius * np.sin(c.omega * t)
        z = c.z_base + c.z_amp * np.sin(c.z_omega * t)

        vx = -c.radius * c.omega * np.sin(c.omega * t)
        vy = c.radius * c.omega * np.cos(c.omega * t)
        vz = c.z_amp * c.z_omega * np.cos(c.z_omega * t)

        ax = -c.radius * c.omega**2 * np.cos(c.omega * t)
        ay = -c.radius * c.omega**2 * np.sin(c.omega * t)
        az = -c.z_amp * c.z_omega**2 * np.sin(c.z_omega * t)

        yaw = c.yaw_rate * t
        return DesiredTrajectory(
            position=np.array([x, y, z]),
            velocity=np.array([vx, vy, vz]),
            acceleration=np.array([ax, ay, az]),
            yaw=yaw,
            yaw_rate=c.yaw_rate,
        )

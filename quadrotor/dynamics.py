from dataclasses import dataclass, field
import numpy as np
from quadrotor.config import PhysicalParams
from quadrotor.quaternion import Quaternion


@dataclass
class QuadrotorState:
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    quaternion: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))


class QuadrotorDynamics:
    def __init__(self, params: PhysicalParams):
        self.params = params
        self.state = QuadrotorState()
        self.inv_inertia = np.linalg.inv(self.params.inertia)

    def reset(self, state: QuadrotorState | None = None) -> None:
        self.state = state if state is not None else QuadrotorState()

    def _quat_rate(self, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        omega = np.array([0.0, w[0], w[1], w[2]])
        return 0.5 * Quaternion.multiply(q, omega)

    def step(self, thrust: float, torque: np.ndarray, dt: float) -> QuadrotorState:
        s = self.state
        gravity_vec = np.array([0.0, 0.0, -self.params.gravity])
        thrust_world = Quaternion.rotate_vector(s.quaternion, np.array([0.0, 0.0, thrust]))

        acceleration = gravity_vec + thrust_world / self.params.mass
        wdot = self.inv_inertia @ (
            torque - np.cross(s.angular_velocity, self.params.inertia @ s.angular_velocity)
        )
        qdot = self._quat_rate(s.quaternion, s.angular_velocity)

        s.position = s.position + dt * s.velocity
        s.velocity = s.velocity + dt * acceleration
        s.angular_velocity = s.angular_velocity + dt * wdot
        s.quaternion = Quaternion.normalize(s.quaternion + dt * qdot)
        return s

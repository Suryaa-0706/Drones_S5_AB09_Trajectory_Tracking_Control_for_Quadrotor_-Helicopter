from dataclasses import dataclass
import numpy as np
from quadrotor.config import ControllerGains, PhysicalParams
from quadrotor.dynamics import QuadrotorState
from quadrotor.quaternion import Quaternion
from quadrotor.trajectory import DesiredTrajectory
from quadrotor.utils import clamp, normalize


@dataclass
class ControlCommand:
    thrust: float
    torque: np.ndarray


class BacksteppingQuaternionController:
    def __init__(self, gains: ControllerGains, params: PhysicalParams):
        self.gains = gains
        self.params = params

    def _desired_quaternion(self, accel_cmd: np.ndarray, yaw: float) -> np.ndarray:
        zb = normalize(accel_cmd)
        xc = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        yb = normalize(np.cross(zb, xc))
        xb = normalize(np.cross(yb, zb))

        r_des = np.column_stack((xb, yb, zb))
        return Quaternion.from_rotation_matrix(r_des)

    def _quaternion_error(self, q: np.ndarray, qd: np.ndarray) -> np.ndarray:
        qe = Quaternion.multiply(Quaternion.conjugate(qd), q)
        if qe[0] < 0:
            qe = -qe
        return qe[1:]

    def compute(self, state: QuadrotorState, ref: DesiredTrajectory) -> ControlCommand:
        e_p = state.position - ref.position
        e_v = state.velocity - ref.velocity

        a_cmd = (
            ref.acceleration
            - self.gains.k_p * e_p
            - self.gains.k_v * e_v
            + np.array([0.0, 0.0, self.params.gravity])
        )

        q_des = self._desired_quaternion(a_cmd, ref.yaw)
        thrust_dir = Quaternion.rotate_vector(state.quaternion, np.array([0.0, 0.0, 1.0]))
        thrust = self.params.mass * float(np.dot(a_cmd, thrust_dir))
        thrust = clamp(thrust, 0.0, 2.5 * self.params.mass * self.params.gravity)

        q_err = self._quaternion_error(state.quaternion, q_des)
        w_des = np.array([0.0, 0.0, ref.yaw_rate])
        w_err = state.angular_velocity - w_des

        torque = -self.gains.k_q * q_err - self.gains.k_w * w_err
        return ControlCommand(thrust=thrust, torque=torque)

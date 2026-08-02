import numpy as np
from quadrotor.config import SimulationConfig
from quadrotor.controller import BacksteppingQuaternionController
from quadrotor.dynamics import QuadrotorDynamics
from quadrotor.trajectory import HelicalTrajectory
from quadrotor.utils import History


class Simulator:
    def __init__(
        self,
        dynamics: QuadrotorDynamics,
        controller: BacksteppingQuaternionController,
        trajectory: HelicalTrajectory,
        config: SimulationConfig,
    ):
        self.dynamics = dynamics
        self.controller = controller
        self.trajectory = trajectory
        self.config = config

    def run(self) -> History:
        steps = int(self.config.duration / self.config.dt)
        history = History()

        for k in range(steps):
            t = k * self.config.dt
            ref = self.trajectory.sample(t)
            cmd = self.controller.compute(self.dynamics.state, ref)
            state = self.dynamics.step(cmd.thrust, cmd.torque, self.config.dt)

            history.append(
                t,
                position=state.position,
                velocity=state.velocity,
                attitude=state.quaternion,
                angular_velocity=state.angular_velocity,
                position_ref=ref.position,
                velocity_ref=ref.velocity,
            )

        return history

    @staticmethod
    def tracking_rmse(history: History) -> float:
        pos = history.as_array("position")
        pref = history.as_array("position_ref")
        err = pos - pref
        return float(np.sqrt(np.mean(np.sum(err**2, axis=1))))

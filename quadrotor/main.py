from quadrotor.config import (
    ControllerGains,
    PhysicalParams,
    SimulationConfig,
    TrajectoryConfig,
)
from quadrotor.controller import BacksteppingQuaternionController
from quadrotor.dynamics import QuadrotorDynamics
from quadrotor.simulator import Simulator
from quadrotor.trajectory import HelicalTrajectory
from quadrotor.visualization import Visualizer


def main() -> None:
    params = PhysicalParams()
    gains = ControllerGains()
    sim_cfg = SimulationConfig()
    traj_cfg = TrajectoryConfig()

    dynamics = QuadrotorDynamics(params)
    controller = BacksteppingQuaternionController(gains, params)
    trajectory = HelicalTrajectory(traj_cfg)
    simulator = Simulator(dynamics, controller, trajectory, sim_cfg)

    history = simulator.run()
    rmse = Simulator.tracking_rmse(history)
    print(f"Tracking RMSE: {rmse:.3f} m")

    Visualizer.plot_trajectory(history)


if __name__ == "__main__":
    main()

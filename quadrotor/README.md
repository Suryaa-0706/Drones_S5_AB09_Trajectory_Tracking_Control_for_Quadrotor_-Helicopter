# Quadrotor Trajectory Tracking Simulation

This module simulates a quadrotor trajectory tracking controller based on backstepping with decoupled quaternion attitude parametrization.

## Structure

- `config.py`: simulation, controller, physical, and trajectory configuration dataclasses.
- `dynamics.py`: rigid-body translational and rotational quadrotor dynamics.
- `quaternion.py`: quaternion algebra and rotation conversion helpers.
- `controller.py`: backstepping controller producing thrust and torque commands.
- `trajectory.py`: helical reference trajectory generator.
- `simulator.py`: integration loop and performance metrics.
- `visualization.py`: trajectory and tracking-error plots.
- `utils.py`: normalization, clamping, and history utilities.
- `main.py`: runnable simulation entrypoint.

## Setup

```bash
python -m pip install -r quadrotor/requirements.txt
```

## Run

```bash
python -m quadrotor.main
```

The simulation prints trajectory RMSE and opens plots for tracked versus reference trajectory.

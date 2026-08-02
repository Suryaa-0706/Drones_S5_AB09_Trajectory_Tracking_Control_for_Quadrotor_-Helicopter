# Drones_S5_AB09_Trajectory_Tracking_Control_for_Quadrotor_-Helicopter

Complete Python implementation of trajectory tracking for a quadrotor helicopter inspired by backstepping control with a decoupled quaternion parametrization.

## Project structure

- `quadrotor/config.py`: physical and simulation configuration dataclasses
- `quadrotor/quaternion.py`: quaternion math operations
- `quadrotor/decoupled_param.py`: decoupled quaternion error parametrization
- `quadrotor/dynamics.py`: rigid-body quadrotor dynamics model
- `quadrotor/controller.py`: backstepping-inspired tracking controller
- `quadrotor/trajectory.py`: reference trajectory generators (hover, circle)
- `quadrotor/simulation.py`: simulation loop and data capture
- `quadrotor/visualization.py`: plotting helpers
- `tests/`: focused unit tests for core behavior

## Run tests

```bash
python -m unittest discover -s tests -v
```

## Run a simulation

```bash
python main.py
```

`main.py` runs circular trajectory tracking and plots tracked/reference position (requires `matplotlib` for plotting).

<div align="center">

<!-- Replace with your university logo -->
<img src="C:\Users\Mahendra\Downloads\logo-branding-amrita-universiy-2024.jpeg" alt="Amrita Vishwa Vidyapeetham" width="180"/>

# Trajectory Tracking Control for a Quadrotor using Backstepping with Decoupled Quaternion Parametrization

### Department of Computer Science and Engineering
### Amrita Vishwa Vidyapeetham

</div>

---

# 👥 Team Members

| Name | Roll Number | Email |
|------|-------------|-------|
| Mula Venkata Surya Mahendra | CB.SC.U4AIE24033 | cb.sc.u4aie24033@cb.students.amrita.edu |
| Kallam Prathep Reddy | CB.SC.U4AIE24027 | cb.sc.u4aie24027@cb.students.amrita.edu |
| Surabhi Saha | CB.SC.U4AIE24057 | cb.sc.u4aie24057@cb.students.amrita.edu |
| Chaitanya Nambiar | CB.SC.U4AIE24013 | cb.sc.u4aie24013@cb.students.amrita.edu |
| Anakha S | CB.SC.U4AIE24006 | cb.sc.u4aie24006@cb.students.amrita.edu |

---

# 📌 Project Title

**Trajectory Tracking Control for a Quadrotor using Backstepping with Decoupled Quaternion Parametrization**

---

# 📖 Abstract

Quadrotor Unmanned Aerial Vehicles (UAVs) possess highly nonlinear and underactuated dynamics, making accurate trajectory tracking a challenging control problem. This project implements a nonlinear trajectory tracking controller based on the Backstepping control technique combined with a Decoupled Quaternion Attitude Parametrization.

Unlike conventional quaternion-based controllers, the proposed approach separates the quadrotor orientation into two independent rotations: one controlling the thrust vector (roll and pitch) and another controlling the heading (yaw). This decomposition eliminates the coupling between translational and yaw dynamics, simplifies controller design, and enables accurate trajectory tracking while guaranteeing asymptotic stability through Lyapunov-based analysis.

The implementation includes quadrotor dynamic modeling, quaternion mathematics, trajectory generation, recursive backstepping control, numerical simulation, and visualization of the tracking performance.

---

# 🚁 Introduction

Quadrotors are Vertical Take-Off and Landing (VTOL) aerial vehicles widely used in surveillance, inspection, mapping, agriculture, search-and-rescue, and autonomous navigation.

Although mechanically simple, quadrotors are difficult to control because:

- They possess **6 Degrees of Freedom (DOF)**.
- They have only **4 independent control inputs**, making them underactuated.
- Their translational and rotational dynamics are highly nonlinear and strongly coupled.

Traditional linear controllers perform well only near hover conditions and become less effective during aggressive maneuvers. Euler-angle representations introduce singularities (gimbal lock), while conventional quaternion controllers still exhibit coupling between yaw and translational motion.

To overcome these limitations, this project implements a **Backstepping-based nonlinear controller** using a **Decoupled Quaternion Parametrization**, allowing position and heading to be controlled independently.

---

# 🏗 Methodology

The implementation follows the methodology proposed in the reference paper.

## 1. Quadrotor Dynamic Model

The quadrotor dynamics are modeled using:

- Translational dynamics
- Rotational dynamics
- Newton-Euler equations
- Total thrust
- Body torques

---

## 2. Quaternion Attitude Representation

Instead of representing orientation using a single quaternion,

\[
q
\]

the controller decomposes it into

\[
q = q_{xy} \circ q_z
\]

where

- **qxy**
  - Controls the thrust direction
  - Responsible for roll and pitch
  - Used for position tracking

- **qz**
  - Controls the heading angle
  - Responsible for yaw motion

This decomposition removes the interaction between position tracking and yaw control.

---

## 3. Backstepping Controller

A recursive nonlinear controller is designed using Lyapunov stability theory.

The controller is implemented in multiple stages:

- Position error computation
- Velocity error computation
- Desired thrust calculation
- Thrust error compensation
- Desired angular velocity
- Angular velocity control
- Heading controller

Each stage introduces a virtual control input until the final physical control inputs are obtained.

---

## 4. Trajectory Generation

The simulator supports multiple reference trajectories including:

- Hover
- Circular trajectory
- Vertical helix
- Waypoint tracking
- Figure-eight trajectory

---

## 5. Simulation

The nonlinear equations are numerically integrated using Python.

Outputs include:

- Position
- Velocity
- Quaternion attitude
- Angular velocity
- Control inputs

---

# 📂 Project Structure

```
project/
│
├── controller/
│
├── dynamics/
│
├── quaternion/
│
├── trajectory/
│
├── simulator/
│
├── visualization/
│
├── docs/
│
├── tests/
│
├── main.py
│
└── README.md
```

---

# 📊 Results

The implemented controller demonstrates:

| Feature | Observation |
|----------|-------------|
| Position Tracking | Accurate trajectory following |
| Heading Tracking | Independent yaw control |
| Stability | Lyapunov asymptotic stability |
| Quaternion Representation | No Euler singularities |
| Decoupling | Eliminates yaw-position interference |
| Computational Cost | Suitable for real-time implementation |

The reference paper experimentally validated the controller on an AscTec Hummingbird quadrotor, where it achieved smooth trajectory tracking with low computational overhead (approximately 16% CPU usage), successful set-point transitions up to 2.2 m/s with 22° tilt, and accurate vertical helix tracking without noticeable phase delay. :contentReference[oaicite:1]{index=1}

---

# 📈 Figures

## Quadrotor Model

> Insert image

```
docs/images/quadrotor_model.png
```

---

## Quaternion Decomposition

> Insert Figure showing

```
I Frame
 ↓
 qxy
 ↓
 Auxiliary Frame
 ↓
 qz
 ↓
 Body Frame
```

---

## Controller Architecture

> Insert block diagram

```
Trajectory

↓

Backstepping Controller

↓

Quadrotor Dynamics

↓

State Feedback
```

---

## Simulation Results

Add plots for

- Desired vs Actual X

- Desired vs Actual Y

- Desired vs Actual Z

- Desired vs Actual Heading

- Position Error

- Control Inputs

---

# 🎥 Animation

Include a GIF or MP4 demonstrating the quadrotor following the desired trajectory.

Example:

```
docs/animation/trajectory.gif
```

or

```
docs/animation/demo.mp4
```

---

# 💻 Technologies Used

- Python
- NumPy
- SciPy
- Matplotlib
- PyQuaternion
- VS Code
- Git
- GitHub

---

# 🎯 Future Improvements

- Adaptive Backstepping Control
- Disturbance Observer
- Sliding Mode Extension
- ROS2 Integration
- PX4/Gazebo Simulation
- Hardware-in-the-loop Testing
- Real Quadrotor Deployment

---

# 📚 References

## Base Paper

Paul De Monte, Boris Lohmann

**Trajectory Tracking Control for a Quadrotor Helicopter based on Backstepping using a Decoupling Quaternion Parametrization**

21st Mediterranean Conference on Control and Automation (MED), 2013.

https://ieeexplore.ieee.org/document/6608824

---

## Additional References

1. Krstić, Kanellakopoulos & Kokotović

   *Nonlinear and Adaptive Control Design*

   https://onlinelibrary.wiley.com/doi/book/10.1002/9781119174975

2. T. Hamel, R. Mahony

   Dynamic Modelling and Configuration Stabilization for an X4-Flyer

3. R. Mahony, V. Kumar, P. Corke

   Multirotor Aerial Vehicles: Modeling, Estimation and Control

   https://ieeexplore.ieee.org/document/5717652

4. Steven W. Beard

   Quadrotor Dynamics and Control

   https://scholarsarchive.byu.edu/facpub/1325/

---

# 📄 License

This project is developed for academic purposes at **Amrita Vishwa Vidyapeetham**.

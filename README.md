# Satellite Attitude Control System (ACS) Simulator

*A High-Fidelity, Noise-Driven Satellite Dynamics and Control Simulation with 3D Visualization and Automated NASA/SpaceX-Style Reporting*

## Overview

This project implements a complete **3-axis Attitude Control System (ACS)** for a simulated CubeSat in Low Earth Orbit (LEO). It integrates high-fidelity rotational dynamics, reaction wheel actuation, LQR + PD control algorithms, stochastic disturbances and sensor/actuator noise, real-time 3D CubeSat visualization, automated PNG plot generation, and a NASA/SpaceX hybrid PDF technical report. Each run produces non-deterministic results due to noise, disturbances, and randomized initial conditions.

## Key Features

### ✔ High-Fidelity Satellite Dynamics
- Quaternion attitude propagation
- Reaction wheel torque modeling
- Gravity-gradient torque
- Non-linear Euler rotational dynamics
- Orbital rate influence

### ✔ Control System
- Linear Quadratic Regulator (LQR)
- PD fallback controller
- 6-state error vector: [q_vector_error, angular_velocity_error]

### ✔ Realistic Noise & Disturbances
- Sensor noise
- Actuator noise
- Random disturbance torques
- Solar pressure component
- Gravity-gradient perturbations
- Random initial attitude & angular velocity

### ✔ 3D Visualization (VPython)
- Metallic CubeSat body
- Six solar panels
- **Three spinning reaction wheels**
- Smooth quaternion-driven orientation updates

### ✔ Automated Reporting

The simulator automatically produces:
- `acs_results.png` – Angular velocity, Euler angles, and torque plots
- `acs_report.pdf` – Full NASA/SpaceX-style technical report:
  - Abstract
  - System modeling
  - Control laws
  - Telemetry tables
  - Embedded plots
  - Engineering conclusions

## Repository Structure
```
Satellite-ACS/
│
├── main.py
├── acs_results.png
├── acs_report.pdf
│
└── satellite_acs_simulator/
    └── src/
        ├── dynamics/
        │   └── satellite_dynamics.py
        ├── control/
        │   └── satellite_control.py
        └── visualization/
            └── satellite_visualization.py
```

## Installation

### 1. Clone the repository
```bash
git clone https://github.com/yourusername/Satellite-ACS
cd Satellite-ACS
```

### 2. Install dependencies
```bash
pip install numpy matplotlib vpython reportlab
```

## Run the Simulation
```bash
python main.py
```

You will see:
- Real-time 3D CubeSat visualization
- Simulation executing for ~60 seconds
- Matplotlib plot window
- Generated files: `acs_results.png`, `acs_report.pdf`

## System Modeling Details

### Attitude Dynamics (Quaternions)
```
q̇ = ½ q ⊗ ω
```

### Rotational Dynamics
```
I ω̇ = τc + τd + τg − ω × (Iω)
```

### Gravity-Gradient Torque
```
τgrav = 3ωorb² (Ix − Iz)(rb × ẑ)
```

### LQR Control Law
```
x = [qvec, ω−ωd], τ = −Kx
```

## Visualization

The VPython window renders:
- A high-detail CubeSat with metallic body
- Six solar panels
- Three internal spinning reaction wheels
- Real-time quaternion-driven attitude motion

## Example Telemetry Output

| Metric | Value |
|--------|-------|
| Final Quaternion | [0.7715, -0.0882, -0.0305, -0.6293] |
| Final Euler Angles (deg) | [-5.68, -9.10, -77.95] |
| Final Angular Velocity | [0.0909, 0.0124, 0.0279] |
| RMS Attitude Error | 62.68 deg |
| Max Control Torque | 0.100 Nm |
| Duration | 60 s |


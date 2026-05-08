# Inverted Pendulum Controllers

A comprehensive repository for designing and implementing advanced control algorithms for inverted pendulum systems. This project explores various control strategies to stabilize and balance an inverted pendulum on a cart system.

## Overview

This repository contains implementations of different control methodologies applied to inverted pendulum systems. The primary focus is on developing robust controllers that can stabilize the inherently unstable dynamics of an inverted pendulum configuration. The project combines theoretical control design with practical simulation and hardware testing frameworks.

## Project Structure

```
Inverted_Pendulum_Controllers/
├── README.md
└── LQR/                              # Project 1: Linear Quadratic Regulator
    ├── main.m                        # System linearization for Simscape model - computes A, B, K
    ├── lqr_inv_pendulum_code.m       # Independent LQR implementation using ideal theoretical dynamics
    └── sim_file.slx                  # Simulink/Simscape model of real nonlinear system
```

## Project 1: LQR Controller for Inverted Pendulum

### Objective
Develop a Linear Quadratic Regulator (LQR) controller to stabilize an inverted pendulum system by minimizing a cost function that balances control effort and system state deviations.

### System Architecture

This project implements the same LQR control strategy through two independent approaches with different dynamics models:

#### 1. **Theoretical Implementation (`lqr_inv_pendulum_code.m`)**
- Implements LQR controller using ideal inverted pendulum dynamics with damping
- Uses analytical dynamics that can be derived by hand (textbook model)
- Provides a reference implementation for the control strategy
- Independent implementation created as an alternative approach

#### 2. **Practical Hardware Implementation (`main.m` + `sim_file.slx`)**
- Applies LQR controller to a real nonlinear Simscape system model
- System dynamics cannot be obtained analytically due to system complexity
- Uses system linearization to extract state-space matrices **A** and **B** from the nonlinear model
- Represents the primary practical implementation for hardware deployment

### Workflow

The LQR control strategy is implemented through two parallel approaches:

**Practical System (Primary Implementation):**
1. **System Linearization (`main.m`)**
   - Performs system linearization on the nonlinear Simscape model
   - Extracts state-space matrices **A** and **B** at the operating point
   - Computes the optimal gain matrix **K** using LQR optimization
   - Provides controller parameters for deployment in Simulink

2. **Hardware-in-the-Loop Simulation (`sim_file.slx`)**
   - Simscape model of the real nonlinear system
   - Applies computed gain matrix **K** directly to the physical model
   - Simulates closed-loop system behavior with realistic dynamics

**Theoretical Reference (Independent Implementation):**
3. **Ideal System Simulation (`lqr_inv_pendulum_code.m`)**
   - Implements LQR with theoretical inverted pendulum dynamics (hand-derived model with damping)
   - Provides an independent reference implementation of the same control strategy
   - Useful for understanding controller behavior in ideal conditions

## Key Components

- **A Matrix**: State transition matrix describing system dynamics
- **B Matrix**: Input matrix relating control input to state changes
- **K Gain**: Optimal feedback gain computed by LQR algorithm
- **Simscape Model**: Detailed mechanical model of inverted pendulum with realistic physics
- **LQR Controller**: Optimal control law minimizing quadratic cost function

## Future Work

This repository will be expanded to include implementations of additional control strategies and methodologies:
- PID Controllers
- Model Predictive Control (MPC)
- Robust Control Techniques
- Adaptive Control Schemes
- Neural Network-based Controllers

Each new controller approach will follow the same dual-integration framework (theoretical simulation + practical Simscape model) for consistent validation and comparison.

## Requirements

- MATLAB R2020b or later
- Simulink
- Simscape
- Control System Toolbox

## Usage

**For the Practical Simscape System:**
1. Run `main.m` to perform system linearization and compute gain matrix **K**
2. Open `sim_file.slx` and run simulation with the computed controller gain

**For Theoretical Reference:**
- Run `lqr_inv_pendulum_code.m` to simulate LQR control on ideal inverted pendulum dynamics

---

**Status**: Project 1 (LQR) - In Development | **Next Phase**: Alternative control methodologies


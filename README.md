# Autonomous Drone Racing MPC

This repository contains our solution for the Autonomous Drone Racing project. The original course
framework was extended with a nonlinear Model Predictive Controller (MPC) for the Crazyflie drone,
targeting fast and robust flight through a randomized gate course in simulation and on real
hardware.

The main controller implementation is located in:

```text
lsy_drone_racing/control/attitude_MPC_universal.py
```

## Demo

Simulation:

<video src="docs/media/simulation-flight.mp4" controls width="720"></video>

[Open simulation flight](docs/media/simulation-flight.mp4)

Hardware:

<video src="docs/media/hardware-flight.mp4" controls width="720"></video>

[Open hardware flight](docs/media/hardware-flight.mp4)

## Solution Overview

Our final controller uses the attitude-control interface and computes commands of the form
`[thrust, roll, pitch, yaw]`. The MPC formulation is built with CasADi and acados and uses a
simplified identified quadrotor model over a finite prediction horizon.

At a high level, the solution combines:

- A cubic-spline reference trajectory through hand-tuned waypoints around the gates.
- An acados-based nonlinear MPC that tracks the reference while smoothing control actions.
- Obstacle-aware costs and optional tunnel constraints around the reference trajectory.
- Online updates of gate positions once they become visible through the drone observations.
- A simple online mass/acceleration parameter estimate to improve robustness under randomized
  dynamics.

The active configuration for the main solution is `config/level2.toml`, which points to
`attitude_MPC_universal.py`.

## Repository Structure

```text
config/                         Race and controller configuration files
docs/                           Original framework documentation and project media
docs/media/                     Demo videos
lsy_drone_racing/control/       Controller interface and MPC implementations
lsy_drone_racing/envs/          Drone racing simulation environments
lsy_drone_racing/ros/           ROS utilities for hardware deployment
scripts/                        Simulation, deployment, and helper scripts
tests/                          Framework tests
```

## Setup

The project requires Python 3.10 or newer. For simulation, install this package in editable mode:

```bash
pip install --upgrade pip
pip install -e .
```

The MPC controller additionally requires a working acados installation with its Python interface
available in the active environment. Make sure `ACADOS_SOURCE_DIR` and the acados library path are
configured according to your local installation.

For hardware deployment, the original framework also depends on the Crazyflie radio stack, ROS 2,
motion capture tracking, and the estimator/model repositories used in the lab setup.

## Running Simulation

Run the main controller in the level 2 scenario:

```bash
python scripts/sim.py --config level2.toml --gui True
```

To run multiple episodes without the GUI:

```bash
python scripts/sim.py --config level2.toml --gui False --n_runs 10
```

The simulation script visualizes the nominal trajectory, updated trajectory segments, MPC prediction,
and tunnel constraints when the GUI is enabled.

## Hardware Deployment

The same controller can be deployed through the provided deployment script once the lab hardware
stack is running:

```bash
python scripts/deploy.py --controller attitude_MPC_universal.py --config level2.toml
```

Before flying on hardware, verify the drone ID, radio channel, Vicon tracking setup, estimator
configuration, and current gate/obstacle positions in `config/level2.toml`.

## Notes

This repository is based on the LSY Autonomous Drone Racing course framework. The focus of this
version is the MPC-based racing controller and the supporting configuration/scripts needed to run it
in simulation and on the Crazyflie platform.

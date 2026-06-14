# Panda Impedance Control

**Cartesian impedance control of the Franka Emika Panda robotic arm with kinesthetic teaching and genetic algorithm parameter optimisation — built on ROS2 Humble + libfranka.**

> Developed as part of MCT-352 Robotics, Mechatronics & Control Engineering Department, 2026.  
> Authors: Fida Hussain · Zain Ali Zahid · Syed Irtaza Abbas

---

## Table of Contents

- [Overview](#overview)
- [Key Results](#key-results)
- [Repository Structure](#repository-structure)
- [System Architecture](#system-architecture)
- [Dependencies](#dependencies)
- [Installation](#installation)
- [Usage](#usage)
  - [Hand-Guiding & Waypoint Recording](#1-hand-guiding--waypoint-recording)
  - [Trajectory Replay](#2-trajectory-replay)
  - [GA Parameter Optimisation](#3-ga-parameter-optimisation)
- [Configuration](#configuration)
- [Results](#results)
- [Known Limitations & Future Work](#known-limitations--future-work)
- [Citation](#citation)
- [License](#license)

---

## Overview

This project implements a **Cartesian space impedance controller** for the Franka Emika Panda (7-DOF) arm that allows compliant, force-aware interaction with the environment — the arm yields to external forces rather than rigidly tracking a path.

Three capabilities are integrated into a single platform:

| Module | Description |
|---|---|
| **Cartesian Impedance Controller** | Runs via libfranka at 1 kHz; computes joint torques from Cartesian pose error with gravity + Coriolis compensation |
| **Hand-Guiding & Trajectory Replay** | Operator physically moves the arm; waypoints are recorded and replayed automatically with SLERP/linear interpolation |
| **GA Parameter Tuner** | Genetic algorithm searches the 4D stiffness/damping space to minimise a composite tracking error objective |

The impedance controller is built on the libfranka Cartesian impedance example and extended with operator interaction, kinesthetic teaching, and automated optimisation. ROS2 / MoveIt 2 handle motion planning; the real-time torque control loop stays entirely within libfranka.

---

## Key Results

| Configuration | Max Error | RMS Error | Final Residual Error | Settle Time |
|---|---|---|---|---|
| Default (libfranka baseline) | 220.02 mm | 96.57 mm | 7.76 mm | > 5 s |
| Manual OAT Sweep | 183.53 mm | 76.76 mm | 4.44 mm | > 5 s |
| **GA Optimised** | 312.81 mm* | **71.92 mm** | **3.10 mm** | > 5 s |

*The higher peak error in Trial 3 is an intentional GA trade-off: the objective function prioritised steady-state convergence over transient excursion. The 60.1% reduction in final residual error and 25.5% reduction in RMS error represent the practically meaningful gains for compliant manipulation tasks.

**Optimised parameters:** `Kt = 231 N/m · Kr = 6.87 Nm/rad · Dt = 2.70 · Dr = 2.21`

---

## Repository Structure

```
panda-impedance-control/
│
├── src/
│   ├── franka_waypoint_recorder.cpp   # Hand-guiding, waypoint recording & trajectory replay
│   └── impedance_ga_tuner.cpp         # Cartesian impedance controller + GA optimisation
│
├── config/
│   └── ga_config.yaml                 # All GA hyperparameters and impedance bounds
│
├── scripts/
│   ├── plot_trial_results.py          # Per-trial position/error plots (reproduces report figures)
│   ├── plot_ga_convergence.py         # GA fitness convergence across generations
│   └── compare_trials.py             # Side-by-side metric comparison across all trials
│
├── results/
│   └── csv_logs/                      # Place your recorded trial CSV logs here
│       └── .gitkeep
│
├── report/
│   └── MCT352_Panda_Impedance_Control_Report.pdf   # Full project report
│
├── docs/
│   └── architecture.md               # Detailed system architecture notes
│
├── CMakeLists.txt
├── LICENSE
├── .gitignore
└── README.md
```

---

## System Architecture

```
┌─────────────────────────────────────────┐
│           Operator Interface Layer       │
│  (keyboard, waypoint mgmt, GA loop)     │  ← Non-real-time / ROS2
└────────────────┬────────────────────────┘
                 │ well-defined interfaces
┌────────────────▼────────────────────────┐
│              Control Layer               │
│  Cartesian Impedance Controller          │
│  Hand-Guiding Module (zero stiffness)   │  ← 1 kHz real-time (libfranka)
│  Forward Kinematics + Jacobian          │
└────────────────┬────────────────────────┘
                 │ joint torque commands / state
┌────────────────▼────────────────────────┐
│         Hardware Interface Layer         │
│  libfranka → Franka Control Interface   │  ← Panda arm (physical hardware)
└─────────────────────────────────────────┘
```

The real-time impedance control law runs **entirely within libfranka** at 1 kHz. ROS2 and MoveIt 2 are used only for motion planning and non-real-time operator interaction, ensuring the FCI deadline is never violated.

---

## Dependencies

| Dependency | Version | Notes |
|---|---|---|
| Ubuntu | 22.04 LTS | Real-time kernel patch recommended |
| ROS2 | Humble Hawksbill | [Installation guide](https://docs.ros.org/en/humble) |
| libfranka | ≥ 0.10.0 | Clone separately — see below |
| MoveIt 2 | Humble | `sudo apt install ros-humble-moveit` |
| multipanda_ros2 | humble branch | ROS2 bridge for Panda (no official ROS2 driver) |
| Eigen3 | ≥ 3.3 | `sudo apt install libeigen3-dev` |
| Python | ≥ 3.10 | For analysis scripts |
| Python libs | — | `numpy`, `pandas`, `matplotlib` |

> **Franka firmware:** This project was developed and tested on **firmware 4.2.2**. Firmware 4.2.0 has known compatibility issues with the compiler stack used here — update via [Franka World](https://franka.world) if needed.

---

## Installation

### 1. Install ROS2 Humble

Follow the [official ROS2 Humble installation guide](https://docs.ros.org/en/humble/Installation.html) for Ubuntu 22.04.

### 2. Clone and build libfranka separately

```bash
git clone --recursive https://github.com/frankaemika/libfranka.git
cd libfranka
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install
```

### 3. Set up multipanda_ros2 (ROS2 bridge)

```bash
# Inside your ROS2 workspace src/
git clone -b humble https://github.com/tenfoldpaper/multipanda_ros2.git
```

### 4. Clone this repository

```bash
cd ~/ros2_ws/src
git clone https://github.com/fida-121/panda-impedance-control.git
```

### 5. Install Python dependencies

```bash
pip3 install numpy pandas matplotlib
```

### 6. Build the workspace

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Usage

> Ensure the Panda arm is powered on, FCI is enabled in Desk, and the robot is in a safe starting configuration before running any of the following.

### 1. Hand-Guiding & Waypoint Recording

Renders the arm back-drivable with gravity + Coriolis compensation active. The operator physically moves the arm and saves poses as waypoints.

```bash
ros2 run panda_impedance_control franka_waypoint_recorder --ros-args -p robot_ip:=<ROBOT_IP>
```

**Keyboard interface during guiding:**

| Key | Action |
|---|---|
| `s` | Save current end-effector pose as a waypoint |
| `p` | Finish recording and prepare for replay |
| `↑` (Up arrow) | Open gripper |
| `↓` (Down arrow) | Close gripper / grasp object |
| `q` | Quit and return arm to safe configuration |

> **Do not press the physical flange button while in FCI mode** — it conflicts with the external control interface and will halt the arm. Use the keyboard interface above for all interactions.

### 2. Trajectory Replay

After pressing `p` to finish recording:

```bash
# Press [Enter] to start replay
# Press [Enter] again to replay the same trajectory
# Press [q] + [Enter] to exit
```

The recorded waypoints are replayed with **linear interpolation** in position and **SLERP** in orientation for smooth, jerk-minimised reference trajectories.

### 3. GA Parameter Optimisation

Runs the two-phase tuning pipeline: manual baseline → genetic algorithm search.

```bash
ros2 run panda_impedance_control impedance_ga_tuner --ros-args -p robot_ip:=<ROBOT_IP>
```

Results are logged to `results/csv_logs/ga_results_<timestamp>.csv` at every generation. The optimised parameter set `θ*` is printed to terminal on completion.

**To visualise convergence after a run:**

```bash
python3 scripts/plot_ga_convergence.py results/csv_logs/ga_results_<timestamp>.csv
```

---

## Configuration

All GA hyperparameters, parameter search bounds, safety thresholds, and fitness weights are consolidated in `config/ga_config.yaml` and in the `GAConfig` struct inside `impedance_ga_tuner.cpp`.

Key tunable values:

```yaml
# config/ga_config.yaml

ga:
  population_size: 12
  max_generations: 15
  crossover_rate: 0.85
  mutation_rate: 0.15
  blx_alpha: 0.3
  tournament_k: 3
  elite_count: 2

parameter_bounds:
  kt: [100.0, 250.0]   # Translational stiffness (N/m)
  kr: [5.0,  20.0]     # Rotational stiffness (Nm/rad)
  dt: [1.5,  2.7]      # Translational damping ratio coefficient
  dr: [1.5,  2.7]      # Rotational damping ratio coefficient

safety:
  min_damping_ratio: 0.65       # Rejects underdamped candidates (zeta = D/2)
  max_torque_norm: 50.0         # Nm — hard abort
  max_position_error_abort: 0.55  # m above initial displacement
  osc_zero_cross_limit: 20      # Max direction reversals before abort

fitness_weights:
  w_rms: 1.0        # RMS tracking error
  w_max: 0.5        # Peak error
  w_settle: 0.3     # Settling time
  w_osc: 0.2        # Oscillation penalty
  w_overshoot: 0.3  # Overshoot penalty
```

---

## Results

Full experimental data, trial plots, and the project report are included in this repository.

| File | Description |
|---|---|
| `report/MCT352_Panda_Impedance_Control_Report.pdf` | Full project report with derivations, figures, and code listings |
| `results/csv_logs/` | Place raw GA trial CSV logs here for use with the analysis scripts |
| `scripts/plot_trial_results.py` | Reproduces the 4-panel trial figures from the report |
| `scripts/plot_ga_convergence.py` | Plots GA fitness across generations |
| `scripts/compare_trials.py` | Bar chart comparison of all three trial configurations |

**Demo:** *(link to video demo — add here once uploaded)*

---

## Known Limitations & Future Work

- **Settle time (1 mm threshold):** Not achieved within the 5 s trial window across any configuration. This is a structural property of impedance control at these stiffness levels, not an implementation defect. A longer trial window or relaxed threshold would likely satisfy the spec with the GA-optimised parameters.
- **IK trajectory jerk:** Quintic polynomial interpolation between IK-computed waypoints reduced but did not eliminate inter-waypoint jerks. Continuous spline planning across all waypoints simultaneously is the recommended next step.
- **Planned extensions:**
  - Bayesian optimisation as a more sample-efficient alternative to GA
  - Online replanning under external contact disturbances
  - GUI for hand-guiding and GA hyperparameter control without recompilation

---

## Citation

If you use this work in your research, please cite:

```bibtex
@misc{hussain2026panda,
  author       = {Fida Hussain and Zain Ali Zahid and Syed Irtaza Abbas},
  title        = {Cartesian Impedance Control of the Franka Emika Panda with
                  Kinesthetic Teaching and Genetic Algorithm Optimisation},
  year         = {2026},
  howpublished = {\url{https://github.com/fida-121/panda-impedance-control}},
  note         = {MCT-352 Robotics Semester Project, Mechatronics \& Control
                  Engineering Department}
}
```

---

## License

This project is licensed under the **Apache License 2.0** — see [LICENSE](LICENSE) for details.

This project builds upon the [libfranka](https://github.com/frankaemika/libfranka) Cartesian impedance control example (Apache 2.0) and the [multipanda_ros2](https://github.com/tenfoldpaper/multipanda_ros2) bridge. Please respect the licenses of those dependencies.

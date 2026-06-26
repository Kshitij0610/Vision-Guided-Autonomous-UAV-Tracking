<div align="center">

# Vision-Guided Autonomous UAV Tracking

### ROS 2 · ArduPilot SITL · YOLOv8 · Gazebo Classic

[![ROS2](https://img.shields.io/badge/ROS%202-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Classic-FFB300?style=for-the-badge&logo=gazebo&logoColor=black)](https://classic.gazebosim.org/)
[![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-00FFFF?style=for-the-badge&logo=yolo&logoColor=black)](https://github.com/ultralytics/ultralytics)
[![Python](https://img.shields.io/badge/Python-3.10-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-0B4B7B?style=for-the-badge)](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html)

*A full-stack autonomous tracking system bridging deep learning perception with real-time UAV control.*

</div>

---

## Table of Contents

- [Overview](#overview)
- [Key Features](#key-features)
- [System Architecture](#system-architecture)
- [Core Engineering Challenges](#core-engineering-challenges)
- [Installation](#installation)
- [Usage](#usage)
- [Project Structure](#project-structure)

---

## Overview

This repository implements a **Vision-Guided Autonomous Tracking System** for Unmanned Aerial Vehicles. The system integrates a fine-tuned deep learning perception pipeline with a custom real-time control engine, enabling a UAV to autonomously detect, lock onto, and dynamically track moving targets inside a physics-accurate 3D simulation.

Built on **ROS 2 Humble** middleware, **ArduPilot SITL**, and **Gazebo Classic**, this project demonstrates end-to-end applied AI in robotics — from raw pixel-space inference to hardware-level MAVLink velocity commands.

---

## Key Features

| Feature | Implementation |
|---|---|
| **Deep Learning Perception** | Fine-tuned YOLOv8 for real-time human/target detection from a downward-facing UAV camera |
| **Metric State Estimation** | Projects 2D bounding box pixel errors into 3D body-frame offsets using camera intrinsics + altitude telemetry |
| **PID + EMA Control** | Custom controller with Exponential Moving Average (EMA) low-pass filter for jitter suppression and integral anti-windup |
| **Full-Stack Orchestration** | Single `tmux` script launches ArduPilot SITL, Gazebo Classic, MAVROS, and all ROS 2 nodes simultaneously |
| **Dynamic Target Evaluation** | Tracks targets executing Lissajous / Figure-8 trajectories at variable speeds with simulated occlusions |

---

## System Architecture

The architecture isolates the non-deterministic DL inference from the high-frequency control loop using asynchronous ROS 2 threading.

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                              ROS 2 Node Graph                                │
│                                                                              │
│   /cam/image_raw  ──►  [ Perception Node ]  ──►  /target/spatial_error      │
│                             YOLOv8 Inference                                 │
│                                                                              │
│   /mavros/altitude ──►  [ Control Engine  ]  ──►  /mavros/setpoint_velocity │
│   /mavros/imu      ──►    PID + EMA + Anti-Windup   (cmd_vel)               │
│                                                                              │
│   [ Gazebo Classic ] ◄─────────────────────►  [ ArduPilot SITL ]            │
│     Rigid Body Physics + Camera Render        Flight Dynamics + MAVLink      │
└──────────────────────────────────────────────────────────────────────────────┘
```

### Node Responsibilities

- **Perception Node** — Subscribes to `/cam/image_raw`, runs YOLOv8 inference, and publishes normalized spatial error vectors.
- **Control Engine** — Converts pixel errors to altitude-scaled metric errors, applies the PID+EMA algorithm, and streams velocity setpoints to ArduPilot over MAVLink.
- **Simulation Backend** — Gazebo handles rigid body physics and sensor rendering; ArduPilot SITL provides realistic inner-loop stabilization and attitude control.

---

## Core Engineering Challenges

### 1. Real-Time AI Integration

Bridging a **non-deterministic** deep learning model (YOLOv8 inference latency is variable) with a **deterministic** control loop (fixed-rate velocity commands) is the central systems challenge. This is resolved via decoupled asynchronous ROS 2 nodes — the control engine runs at its own fixed frequency, consuming the latest available detection without blocking on inference.

### 2. Scale-Aware Metric State Estimation

Raw pixel errors are meaningless to a velocity controller without scale. Altitude telemetry is fused with 2D detections to compute metric-space errors:

$$e_{metric} = e_{pixel} \cdot \frac{Z}{f}$$

where $Z$ is the altitude above ground level (AGL) and $f$ is the focal length in pixels derived from camera calibration. This ensures tracking gains remain physically consistent as the UAV changes altitude.

### 3. Derivative Jitter Suppression via EMA

Bounding box centroids from YOLO inference contain high-frequency noise that would destabilize the derivative term of a naive PID controller. The derivative input is filtered with an Exponential Moving Average:

$$\text{EMA}_{t} = \alpha \cdot x_t + (1 - \alpha) \cdot \text{EMA}_{t-1}$$

The smoothing factor $\alpha \in (0, 1)$ is tuned to suppress impulse noise while minimising phase lag, allowing the controller to respond to genuine target velocity changes without reacting to detection jitter.

---

## Installation

### Prerequisites

| Dependency | Required Version |
|---|---|
| Ubuntu | 22.04 LTS |
| ROS 2 | Humble |
| Gazebo | Classic |
| Python | 3.10+ |
| ArduPilot SITL | Latest stable |
| MAVROS | ROS 2 compatible build |

### Setup

```bash
# 1. Clone into your colcon workspace
cd ~/ros2_ws/src
git clone <your-repo-url> target_tracking_sim

# 2. Install Python dependencies
pip install ultralytics opencv-python pymavlink

# 3. Build the package
cd ~/ros2_ws
colcon build --packages-select target_tracking_sim

# 4. Source the workspace
source install/setup.bash
```

---

## Usage

### Launch the Full Stack

```bash
# Initialises SITL, Gazebo, MAVROS, and the YOLO tracker in a single tmux session
./src/target_tracking_sim/scripts/launch_stack.sh
```

### Arm and Take Off

Once the ArduPilot SITL console is ready:

```
mode guided
arm throttle
takeoff 5
```

### Runtime Controls

| Input | Action |
|---|---|
| `p` | Activate target Figure-8 trajectory |
| `Kp` trackbar | Tune proportional gain — controls tracking speed |
| `Ki` trackbar | Tune integral gain — corrects steady-state offset |
| `Kd` trackbar | Tune derivative gain — adjusts damping behaviour |

All gains can be tuned live via the OpenCV GUI trackbars. The camera feed window displays real-time YOLO detections alongside tracking error metrics.

---

## Project Structure

```
target_tracking_sim/
│
├── scripts/
│   └── launch_stack.sh              # tmux orchestration for full stack
│
├── target_tracking_sim/
│   ├── perception_node.py           # YOLOv8 inference + error publisher
│   └── control_engine.py            # PID + EMA velocity controller
│
├── config/
│   └── camera_intrinsics.yaml       # Camera calibration parameters
│
├── worlds/
│   └── tracking_world.world         # Gazebo simulation environment
│
├── models/
│   └── yolov8_custom.pt             # Fine-tuned detection weights
│
├── package.xml
└── setup.py
```

---

<div align="center">

*Built for applied research in autonomous aerial robotics and real-world AI deployment.*

</div>
# ENPH 353 Competition Workspace

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=flat-square&logo=ros)](https://docs.ros.org/) [![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6600?style=flat-square&logo=gazebo)](https://gazebosim.org/home) [![PyTorch](https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white)](https://pytorch.org/) [![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)](https://opencv.org/)  [![CasADi](https://img.shields.io/badge/CasADi-F5F5F5?style=flat-square&logo=data%3Aimage%2Fpng%3Bbase64%2CiVBORw0KGgoAAAANSUhEUgAAABAAAAAOBAMAAADUAYG5AAAAMFBMVEWdAACeAAAAAAChAAChAAAAAABvAAA5AABtAAD%2FAAAAAAACAAAAAAACAAAAAAAAAADQavrOAAAAEHRSTlNlIdSj46hIEj0BAVJuLY73WG4BLQAAAIlJREFUeNoBfgCB%2FwGqAGr2lppwAAIAAL8AAAMAAAGqAv%2F%2FIOMN8AIAHgMEEP3xAAQC4DTw0AD%2FEAIOADL8AAAA8wIQAPRQAAAA%2FwIgNG3AAAAA%2BQPzR%2F0o4AAAKwMQEwDy9wABPQTSS8XmCDJTHwCqsv%2FDAv9dqgNV%2FOr04R0fAAGqAAD3%2BRAAAB5RK32R%2BV3nAAAAAElFTkSuQmCC)](https://web.casadi.org/)

ROS 2 workspace for the 2026 competition drone. Vehicle packages live in `src/`;
the competition world, NPCs, and score tracker are provided by the Git submodule
in `vendor/2026_competition/`.

## Highlights

- Autonomous waypoint flight with fly-through turns and stops to read clueboards.
- 6-DOF flight control with independent force and torque commands.
- Delayed-horizon error-state Kalman filter (ESKF) that fuses IMU, LiDAR, barometer, and optical-flow measurements, with an output predictor that propagates the estimate to the current time for flight control.
- Downward-camera optical flow using pyramidal Lucas–Kanade tracking and RANSAC for outlier detection.
- Clueboard detection and perspective rectification using SIFT crest matching and Sobel edge gradients.
- PyTorch CRNN trained on over 100,000 unique synthetic clueboard images for clue text recognition, deployed with ONNX Runtime

## Repo Layout

```
.
├── src/
│   ├── vehicle_bringup/        # Launch files, routes, and ROS–Gazebo bridge config files
│   ├── vehicle_control/        # Trajectory planning, attitude references, and flight control
│   ├── vehicle_description/    # Drone meshes, URDF/Xacro, and simulated sensors
│   ├── vehicle_gazebo/         # Gazebo plugin for applying force and torque
│   ├── vehicle_interfaces/     # Custom ROS 2 messages and services
│   ├── vehicle_localization/   # Error-state Kalman filter and CasADi code generation
│   ├── vehicle_mission/        # Mission sequencing, board stops, and score submission
│   ├── vehicle_perception/     # Downward-camera optical flow
│   └── vehicle_vision/         # Clueboard detection, rectification, and CRNN inference
├── train/
│   └── text_crnn/              # Synthetic clueboard generation and OCR training notebook
├── scripts/                    # ESKF evaluation, PID logging, and compilation database tooling
├── docs/
├── vendor/
│   └── 2026_competition/       # Course world, NPCs, and score tracker (Git submodule)
├── build.sh
├── run.sh
├── pyproject.toml
└── uv.lock
```

## Prerequisites

- Ubuntu 24.04 with a graphical desktop for Gazebo and the score tracker.
- ROS 2 Jazzy installed at `/opt/ros/jazzy`.
- Gazebo Harmonic, with the ROS and Gazebo apt repositories configured.
- System Python 3.12 and `uv` for the ROS 2 nodes' Python dependencies.

Run the following commands in Bash. The setup assumes ROS 2 and Gazebo are
already installed.

## Clone the workspace

```bash
git clone --recurse-submodules https://github.com/lew1101/enph353-competition-2026.git ~/2026_competition_ws
cd ~/2026_competition_ws
```

For an existing clone, initialize the competition assets with:

```bash
git submodule update --init --recursive
```

## Python environment

This workspace uses `uv` to managePython dependences for ROS 2 nodes, including CasADi, NumPy, SciPy, and Matplotlib.

Create a virtual environment using the system Python and enable access to
system packages so nodes can use the apt-installed ROS 2, Gazebo, and Qt bindings:

```bash
source /opt/ros/jazzy/setup.bash
uv venv --python /usr/bin/python3.12 --system-wide-packages

source .venv/bin/activate
uv sync --locked --active
```

If `.venv` already exists, check that `.venv/pyvenv.cfg` contains
`include-system-site-packages = true`; otherwise recreate it with the command above.

## Install ROS dependencies

From the workspace root, with ROS 2 Jazzy sourced and the competition submodule
initialized, run:

```bash
rosdep install --from-paths src vendor --ignore-src --rosdistro jazzy \
  --skip-keys 'geometry_msg gz-cmake3' -y
```

Including `vendor` lets rosdep find `world_pkg` and `score_tracker_pkg` in the
competition submodule. The submodule's `custom_plugins` manifest uses two keys
that rosdep cannot resolve on Ubuntu. The workspace already declares
`geometry_msgs`, and Gazebo Harmonic supplies `gz-cmake3`.

## Build

```bash
./build.sh
```

The script sources ROS 2 Jazzy, builds both `src/` and `vendor/` with
`colcon build --symlink-install`, and generates a root `compile_commands.json`
for C++ editor support. It runs colcon with the active Python interpreter so
Python node entry points use the virtual environment. Rebuild after switching
to this environment if you previously built with system Python. The compilation
database step requires `jq`.

## Run the simulation

Set `team` and `password` in `src/vehicle_bringup/config/mission.yaml` before
starting a competition flight. Each may contain up to eight characters with no spaces.
The `clue_ids` list follows the board stops in `competition_route.yaml`.

```bash
./run.sh
```

`./run.sh` sources the built workspace and launches both parts of the stack
through `vehicle_bringup drone_sim.launch.py`. To start them separately, run
these commands from the workspace root in two terminals:

```bash
# Terminal 1
./run.sh simulation

# Terminal 2, when ready to fly
./run.sh flight
```

The simulation launch starts Gazebo, the drone, NPCs, score tracker, and ROS–Gazebo
bridges. The flight launch starts optical flow, localization, the controller,
mission logic, and board vision. The controller waits for fresh, stable odometry
and a wrench subscriber. The mission node starts the trial once the controller is
ready and the score tracker is listening. Stop each launch with **Ctrl+C**.

For a split manual flight evaluation, pass `flight_mode:=manual` to both commands.

The default sensor renderer is Ogre2. To try Ogre when troubleshooting rendering:

```bash
./run.sh render_engine:=ogre
```

Ogre2 is the tested renderer for the single-beam LiDAR.

In another terminal, source the environment before using ROS commands:

```bash
cd ~/2026_competition_ws

source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash

ros2 topic list
ros2 topic hz /imu/data
```

The drone bridges include `/imu/data`, `/lidar/altitude`,
`/optical_flow/image_raw`, and `/vehicle/wrench_cmd`.

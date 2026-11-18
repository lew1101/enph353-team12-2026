# ESKF ROS node

Build the workspace, then run alongside the simulation and sensor bridges:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch vehicle_localization eskf.launch.py use_sim_time:=true
```

Simulation time is enabled by default. For hardware or synthetic messages without
a `/clock` publisher, pass `use_sim_time:=false`. To use a different
configuration, pass `params_file:=/absolute/path/to/eskf.yaml`. The executable can
also run directly with
`ros2 run vehicle_localization eskf_node --ros-args --params-file /path/to/eskf.yaml`.

| Topic (remappable) | Type | Contract |
| --- | --- | --- |
| `imu/data` | `sensor_msgs/msg/Imu` | Angular velocity in rad/s and specific force in m/s², including gravity at rest, in `imu_link`. |
| `lidar/altitude` | `sensor_msgs/msg/LaserScan` | One finite, zero-angle range within the advertised limits, in `altitude_lidar_link`. |
| `optical_flow/normalized` | `vehicle_interfaces/msg/OpticalFlow` | Optional normalized image-center flow in 1/s, with a row-major symmetric positive-definite 2×2 covariance in (1/s)². The header uses the midpoint of the image timestamps and the camera optical frame (`optical_flow_camera_optical_frame` by default). The message includes the image interval in seconds (`dt`) and the count of valid tracks before RANSAC (`num_features_tracked`). Includes rotational flow for the model to account for. |
| `odometry/filtered` | `nav_msgs/msg/Odometry` | Published on each valid IMU sample, stamped with sensor time. Pose in `odom`, twist in `base_link`, covariance arrays are left at zero. |

Inputs use sensor-data QoS (best effort); odometry uses reliable QoS. No ground
truth is consumed and no TF is broadcast. Run the frontend with
`ros2 run vehicle_perception optical_flow_node` alongside the camera bridge.
It reads `optical_flow/image_raw` and waits for `/optical_flow/camera_info` at startup. IMU and LiDAR
alone do not constrain horizontal position,
velocity, or yaw drift.

## Initialization and frames

The first finite IMU sample initializes the filter. Its orientation is used only
at startup if marked available and its quaternion is valid; otherwise
`initial_orientation_wxyz` is used. Disable `initialize_orientation_from_imu` if
orientation is unavailable or not expressed relative to the desired odom axes.
Subsequent IMU orientation messages are not fused.

The first valid downward LiDAR return initializes base altitude above
`initial_ground_height`, including mounting offset, attitude uncertainty, and
range variance. Until then, odometry uses `initial_position` and altitude is
provisional. Set `initialize_height_from_lidar: false` to keep a known initial
altitude; normal gated LiDAR corrections then start immediately. Flow fusion
waits for height initialization. Resetting the filter repeats initialization.

Defaults match `drone.urdf.xacro`: body +X forward, +Y left, +Z up; IMU axes aligned
with body; LiDAR beam along body -Z; camera rotation supplied row-major as R_BC
(camera to body). Frame IDs are checked, not transformed using TF. Change frame
parameters and mounts together for other robots. The IMU is treated as located
at the body origin; rotational acceleration effects from its small mounting
offset are not compensated. Ground is modeled as a local horizontal plane;
LiDAR is ignored if the beam points upward or is nearly horizontal.

## Timing and tuning

Prediction uses header timestamps and holds the previous IMU sample over each
interval. Corrections ahead of the current state are queued, then applied at
their timestamps by splitting the next IMU interval. Slightly late corrections
(up to `max_measurement_delay`, default 20 ms) are approximated at the current
state. Older corrections, duplicate/reordered samples, excessive future stamps,
wrong frames, invalid values, and out-of-range returns are discarded. There is
no state-history replay. The correction queue is bounded to 128 entries.
For optical flow, the delay includes half the image interval plus any lag after
the second image relative to the current IMU state. At 30 Hz, half the interval
is about 17 ms. If flow arrives too late, check processing and transport latency
when tuning `max_measurement_delay`.

An IMU gap greater than `max_imu_dt` (default 100 ms), a backward IMU jump greater
than one second, or a failed prediction causes reinitialization. Small backward
IMU jumps are treated as reordered packets. The node's clock setting alone does
not change integration: sensor timestamps determine filter time.

`vehicle_bringup/config/eskf.yaml` includes mounts, noise, gates, gravity, and initialization.
All estimator parameters are required; there are no C++ fallback values. Missing
parameters fail at startup with the parameter name. The YAML also includes
`initial_velocity`, `initial_gyro_bias`,
`initial_accel_bias` (three-element vectors), and initial covariance diagonal
variances: `initial_position_variance`, `initial_velocity_variance`,
`initial_attitude_variance`, `initial_gyro_bias_variance`,
`initial_accel_bias_variance`, and `initial_ground_height_variance`.
Parameters are read at startup; restart after tuning.

IMU noise parameters are continuous-time densities: sampled gyro/accel variances
are density² / dt; bias and ground-height random-walk increments are density² ×
dt. Defaults reproduce Gazebo's white-noise standard deviations at 200 Hz.
`lidar_variance` is in m². Flow covariance comes from each measurement.
NIS gates default to 9.0
for LiDAR and 9.21 for two-axis flow. Outliers that fail a gate leave the filter
unchanged.

## Verification

```bash
colcon test --packages-select vehicle_localization
colcon test-result --verbose
```

The integration tests run the actual executable with isolated ROS topic
namespaces and synthetic IMU, LiDAR, and normalized flow. They check altitude
initialization, quaternion/frame conventions, body-frame velocity,
flow fusion, queued corrections, invalid/stale inputs, gating, and time resets.

Height initialization is implemented in the generated CasADi model and exposed
through `ESKF::initializeHeight(range, variance, lidar_offset)`. It preserves
process noise and updates state/covariance together only on success. To check the
compiled generated state and Jacobians against box-plus/box-minus finite differences:

```bash
cd src/vehicle_localization
PYTHONPATH=. uv run --locked python test/check_height_jacobians.py
```

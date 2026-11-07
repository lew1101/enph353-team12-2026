# Drone description

`vehicle_description` owns the physical drone, sensor definitions and display launch.
`vehicle_bringup` owns the small integration wrapper and five extra sensor bridges.
The competition's `my_robot_bringup` owns competition startup, robot spawning,
its original bridges, the GUI, clue generation, NPCs and score tracker.

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src vendor
source install/setup.bash
ros2 launch vehicle_bringup drone_sim.launch.py
# ./run.sh starts the same wrapper and forwards launch arguments.
```

The wrapper includes the original competition launch. It contains no sign
coordinates, clue generation, NPC startup, score-tracker startup, GUI copy, or
copy of the competition bridge configuration. Integration resides in a separate
package to avoid a dependency cycle: my_robot_bringup already depends on
vehicle_description, so the description package cannot also depend on my_robot_bringup.

The only authored change in the competition repository is in
`my_robot_bringup/launch/my_robot.launch.py`:

- Optional `urdf_file` selects a Xacro (default is the original my_robot.urdf.xacro).
- Optional `gz_extra_args` appends Gazebo arguments (default is empty).
- robot_description is explicitly a string so custom XML cannot be misread as YAML.

The drone wrapper supplies drone.urdf.xacro, its mesh resource path, and the
Ogre2 server-renderer option. It reuses the original GUI and front-camera bridge.
The upstream launch still generates clue boards and clues.csv inside world_pkg,
exactly as before; those generated assets may change when the original generator
runs. The wrapper does not redirect, copy or override that competition behavior.

## Renderer selection

```bash
ros2 launch vehicle_bringup drone_sim.launch.py render_engine:=ogre2  # default
ros2 launch vehicle_bringup drone_sim.launch.py render_engine:=ogre   # comparison
```

Ogre2 is selected at runtime with `--render-engine-server ogre2`; world_pkg is
unchanged. Both engines produced camera images and IMU messages in prior tests,
but Ogre's single-horizontal-sample LiDAR returned a constant 0.05 m during a
drop. Ogre2 produced changing ground ranges and is the working default.
The graphics engine can change camera appearance and performance; it does not
select the physics engine. Use a consistent renderer for vision data, training
and evaluation, and confirm the runtime renderer choice for competition.
The IMU system is loaded from the drone's Gazebo Xacro, with one instance in this
one-drone scene. No additional world IMU system is needed.

## Model and geometry

Only two primary Xacro files are used: `urdf/drone.urdf.xacro` for geometry,
links, inertia and mounting transforms, and `urdf/drone.gazebo.xacro` for Gazebo
sensors, wind enablement and the native IMU system. There are no controllers,
state estimators, stereo cameras, or moving rotor joints.

The Onshape STL declares metres. Unscaled bounds are
(-0.132781744, -0.132547125, -0.022500001) to
(0.132781744, 0.132547125, 0.029500000) m. Uniform scale 0.75 gives:

| Axis | Minimum (m) | Maximum (m) |
|---|---:|---:|
| X | -0.099586308 | 0.099586308 |
| Y | -0.099410344 | 0.099410344 |
| Z | -0.016875001 | 0.022125000 |

Visual size is 19.917 x 19.882 x 3.900 cm, with zero visual translation.
The collision box is 0.20 x 0.20 x 0.05 m, with origin
(0, 0, 0.00812499933) m: its bottom equals the mesh's measured lowest Z.
Extra collision height extends above the mesh, with no added gap below it.
The STL file is unchanged (SHA256
`b978e2b5686a8aa6508c15ad8a2748242bf6f50b76c5232555dceebb87488272`).

Default total mass is 1.5 kg: body 1.44 kg plus six sensor/frame links at
0.01 kg each. Optical frames account for part of the camera assembly masses.
Body inertia is Ixx=Iyy=0.0051, Izz=0.0096 kg m². Each sensor/frame uses a
1 cm cube with diagonal inertia 1.666666667e-7 kg m². All joints are fixed;
Gazebo reduces them to one dynamic rigid body with six global degrees of freedom.
Combined centre of mass is (0.001094484, 0, 0.007491666) m. Combined inertia:
Ixx=0.00512452333, Iyy=0.00536174241, Izz=0.00983821907,
Ixz=-0.000002135267, Ixy=Iyz=0 kg m².

## Sensor frames and topics

Translations are metres, RPY radians. +X is forward, +Y left, +Z up.
The root is base_link. Every joint is fixed and every link has mass/inertia.

| Child | Parent | XYZ | RPY |
|---|---|---|---|
| optical_flow_camera_link | base_link | 0 0 -0.019875001 | 0 pi/2 0 |
| optical_flow_camera_optical_frame | optical_flow_camera_link | 0 0 0 | -pi/2 0 -pi/2 |
| front_camera_link | base_link | 0.104586308 0 0.002625 | 0 0 0 |
| front_camera_optical_frame | front_camera_link | 0 0 0 | -pi/2 0 -pi/2 |
| imu_link | base_link | 0 0 0.008124999 | 0 0 0 |
| altitude_lidar_link | base_link | -0.045 0 -0.019875001 | 0 pi/2 0 |

Camera optical +Z is the viewing axis, +X right, +Y down. The front camera
looks along body +X; the flow camera and zero-angle LiDAR beam look along body
-Z. Downward origins are 3 mm below the mesh. Sensor frames have no separate
visible housings or collisions; readings are unusable at ground contact.

ROS and Gazebo topic names are identical and explicitly configured:

| Topic | ROS type | Nominal rate | Frame |
|---|---|---|---|
| /camera/image_raw | sensor_msgs/msg/Image | 15 Hz | front_camera_optical_frame |
| /camera/camera_info | sensor_msgs/msg/CameraInfo | 15 Hz | front_camera_optical_frame |
| /optical_flow/image_raw | sensor_msgs/msg/Image | 30 Hz | optical_flow_camera_optical_frame |
| /optical_flow/camera_info | sensor_msgs/msg/CameraInfo | 30 Hz | optical_flow_camera_optical_frame |
| /imu/data | sensor_msgs/msg/Imu | 200 Hz | imu_link |
| /lidar/altitude | sensor_msgs/msg/LaserScan | 30 Hz | altitude_lidar_link |

Both cameras produce RGB8 raw images with Gaussian mean 0, stddev 0.007.
Front: 720x480, 60° HFOV. Downward: 640x480, 90° HFOV. Both retain the original
competition clipping of 0.1 to 100 m. IMU white-noise standard deviations are
0.0002 rad/s and 0.017 m/s² per axis. LiDAR has one beam, 0.05–30 m range and
0.01 m resolution, reporting slant range when tilted. Gazebo may expose an
additional native one-point /lidar/altitude/points output; it is not bridged.

The original competition bridge supplies clock, NPC traffic and /camera/image_raw.
The extra bridge in vehicle_bringup adds only the five missing sensor topics.
The original bridge also retains its legacy cmd_vel, joint-state and TF mappings;
the drone has no drive, joint-state or pose-publisher plugins feeding those mappings.
Robot mounting TF comes from the one original robot_state_publisher; no localization
or ground-truth pose publisher is added.

## Validation commands

```bash
xacro src/vehicle_description/urdf/drone.urdf.xacro > /tmp/drone.urdf
check_urdf /tmp/drone.urdf
gz sdf -p /tmp/drone.urdf > /tmp/drone.sdf
python3 src/vehicle_description/test/validate_drone.py /tmp/drone.urdf /tmp/drone.sdf
```

With the new launch running, in another sourced terminal:

```bash
ros2 topic hz /camera/image_raw
ros2 topic hz /optical_flow/image_raw
ros2 topic echo /camera/camera_info --once --qos-reliability best_effort
ros2 topic echo /optical_flow/camera_info --once --qos-reliability best_effort
ros2 topic echo /imu/data --once --qos-reliability best_effort
ros2 topic echo /lidar/altitude --once --qos-reliability best_effort
ros2 run rqt_image_view rqt_image_view
gz topic -e -t /world/fast_world/stats
```

For a development drop test, subscribe first, then briefly lift the body:

```bash
gz service -s /world/fast_world/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "my_robot", position: {x: -5.5, y: -2.5, z: 3}, orientation: {w: 1}'
```

The drone falls immediately without a thrust controller. This test-only service
and ground-truth pose observations must not become autonomous sensing inputs.
Notify Miti of additional simulation sensor topics before competition use. Future
linear flight actuation must use forces. Repetitive textures, camera noise and
near-ground clipping can make optical flow unreliable. RTF must be rechecked on
competition hardware with the final processing workload.


## Latest wrapper validation

The original-launch wrapper passed all six sensor-topic checks, with exactly one
publisher per sensor. The competition bridge owns /camera/image_raw; the separate
extra bridge owns only the other five topics. All eight signs, NPC controllers,
original GUI configuration and score tracker were confirmed. LiDAR ranged up to
2.977 m during a drop, and measured steady-state RTF stayed above 0.992.
All ten packages built successfully. See `test/results/VALIDATION.md` for counts,
evidence and limitations. Scoring submissions themselves were not tested.

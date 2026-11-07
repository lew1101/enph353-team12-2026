# Drone description

`urdf/drone.urdf.xacro` contains the physical assembly and mounting transforms;
`urdf/drone.gazebo.xacro` contains only Gazebo configuration and four sensors.
There are exactly two cameras, no actuated joints, and no control or estimation nodes.
The original wheeled model remains only in the existing, uninstalled `backup/` folder.

## Geometry and inertial model

The 1,476-triangle Onshape STL explicitly declares metres in its binary header.
Its XYZ bounds are (-0.132781744, -0.132547125, -0.022500001) to
(0.132781744, 0.132547125, 0.029500000) m. Its extents are
0.265563488 x 0.265094250 x 0.052000001 m. Z is the vertical rotor axis;
the symmetric assembly has no uniquely marked forward direction. We assign +X
forward, +Y left, +Z up. Mesh scale is `1 1 1`, with visual translation
`0 0 -0.0035` to centre its height. The STL is unchanged (SHA256
`b978e2b5686a8aa6508c15ad8a2748242bf6f50b76c5232555dceebb87488272`).

The collision box is 0.27 x 0.27 x 0.08 m, centred at (0, 0, -0.01) m.
It encloses the mesh and underside mounts. Only the mesh is rendered; sensor
frames have no extra visible housing to obstruct their rays. The downward
sensor origins are below the lowest mesh vertex (-0.026 m after centring).
The forward camera origin is beyond the mesh's forward extent.

Default total mass is 1.5 kg: base_link 1.44 kg and six sensor/frame links
0.01 kg each. Optical frames account for part of each camera assembly's mass,
not additional unbudgeted mass. Every link has positive-definite box inertia.
The body uses the rectangular-box formula and collision dimensions:
Ixx = Iyy = 0.009516, Izz = 0.017496 kg m²; products of inertia are zero.
Each 10 g sensor/frame uses a 1 cm cube, with all diagonal inertias
1.666666667e-7 kg m². The IMU is within 2 mm of the combined centre of mass.

Gazebo reduces all fixed joints to one free rigid body (six global degrees of
freedom), retaining sensor poses and aggregating inertia. Converted SDF results:

- Total mass: 1.5 kg.
- Centre of mass in base_link: (0.0016, 0, -0.010566667) m.
- Inertia about that centre: Ixx=0.00955526833, Iyy=0.01003742833,
  Izz=0.01797916, Ixz=-0.00005236, Ixy=Iyz=0 kg m².

`total_mass` is an optional Xacro argument; keep it in [0.5, 20] kg. The base
receives total_mass minus 0.06 kg. Geometry properties are in the URDF file;
changing them requires repeating collision, clearance, and inertia validation.

## Frames

All translations below are metres; all RPY values are radians, relative to the
listed parent. Every joint is fixed. There is exactly one root, `base_link`.

| Child | Parent | XYZ | RPY |
|---|---|---|---|
| optical_flow_camera_link | base_link | 0 0 -0.045 | 0 pi/2 0 |
| optical_flow_camera_optical_frame | optical_flow_camera_link | 0 0 0 | -pi/2 0 -pi/2 |
| front_camera_link | base_link | 0.15 0 0 | 0 0 0 |
| front_camera_optical_frame | front_camera_link | 0 0 0 | -pi/2 0 -pi/2 |
| imu_link | base_link | 0 0 -0.01 | 0 0 0 |
| altitude_lidar_link | base_link | -0.06 0 -0.045 | 0 pi/2 0 |

Gazebo cameras and the zero-angle LiDAR beam use local +X. Optical-frame +Z
is the corresponding viewing axis, +X right and +Y down. Thus the front
camera looks along body +X, and the flow camera and LiDAR along body -Z.
There are no duplicate mounting offsets in the Gazebo file.

## Sensors and integration

| ROS and Gazebo topic (identical) | ROS type | Rate | Frame |
|---|---|---|---|
| /camera/image_raw | sensor_msgs/msg/Image | 15 Hz | front_camera_optical_frame |
| /camera/camera_info | sensor_msgs/msg/CameraInfo | 15 Hz | front_camera_optical_frame |
| /optical_flow/image_raw | sensor_msgs/msg/Image | 30 Hz | optical_flow_camera_optical_frame |
| /optical_flow/camera_info | sensor_msgs/msg/CameraInfo | 30 Hz | optical_flow_camera_optical_frame |
| /imu/data | sensor_msgs/msg/Imu | 200 Hz | imu_link |
| /lidar/altitude | sensor_msgs/msg/LaserScan | 30 Hz | altitude_lidar_link |

Both cameras output RGB8 raw images with Gaussian mean 0, stddev 0.007.
Front: 720x480, 60° horizontal FOV. Downward: 640x480, 90° horizontal FOV.
Both use the **original competition** clip values of 0.1 and 100 m from
`backup/urdf/mobile_base_gazebo.xacro` (also the original tracked wheeled
model). The incomplete drone file previously contained inconsistent 0.5 and
0.05 near clips; those are not the competition baseline.

IMU white-noise standard deviations are 0.0002 rad/s and 0.017 m/s² per axis.
LiDAR has one horizontal and one vertical sample at zero angle, range
0.05–30 m, resolution 0.01 m. It reports slant range, not vertical altitude
when tilted. Gazebo may additionally advertise a one-point `/lidar/altitude/points`
transport output for its built-in GPU LiDAR; this is not bridged or used.

The existing `my_robot_bringup` bridge retains clock and NPC traffic, replaces
obsolete robot cmd_vel/joint-state/odom-TF mappings with these six sensor mappings,
and does not bridge drone ground-truth pose. TF mounting transforms come from
robot_state_publisher. No world-to-base localization transform is provided.

The competition launch now loads drone.urdf.xacro, sets use_sim_time, treats
robot_description as a string, and adds the installed package share parent to
GZ_SIM_RESOURCE_PATH. Meshes are installed with the description. The existing
spawn location/name remain (-5.5, -2.5, 0.1), yaw 1.57, `my_robot`.
The display launch is updated to ROS 2 XML syntax and uses the same Xacro.

The existing world retains Physics and WindEffects (scaling factor 1), adds
one Imu system, and changes the existing Sensors render engine to Ogre2 for
Harmonic GPU LiDAR. No duplicate systems, dynamics plugins, or pose publishers
are added. See https://gazebosim.org/docs/harmonic/sensors/ for the native
Harmonic sensor-system configuration.

## Reproduce validation

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
xacro src/vehicle_stack/src/my_robot_pkg/urdf/drone.urdf.xacro > /tmp/drone.urdf
check_urdf /tmp/drone.urdf
gz sdf -p /tmp/drone.urdf > /tmp/drone.sdf
gz sdf -k /tmp/drone.sdf
python3 src/vehicle_stack/src/my_robot_pkg/test/validate_drone.py /tmp/drone.urdf /tmp/drone.sdf
ros2 launch my_robot_bringup my_robot.launch.py
```

In another sourced terminal:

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

For a development-only drop check, subscribe first, then reposition the drone:

```bash
gz service -s /world/fast_world/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "my_robot", position: {x: -5.5, y: -2.5, z: 3}, orientation: {w: 1}'
```

The drone has no thrust controller and falls immediately. At rest, the downward
camera is inside its near clip distance and the LiDAR may return infinity because
the ground is closer than 0.05 m. Neither indicates failed publication. Resetting
pose is a development test, not an autonomous sensing or control method.

## Competition considerations

Notify Miti of `/optical_flow/image_raw`, `/optical_flow/camera_info`,
`/camera/camera_info`, `/imu/data`, and `/lidar/altitude` before using these extra
simulation-originating topics in competition. The supplied rules permit custom
robot sensing, prohibit absolute-coordinate sensing, and request notification
of additional modalities. No notification has been sent by this implementation.

Repetitive floor textures and the mandatory noise can make optical flow unreliable.
The camera provides input for future processing; no velocity estimate is produced.
Future linear flight actuation must use forces under the supplied rules. There is
currently no hovering behavior, and ground contact after takeoff carries a penalty.
RTF must be rechecked with future perception/control workloads on competition hardware.

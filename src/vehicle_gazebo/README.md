# Vehicle Gazebo actuator adapter

`VehicleWrenchAdapter` is a model-level Gazebo Harmonic system plugin. It holds
one command and applies that wrench at the selected link's current centre of
mass on every physics step. It supplies actuation only: Gazebo still computes
all dynamics, gravity, wind and contacts. There is no flight-control algorithm.

## Command contract

- ROS topic: **`/vehicle/wrench_cmd`**.
- ROS type: **`geometry_msgs/msg/Wrench`**.
- Gazebo topic/type: `/vehicle/wrench_cmd`, `gz.msgs.Wrench`.
- Force units: newtons; torque units: newton-metres.
- **Both vectors use the selected link's body axes** (`base_link` on the drone).
  +X is forward, +Y left, +Z up; torque X/Y/Z commands roll/pitch/yaw torque.
  Wrench has no frame_id; the topic contract defines the frame. Both vectors are
  rotated into world coordinates every physics step using the current link pose,
  so a held command follows the body as it turns or tilts.
- Torque is about the link's centre of mass. The application point is read from
  the Gazebo inertial component after fixed-joint reduction, not hard-coded.
  The COM offset stays in link coordinates when passed to Gazebo.
- Each complete message replaces the previous force AND torque. Unspecified
  fields in a ROS CLI message default to zero; no axis is implicitly retained.
- Initially zero. A single command is held even after its publisher disconnects.
  A zero wrench removes actuation; it does not cancel existing momentum.
- World reset/time rewind clears the held command. Teleporting a model is not a
  world reset and does not clear the command.
- Nonfinite force/torque commands are rejected; the last valid command remains.
- Commands received while paused take effect when simulation resumes.
- No persistent/clear native wrench topics are used. Updates never accumulate.

## Run and command

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src vendor
source install/setup.bash
ros2 launch vehicle_bringup drone_sim.launch.py
```

In another sourced terminal, apply thrust along body +Z once:

```bash
ros2 topic pub --once /vehicle/wrench_cmd geometry_msgs/msg/Wrench \
  '{force: {x: 0.0, y: 0.0, z: 18.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}'
```

The force continues each physics step. Replace it, for example, with a smaller
body-Z force by sending a new message. For the 1.5 kg body, 14.7 N approximately
balances gravity alone when level; it is not a feedback hover controller.

Stop the commanded force and torque:

```bash
ros2 topic pub --once /vehicle/wrench_cmd geometry_msgs/msg/Wrench '{}'
```

To request a pure yaw torque, for example:

```bash
ros2 topic pub --once /vehicle/wrench_cmd geometry_msgs/msg/Wrench \
  '{torque: {z: 0.002}}'
```

That example also replaces the force with zero. Gravity and wind still act.

## Configuration and ownership

The model plugin block lives in vehicle_description/urdf/drone.gazebo.xacro:

```xml
<plugin filename="libVehicleWrenchAdapter.so" name="vehicle_gazebo::WrenchAdapter">
  <link_name>base_link</link_name>
  <topic>/vehicle/wrench_cmd</topic>
  <command_timeout>0</command_timeout>
</plugin>
```

`command_timeout` is measured in simulation seconds since the latest valid
command was first consumed by a physics update. Zero (default) disables expiry
and holds until replaced. A positive value zeros actuation after that interval
without a fresh command. Paused simulation does not consume timeout time.

vehicle_bringup adds this package's installed lib directory to Gazebo's plugin
search path and starts a one-way ROS-to-Gazebo wrench bridge. vehicle_description
declares the model's plugin. vehicle_control can later publish desired wrenches.
The competition repository needs no changes for this adapter.

## Integration test

The test uses the actual expanded drone body, an isolated zero-gravity/no-wind
world, the installed ROS bridge, and real Gazebo physics. Tests cover initial
zero, one-message hold, replacement, invalid rejection, zero/negative force,
COM application without unintended rotation, torque, optional expiry and reset,
and rotated-body force/torque directions including a held command during a turn.

```bash
ROS_DOMAIN_ID=96 GZ_PARTITION=vehicle_wrench_test \
  python3 src/vehicle_gazebo/test/check_wrench_adapter.py
```

Run with no other simulation on that transport partition. Results and logs are
written to /tmp/vehicle_wrench_test by default. The complete competition launch
is checked separately for sensors and integration.

# Wrench adapter validation

The measurements below were first recorded with the earlier world-frame command
contract. The current adapter uses body-frame commands; see the body-frame
verification section at the end for the updated implementation tests.

## Build

`colcon build --symlink-install --base-paths src vendor`: all eleven packages
passed, including the new C++ VehicleWrenchAdapter shared library. Python launch
and test scripts also passed syntax compilation.

## Isolated real-physics test

Ran `test/check_wrench_adapter.py` using the actual expanded drone's reduced
1.5 kg body and inertias. Gravity and wind were absent only in this temporary
scene, to isolate forces. Commands passed through the installed ROS bridge.

| Test | Measured result |
|---|---:|
| Initial zero command | 0 m/s² acceleration |
| One 3 N X command held | 2.000 m/s² |
| Same command, later interval with no refresh | 2.000 m/s² |
| Replacement with 1.5 N | 1.000 m/s², not 3.000 |
| Invalid NaN command | Rejected; previous 1.000 m/s² retained |
| Zero command | Approximately 0 m/s² |
| Pure force at COM | No measurable orientation change |
| -1.5 N command | -1.000 m/s² |
| 0.002 N m Z torque | 0.20329 rad/s² |
| Zero torque replacement | Approximately 0 rad/s² |
| Optional 0.2 s timeout | Approximately 0 m/s² after expiry |
| World reset with held force | Command cleared; 0 m/s² |

The standard topic holds indefinitely because command_timeout is zero by default.
The timeout test used a second clone configured with a positive timeout. No
persistent or clear native wrench topics were involved.

## Full competition launch

Ran `ros2 launch vehicle_bringup drone_sim.launch.py` using the original included
competition launch, Ogre2, actual world gravity, wind and NPCs. An isolated ROS
domain and Gazebo partition avoided other commands during testing.

- The new vehicle_wrench_bridge resolved geometry_msgs/msg/Wrench to gz.msgs.Wrench.
- One 18 N upward command increased drone height from z=0.00869 to z=2.43992 m
  over about two wall seconds; a zero command was sent afterward.
- Both cameras, both CameraInfo topics, IMU and single-beam LiDAR continued publishing.
- Exactly one publisher remained on each of the six sensor topics.
- Eight sign models, the NPC controller nodes and score tracker node were present.
- Over the 20-second observation window, ROS received 243 front images, 253 front
  CameraInfo messages, 497 downward images, 502 downward CameraInfo messages,
  3286 IMU messages and 502 LiDAR scans. Startup/transport losses affect these counts;
  sensor definitions and nominal rates were unchanged.
- During airborne motion the LiDAR reached a finite range of 5.7915 m.
- Steady-state RTF (97 samples in the final ten wall seconds): minimum 0.99584,
  mean 0.99965. Startup had lower transient samples; full-window mean was 0.98813.
- The competition repository was unchanged by implementation or this test run.

Detailed summaries: isolated_physics.json and full_simulation.json.

## Limits

The tests verify actuation and integration, not autonomous flight or hovering.
These original measurements used world-frame forces/torques; the current
command contract is body-frame as verified below. Zero actuation
does not remove velocity, gravity or wind. Full world reset clears a command;
teleportation alone does not. Command delivery while paused follows the implementation
contract but was not separately exercised in these runs. Configured invalid-link
failure paths were not individually runtime-tested.

Existing SDFormat gz_frame_id, KDL root-inertia, EGL driver and upstream shutdown
warnings remained. They did not prevent the tested sensor/actuator behavior.

## Body-frame verification

Both force and torque are now rotated from the current base_link orientation
to world coordinates in every PreUpdate. The COM offset remains link-local.
The latest command stays body-local and is not transformed in the callback.

All eleven packages built successfully. The updated real-physics/ROS bridge test
passed the existing hold, replacement, invalid-command rejection, zero/negative
force, torque, COM, timeout and reset checks, plus these frame-specific checks:

| Input and orientation | Measured world response |
|---|---|
| Body X force 1.5 N, yaw 90° | Y acceleration 1.000 m/s²; X approximately zero |
| Same held command, then yaw 180°, no resend | X acceleration -1.000 m/s²; Y approximately zero |
| Body Z force 1.5 N, pitch 90° | X acceleration 1.000 m/s²; Z approximately zero |
| Body X torque 0.001 N m, yaw 90° | Predominantly world Y angular acceleration 0.19514 rad/s², matching rotated inertia |

Detailed measurements are in body_frame_physics.json. The first test attempt
needed a reset-pose synchronization fix in the test harness; the passing run
waits for fresh pose data after reset instead of assuming a fixed short delay.
No production reset behavior was changed. The complete competition scene was
not rerun for this frame-only update; its earlier results above are historical.

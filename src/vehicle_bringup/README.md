# Drone bringup

```bash
ros2 launch vehicle_bringup drone_sim.launch.py
```

This package adds drone settings around the original competition launch.

| Owner | Responsibility |
|---|---|
| vehicle_description | Geometry, inertias, fixed sensor frames, Gazebo sensors and native IMU system |
| vehicle_bringup | Select drone Xacro, extend mesh search path, select sensor renderer, bridge five extra sensor topics |
| my_robot_bringup (competition) | World launch, GUI, robot spawn, original bridges, clue generation, NPCs, scoring |

The wrapper includes `my_robot_bringup/launch/my_robot.launch.py` and passes its
optional `urdf_file` and `gz_extra_args` arguments. The extra bridge does not
repeat /camera/image_raw, clock, or NPC mappings; these remain in the original
competition bridge. Both bridge processes have distinct node names.

`render_engine:=ogre2` is the default. `render_engine:=ogre` is available for
comparison, but that engine failed the single-beam LiDAR airborne-range test.
Changing the runtime engine can alter camera appearance and should be confirmed
for competition use; no world-file edits are involved.

The original competition GUI configuration is used directly. All competition
startup logic remains upstream, including its original generation of clue assets
inside world_pkg. This wrapper does not copy, relocate or modify that logic.

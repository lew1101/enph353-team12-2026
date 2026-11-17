"""Add drone settings and sensors around the original competition launch."""

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description():
    competition_share = FindPackageShare("my_robot_bringup")

    robot_share = FindPackageShare("vehicle_description")
    bringup_share = FindPackageShare("vehicle_bringup")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "render_engine",
                default_value="ogre2",
                choices=["ogre", "ogre2"],
                description="Server sensor renderer; Ogre2 is tested with the single-beam LiDAR.",
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                PathJoinSubstitution(
                    [
                        robot_share,
                        "..",
                    ]
                ),
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_SYSTEM_PLUGIN_PATH",
                PathJoinSubstitution(
                    [
                        FindPackagePrefix("vehicle_gazebo"),
                        "lib",
                    ]
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            competition_share,
                            "launch",
                            "my_robot.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "urdf_file": PathJoinSubstitution([robot_share, "urdf", "drone.urdf.xacro"]),
                    "gz_extra_args": [
                        "--render-engine-server ",
                        LaunchConfiguration("render_engine"),
                    ],
                }.items(),
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="vehicle_wrench_bridge",
                output="screen",
                parameters=[
                    {
                        "config_file": PathJoinSubstitution(
                            [bringup_share, "config", "wrench_bridge.yaml"]
                        ),
                        "use_sim_time": True,
                    }
                ],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="drone_sensor_bridge",
                output="screen",
                parameters=[
                    {
                        "config_file": PathJoinSubstitution(
                            [bringup_share, "config", "drone_sensors_bridge.yaml"]
                        ),
                        "use_sim_time": True,
                    }
                ],
            ),
            Node(
                package="rqt_gui",
                executable="rqt_gui",
                arguments=[
                    "--perspective-file",
                    PathJoinSubstitution(
                        [
                            FindPackageShare("vehicle_bringup"),
                            "config",
                            "drone_debug.perspective",
                        ]
                    ),
                ],
                output="screen",
            ),
            Node(
                package="vehicle_localization",
                executable="eskf_node",
                name="eskf_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([bringup_share, "config", "eskf_config.yaml"]),
                    {"use_sim_time": True},
                ],
            ),
        ]
    )

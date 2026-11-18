"""Run localization alongside the sensor bridges (no ground-truth inputs)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import Parameter
from launch_ros.substitutions import FindPackageShare


def launch_node(context):
    parameters: list[LaunchConfiguration | Parameter] = [LaunchConfiguration("params_file")]
    clock = LaunchConfiguration("use_sim_time")

    if clock.perform(context):
        parameters.append(Parameter("use_sim_time", clock, value_type=bool))
    return [
        Node(
            package="vehicle_localization",
            executable="eskf_node",
            output="screen",
            parameters=parameters,
        )
    ]


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("vehicle_bringup"), "config", "eskf.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="",
                description="Override the clock setting in the parameter file.",
            ),
            DeclareLaunchArgument("params_file", default_value=default_config),
            OpaqueFunction(function=launch_node),
        ]
    )

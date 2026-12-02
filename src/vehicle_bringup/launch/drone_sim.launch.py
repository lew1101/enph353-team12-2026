from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

CLUE_BANNER_TEMPLATE = PathJoinSubstitution(
    [FindPackageShare("world_pkg"), "world", "clueboard_scripts", "clue_banner.png"]
)


def simulation_nodes(context, competition_share, robot_file):
    render_args = [
        " --render-engine-server ",
        LaunchConfiguration("render_engine"),
    ]
    if LaunchConfiguration("headless").perform(context) == "true":
        render_args.append(" -s --headless-rendering")

    if LaunchConfiguration("flight_mode").perform(context) != "manual":
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([competition_share, "launch", "my_robot.launch.py"])
                ),
                launch_arguments={
                    "on_exit_shutdown": "true",
                    "urdf_file": robot_file,
                    "gz_extra_args": render_args,
                }.items(),
            )
        ]

    world_share = PathJoinSubstitution([FindPackageShare("world_pkg"), "world"])
    gazebo_share = FindPackageShare("ros_gz_sim")
    robot_description = ParameterValue(Command(["xacro ", robot_file]), value_type=str)
    return [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", world_share),
        AppendEnvironmentVariable(
            "GZ_SIM_SYSTEM_PLUGIN_PATH",
            PathJoinSubstitution([FindPackagePrefix("custom_plugins"), "lib"]),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([gazebo_share, "launch", "gz_sim.launch.py"])
            ),
            launch_arguments={
                "on_exit_shutdown": "true",
                "gz_args": [
                    PathJoinSubstitution([world_share, "fast_empty.sdf"]),
                    " -r",
                    *render_args,
                ],
            }.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-world",
                "fast_world",
                "-topic",
                "robot_description",
                "-x",
                LaunchConfiguration("manual_spawn_x"),
                "-y",
                LaunchConfiguration("manual_spawn_y"),
                "-z",
                "0.036",
                "-Y",
                "1.57",
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[
                {
                    "config_file": PathJoinSubstitution(
                        [competition_share, "config", "gazebo_bridge.yaml"]
                    ),
                }
            ],
            output="screen",
        ),
    ]


def flight_nodes(context, bringup_share):
    manual = LaunchConfiguration("flight_mode").perform(context) == "manual"
    route_params = PathJoinSubstitution([bringup_share, "config", "competition_route.yaml"])
    eskf_params: list[PathJoinSubstitution | dict[str, bool]] = [
        PathJoinSubstitution([bringup_share, "config", "eskf.yaml"])
    ]
    if manual:
        eskf_params.append({"publish_delayed_odometry": True})
    else:
        eskf_params.append(route_params)
    nodes: list[ExecuteProcess] = [
        Node(
            package="vehicle_localization",
            executable="ins_node",
            name="ins_node",
            output="screen",
            parameters=eskf_params,
        )
    ]
    if not manual:
        nodes.extend(
            [
                Node(
                    package="vehicle_control",
                    executable="competition",
                    name="flight_controller",
                    output="screen",
                    parameters=[
                        PathJoinSubstitution([bringup_share, "config", "controller.yaml"]),
                        route_params,
                    ],
                ),
                Node(
                    package="vehicle_mission",
                    executable="mission_node",
                    name="mission_node",
                    output="screen",
                    parameters=[PathJoinSubstitution([bringup_share, "config", "mission.yaml"])],
                ),
            ]
        )
        return nodes

    route_file = LaunchConfiguration("manual_route").perform(context)
    output = LaunchConfiguration("manual_output").perform(context)
    recorder_cmd = [
        PathJoinSubstitution(
            [FindPackagePrefix("vehicle_bringup"), "lib", "vehicle_bringup", "evaluate_eskf.py"]
        ),
        "--estimate-topic",
        "/odometry/filtered",
        "--estimate-topic",
        "/odometry/delayed",
        "--finish-topic",
        "/manual_flight/finished",
    ]
    if output:
        recorder_cmd.extend(["--output", output])
    nodes.extend(
        [
            ExecuteProcess(cmd=recorder_cmd, output="screen"),
            Node(
                package="vehicle_control",
                executable="manual_flight",
                name="manual_flight",
                output="screen",
                parameters=[route_file],
            ),
        ]
    )
    return nodes


def generate_launch_description():
    competition_share = FindPackageShare("my_robot_bringup")

    robot_share = FindPackageShare("vehicle_description")
    bringup_share = FindPackageShare("vehicle_bringup")
    ocr_models = PathJoinSubstitution([FindPackageShare("vehicle_vision"), "models"])

    bridge_params = PathJoinSubstitution([bringup_share, "config", "bridges.yaml"])
    robot_file = PathJoinSubstitution([robot_share, "urdf", "drone.urdf.xacro"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "render_engine",
                default_value="ogre2",
                choices=["ogre", "ogre2"],
                description="Server sensor renderer; Ogre2 is tested with the single-beam LiDAR.",
            ),
            DeclareLaunchArgument(
                "flight_mode",
                default_value="competition",
                choices=["competition", "manual"],
                description="Use the flight controller or fly the Gazebo evaluation route.",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                choices=["true", "false"],
                description="Run Gazebo without GUI windows.",
            ),
            DeclareLaunchArgument(
                "rectify_boards",
                default_value="true",
                choices=["true", "false"],
                description="Serve upright front-camera board crops on /vision/crop_board.",
            ),
            DeclareLaunchArgument(
                "manual_route",
                default_value=PathJoinSubstitution(
                    [bringup_share, "config", "manual_flight_low.yaml"]
                ),
                description="ROS parameter file containing the manual flight waypoints.",
            ),
            DeclareLaunchArgument(
                "manual_spawn_x",
                default_value="-3.55",
                description="Manual takeoff X in Gazebo metres.",
            ),
            DeclareLaunchArgument(
                "manual_spawn_y",
                default_value="-0.37",
                description="Manual takeoff Y in Gazebo metres.",
            ),
            DeclareLaunchArgument(
                "manual_output",
                default_value="",
                description="Report directory, defaulting to a timestamped eskf-evaluation directory.",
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
            OpaqueFunction(function=simulation_nodes, args=[competition_share, robot_file]),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="vehicle_wrench_bridge",
                output="screen",
                parameters=[bridge_params],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="drone_sensor_bridge",
                output="screen",
                parameters=[bridge_params],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="drone_camera_bridge",
                output="screen",
                parameters=[bridge_params],
            ),
            Node(
                package="rqt_gui",
                executable="rqt_gui",
                condition=UnlessCondition(LaunchConfiguration("headless")),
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
                package="vehicle_perception",
                executable="optical_flow_node",
                name="optical_flow_node",
                output="screen",
                parameters=[PathJoinSubstitution([bringup_share, "config", "optical_flow.yaml"])],
            ),
            Node(
                package="vehicle_vision",
                executable="board_rectifier",
                condition=IfCondition(LaunchConfiguration("rectify_boards")),
                parameters=[{"template_path": CLUE_BANNER_TEMPLATE}],
                output="screen",
            ),
            Node(
                package="vehicle_vision",
                executable="clue_ocr_node",
                condition=IfCondition(LaunchConfiguration("rectify_boards")),
                parameters=[
                    {
                        "model_path": PathJoinSubstitution([ocr_models, "clue_crnn_export.onnx"]),
                        "chars_path": PathJoinSubstitution([ocr_models, "clue_chars.json"]),
                    }
                ],
                remappings=[
                    ("/vision/clue_crop", "/vision/board_crop"),
                    ("/vision/clue_text", "/mission_node/clue_result"),
                ],
                output="screen",
            ),
            OpaqueFunction(function=flight_nodes, args=[bringup_share]),
        ]
    )

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

CLUE_BANNER_TEMPLATE = PathJoinSubstitution(
    [FindPackageShare("world_pkg"), "world", "clueboard_scripts", "clue_banner.png"]
)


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
    bringup_share = FindPackageShare("vehicle_bringup")
    ocr_models = PathJoinSubstitution([FindPackageShare("vehicle_vision"), "models"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "flight_mode",
                default_value="competition",
                choices=["competition", "manual"],
                description="Use the flight controller or fly the Gazebo evaluation route.",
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
                "manual_output",
                default_value="",
                description="Report directory, defaulting to a timestamped eskf-evaluation directory.",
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

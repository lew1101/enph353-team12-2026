"""Add drone settings and sensors around the original competition launch."""
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # competition package
    competition_share = Path(get_package_share_directory('my_robot_bringup'))
    
    # 
    robot_share = Path(get_package_share_directory('vehicle_description'))
    bringup_share = Path(get_package_share_directory('vehicle_bringup'))
    
    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre2', choices=['ogre', 'ogre2'],
                              description='Server sensor renderer; Ogre2 is tested with the single-beam LiDAR.'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(robot_share.parent)),
        AppendEnvironmentVariable(
            'GZ_SIM_SYSTEM_PLUGIN_PATH', str(Path(get_package_prefix('vehicle_gazebo')) / 'lib')),
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(competition_share / 'launch' / 'my_robot.launch.py')),
            launch_arguments={
                'urdf_file': str(robot_share / 'urdf' / 'drone.urdf.xacro'),
                'gz_extra_args': ['--render-engine-server ', LaunchConfiguration('render_engine')],
            }.items()),
        
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='vehicle_wrench_bridge', output='screen', parameters=[{
                 'config_file': str(bringup_share / 'config' / 'wrench_bridge.yaml'),
                 'use_sim_time': True,
             }]),

        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='drone_sensor_bridge', output='screen', parameters=[{
                 'config_file': str(bringup_share / 'config' / 'drone_sensors_bridge.yaml'),
                 'use_sim_time': True,
             }]),
    ])

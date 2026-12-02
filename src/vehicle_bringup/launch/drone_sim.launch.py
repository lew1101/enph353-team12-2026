from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    launch_dir = Path(__file__).parent

    # Both includes inherit the command-line arguments, including flight_mode.
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_dir / "simulation.launch.py"))
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_dir / "flight.launch.py"))
            ),
        ]
    )

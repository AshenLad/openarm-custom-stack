"""Load the learning configuration for the grasp planning experiment."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package_share = Path(get_package_share_directory("openarm_mtc_learning"))
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package_share / "launch" / "learning_mtc.launch.py")),
            launch_arguments={"learning_executable": "grasp_plan_demo"}.items(),
        ),
    ])

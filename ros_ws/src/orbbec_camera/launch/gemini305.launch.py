"""Gemini 305 launch adapter for this vendored Orbbec ROS driver.

The driver node handles the Gemini 305 PID, while the checkout only carries
the Gemini 435 LE parameterized launch entry point. Reuse that entry point
with neutral Gemini 301-series defaults; deployment YAML supplies the actual
stream configuration.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("camera_name", default_value="camera"),
        DeclareLaunchArgument("serial_number", default_value=""),
        DeclareLaunchArgument("config_file_path", default_value=""),
        DeclareLaunchArgument("sync_mode", default_value="standalone"),
        DeclareLaunchArgument("log_level", default_value="none"),
        DeclareLaunchArgument("log_file_name", default_value=""),
    ]

    generic_launch = Path(__file__).with_name("gemini435_le.launch.py")
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(generic_launch)),
        launch_arguments={
            "camera_name": LaunchConfiguration("camera_name"),
            "serial_number": LaunchConfiguration("serial_number"),
            "config_file_path": LaunchConfiguration("config_file_path"),
            "sync_mode": LaunchConfiguration("sync_mode"),
            "log_level": LaunchConfiguration("log_level"),
            "log_file_name": LaunchConfiguration("log_file_name"),
            "device_preset": "Default",
            "preset_resolution_config": "",
        }.items(),
    )
    return LaunchDescription([*arguments, include])

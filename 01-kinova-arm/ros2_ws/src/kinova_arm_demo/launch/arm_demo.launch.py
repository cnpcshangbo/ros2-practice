"""Launch both nodes (ROS2 practice project, Dec 2026).

For a colcon workspace:  ros2 launch kinova_arm_demo arm_demo.launch.py
The demo actually run for the video used PYTHONPATH inside the official
ros:jazzy-ros-base Docker image instead (that image ships no colcon);
see README.md. Both routes run the identical node code.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    log_csv = LaunchConfiguration("log_csv")
    return LaunchDescription(
        [
            DeclareLaunchArgument("log_csv", default_value="/tmp/arm_run_log.csv"),
            Node(
                package="kinova_arm_demo",
                executable="arm_controller",
                name="arm_controller",
                parameters=[{"log_csv": log_csv}],
                output="screen",
            ),
            Node(
                package="kinova_arm_demo",
                executable="trajectory_publisher",
                name="trajectory_publisher",
                output="screen",
            ),
        ]
    )

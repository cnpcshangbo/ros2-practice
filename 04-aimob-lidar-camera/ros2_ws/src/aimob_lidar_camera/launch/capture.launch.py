"""Launch synthetic sensor + sync monitor (ROS 2 practice, Dec 2026).

Real-rig equivalent: ouster_ros driver node + axis_camera / RTSP
image publisher in place of synthetic_sensor_node; the sync monitor,
topic names and rosbag2 recording stay identical.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("duration_s", default_value="0.0"),
        DeclareLaunchArgument("log_csv", default_value=""),
        Node(package="aimob_lidar_camera",
             executable="synthetic_sensor_node",
             name="synthetic_sensor_node", output="screen",
             parameters=[{"rate_hz": 10.0, "n_cols": 256,
                          "camera_stamp_offset_ms": 12.0,
                          "duration_s": LaunchConfiguration("duration_s")}]),
        Node(package="aimob_lidar_camera",
             executable="sync_monitor_node",
             name="sync_monitor_node", output="screen",
             parameters=[{"slop_s": 0.05,
                          "log_csv": LaunchConfiguration("log_csv")}]),
    ])

"""Launch the Dec 2026 quadruped practice demo: cmd_vel publisher +
MuJoCo controller + odom monitor. Publisher/monitor run on sim time
(/clock from the controller)."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model_path = LaunchConfiguration("model_path")
    output_dir = LaunchConfiguration("output_dir")
    gait_freq = LaunchConfiguration("gait_freq")
    profile = LaunchConfiguration("profile")
    duration = LaunchConfiguration("duration")
    render = LaunchConfiguration("render")
    controller = Node(package="quadruped_demo", executable="quadruped_controller",
             name="quadruped_controller", output="screen",
             parameters=[{"model_path": model_path,
                          "output_dir": output_dir,
                          "gait_freq": gait_freq,
                          "duration": duration,
                          "render": render}])
    return LaunchDescription([
        DeclareLaunchArgument("model_path", default_value="model/scene.xml"),
        DeclareLaunchArgument("output_dir", default_value="output"),
        DeclareLaunchArgument("gait_freq", default_value="2.2"),
        DeclareLaunchArgument("profile", default_value="full"),
        DeclareLaunchArgument("duration", default_value="19.0"),
        DeclareLaunchArgument("render", default_value="true"),
        controller,
        # Shut the whole launch down when the controller finishes.
        RegisterEventHandler(OnProcessExit(
            target_action=controller,
            on_exit=[EmitEvent(event=Shutdown())])),
        Node(package="quadruped_demo", executable="cmd_vel_publisher",
             name="cmd_vel_publisher", output="screen",
             parameters=[{"use_sim_time": True, "profile": profile}]),
        Node(package="quadruped_demo", executable="odom_monitor",
             name="odom_monitor", output="screen",
             parameters=[{"use_sim_time": True,
                          "output_dir": output_dir}]),
    ])

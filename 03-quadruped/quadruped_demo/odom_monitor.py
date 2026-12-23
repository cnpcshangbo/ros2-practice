"""ROS2 node: independent /odom + /cmd_vel monitor.

Dec 2026 practice project. Exists to prove the topics really flow
between processes: it subscribes to /cmd_vel and /odom, prints a line
every 2 s of sim time, and writes a JSON summary of what it received.
"""
import json
import math
import os

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class OdomMonitor(Node):
    def __init__(self):
        super().__init__("odom_monitor")
        self.declare_parameter("output_dir", "output")
        self.output_dir = self.get_parameter("output_dir").value
        self.cmd_count = 0
        self.odom_count = 0
        self.last_cmd = None
        self.last_odom = None
        self.first_pos = None
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.timer = self.create_timer(2.0, self.report)
        self.get_logger().info("odom_monitor up")

    def on_cmd(self, msg):
        self.cmd_count += 1
        self.last_cmd = (msg.linear.x, msg.angular.z)

    def on_odom(self, msg):
        self.odom_count += 1
        p = msg.pose.pose.position
        if self.first_pos is None:
            self.first_pos = (p.x, p.y)
        self.last_odom = (p.x, p.y, p.z,
                          msg.twist.twist.linear.x,
                          msg.twist.twist.angular.z)

    def report(self):
        if self.last_odom is None:
            return
        x, y, z, vx, om = self.last_odom
        self.get_logger().info(
            f"cmd_msgs={self.cmd_count} odom_msgs={self.odom_count} "
            f"pos=({x:.2f},{y:.2f},{z:.2f}) actual_vx={vx:.2f} omega={om:.2f}")
        summary = {
            "cmd_vel_msgs_received": self.cmd_count,
            "odom_msgs_received": self.odom_count,
            "start_pos": self.first_pos,
            "last_pos": [x, y, z],
            "net_displacement_m": round(math.hypot(
                x - self.first_pos[0], y - self.first_pos[1]), 3),
        }
        os.makedirs(self.output_dir, exist_ok=True)
        with open(os.path.join(self.output_dir, "monitor_summary.json"), "w") as f:
            json.dump(summary, f, indent=2)


def main():
    rclpy.init()
    node = OdomMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()

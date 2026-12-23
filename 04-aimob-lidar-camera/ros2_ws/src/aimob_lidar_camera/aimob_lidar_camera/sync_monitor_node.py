"""Approximate-time sync monitor (ROS 2 practice, Dec 2026).

Subscribes /points + /camera/image_raw with message_filters
ApproximateTimeSynchronizer -- the standard ROS 2 answer when LiDAR and
camera clocks are not hardware-synced (on the real AIMOB rig the Ouster
runs TIME_FROM_INTERNAL_OSC and the Axis camera is stamped on arrival).
Publishes /sync/status (std_msgs/String, JSON) per matched pair and
appends one CSV row per pair: t, dt_ms, n_points, image size.
"""
import csv
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, Image
from std_msgs.msg import String
from message_filters import Subscriber, ApproximateTimeSynchronizer


class SyncMonitorNode(Node):
    def __init__(self):
        super().__init__("sync_monitor_node")
        self.declare_parameter("slop_s", 0.05)
        self.declare_parameter("log_csv", "")
        slop = float(self.get_parameter("slop_s").value)
        log_csv = str(self.get_parameter("log_csv").value)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        sub_points = Subscriber(self, PointCloud2, "/points", qos_profile=qos)
        sub_image = Subscriber(self, Image, "/camera/image_raw",
                               qos_profile=10)  # reliable, matches publisher
        self.sync = ApproximateTimeSynchronizer(
            [sub_points, sub_image], queue_size=30, slop=slop)
        self.sync.registerCallback(self.on_pair)

        self.pub_status = self.create_publisher(String, "/sync/status", 10)
        self.pairs = 0
        self.dt_sum = 0.0
        self.csv_fh = None
        self.csv_writer = None
        if log_csv:
            self.csv_fh = open(log_csv, "w", newline="")
            self.csv_writer = csv.writer(self.csv_fh)
            self.csv_writer.writerow(
                ["pair", "points_stamp_s", "image_stamp_s", "dt_ms",
                 "n_points", "image_w", "image_h"])
        self.get_logger().info(
            f"sync_monitor_node up: ApproximateTimeSynchronizer slop={slop}s")

    def on_pair(self, points, image):
        t_p = points.header.stamp.sec + points.header.stamp.nanosec / 1e9
        t_i = image.header.stamp.sec + image.header.stamp.nanosec / 1e9
        dt_ms = (t_i - t_p) * 1e3
        self.pairs += 1
        self.dt_sum += abs(dt_ms)
        status = {
            "pair": self.pairs,
            "dt_ms": round(dt_ms, 2),
            "mean_abs_dt_ms": round(self.dt_sum / self.pairs, 2),
            "n_points": points.width,
            "image": f"{image.width}x{image.height}",
            "synthetic": True,
        }
        self.pub_status.publish(String(data=json.dumps(status)))
        if self.csv_writer:
            self.csv_writer.writerow(
                [self.pairs, f"{t_p:.6f}", f"{t_i:.6f}", f"{dt_ms:.2f}",
                 points.width, image.width, image.height])
            self.csv_fh.flush()
        if self.pairs % 10 == 0:
            self.get_logger().info(f"sync {status}")


def main():
    rclpy.init()
    node = SyncMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.csv_fh:
            node.csv_fh.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

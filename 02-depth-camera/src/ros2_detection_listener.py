#!/usr/bin/env python3
"""ROS2 subscriber: records /detections + /camera/depth/points.

Dec 2026 practice project. Writes one JSON line per detection message to
the output file (with the most recent PointCloud2 size attached), prints a
summary, and exits after --expected messages (or --timeout seconds).
"""
import argparse
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


class DetectionListener(Node):
    def __init__(self, output_path):
        super().__init__("detection_listener")
        self.output_path = output_path
        self.detections = []
        self.cloud_count = 0
        self.last_cloud_points = None
        self.create_subscription(String, "/detections", self.on_detection, 10)
        self.create_subscription(PointCloud2, "/camera/depth/points",
                                 self.on_cloud, 10)

    def on_cloud(self, msg):
        self.cloud_count += 1
        self.last_cloud_points = int(msg.width) * int(msg.height)

    def on_detection(self, msg):
        record = json.loads(msg.data)
        record["pointcloud2_points_received"] = self.last_cloud_points
        self.detections.append(record)
        if len(self.detections) % 10 == 0 or len(self.detections) == 1:
            nearest = (record["obstacles"][0]["nearest_point_m"]
                       if record["obstacles"] else None)
            self.get_logger().info(
                f"rx #{len(self.detections)} frame={record['frame']} "
                f"obstacles={len(record['obstacles'])} nearest={nearest} m "
                f"cloud_pts={self.last_cloud_points}")

    def save(self):
        os.makedirs(os.path.dirname(os.path.abspath(self.output_path)),
                    exist_ok=True)
        with open(self.output_path, "w") as fh:
            for record in self.detections:
                fh.write(json.dumps(record) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--expected", type=int, default=60)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--output", default="results/ros2_detections.jsonl")
    args = ap.parse_args()

    rclpy.init()
    node = DetectionListener(args.output)
    deadline = time.time() + args.timeout
    try:
        while (rclpy.ok() and len(node.detections) < args.expected
               and time.time() < deadline):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.save()
    n = len(node.detections)
    if n:
        heights = [d["plane"]["camera_height_m"] for d in node.detections]
        counts = [len(d["obstacles"]) for d in node.detections]
        print(f"SUMMARY detections_rx={n} pointcloud2_rx={node.cloud_count} "
              f"obstacles_per_frame min={min(counts)} max={max(counts)} "
              f"plane_height_m min={min(heights):.3f} max={max(heights):.3f} "
              f"output={args.output}")
    else:
        print("SUMMARY detections_rx=0 (no messages received)", file=sys.stderr)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if n >= args.expected else 1)


if __name__ == "__main__":
    main()

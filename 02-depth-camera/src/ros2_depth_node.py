#!/usr/bin/env python3
"""ROS2 depth-camera obstacle-detection node (rclpy).

Dec 2026 practice project (ROS2 hands-on exercise, started 2026-12-22).
Input is SIMULATED RGB-D from scene.py (analytic ray casting), not a real
camera and not past work experience.  The processing (pipeline.py) is the
same code that runs without ROS in run_local_demo.py.

Publishes (frame_id: camera_depth_optical_frame):
  /camera/color/image_raw    sensor_msgs/Image        rgb8
  /camera/depth/image_raw    sensor_msgs/Image        32FC1, metres
  /camera/depth/camera_info  sensor_msgs/CameraInfo
  /camera/depth/points       sensor_msgs/PointCloud2  xyz float32, voxel-
                                                       downsampled cloud
  /detections                std_msgs/String          JSON: plane+obstacles
  /obstacle_markers          visualization_msgs/MarkerArray  bbox cubes

Parameters: rate_hz (5.0), max_frames (60; 0 = run until Ctrl-C).
Run inside ros:jazzy-ros-base; see run_ros2_docker.sh / README.md.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np  # noqa: E402
import scene  # noqa: E402
import pipeline  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField  # noqa: E402
from std_msgs.msg import String, Header  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

FRAME_ID = "camera_depth_optical_frame"
MARKER_COLORS = [(1, .3, .3), (.3, 1, .3), (.3, .6, 1), (1, .8, .2),
                 (1, .3, 1), (.2, 1, 1)]


class DepthObstacleNode(Node):
    def __init__(self):
        super().__init__("depth_obstacle_node")
        self.declare_parameter("rate_hz", 5.0)
        self.declare_parameter("max_frames", 60)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.max_frames = int(self.get_parameter("max_frames").value)
        self.frame_idx = 0
        self.done = False

        self.pub_rgb = self.create_publisher(Image, "/camera/color/image_raw", 10)
        self.pub_depth = self.create_publisher(Image, "/camera/depth/image_raw", 10)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/depth/camera_info", 10)
        self.pub_points = self.create_publisher(PointCloud2, "/camera/depth/points", 10)
        self.pub_det = self.create_publisher(String, "/detections", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/obstacle_markers", 10)

        self.timer = self.create_timer(1.0 / self.rate_hz, self.on_timer)
        self.get_logger().info(
            f"depth_obstacle_node: simulated RGB-D (Dec 2026 practice), "
            f"{self.rate_hz} Hz, max_frames={self.max_frames}")

    def _header(self):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = FRAME_ID
        return header

    def on_timer(self):
        if self.max_frames and self.frame_idx >= self.max_frames:
            self.done = True
            return
        t = self.frame_idx / self.rate_hz
        frame = scene.generate_frame(t)
        result = pipeline.detect(frame["depth"], frame["intrinsics"])
        header = self._header()
        intr = frame["intrinsics"]

        rgb_msg = Image(header=header, height=intr["height"], width=intr["width"],
                        encoding="rgb8", is_bigendian=False,
                        step=intr["width"] * 3,
                        data=frame["rgb"].astype(np.uint8).tobytes())
        depth_msg = Image(header=header, height=intr["height"], width=intr["width"],
                          encoding="32FC1", is_bigendian=False,
                          step=intr["width"] * 4,
                          data=frame["depth"].astype("<f4").tobytes())
        info = CameraInfo(header=header, height=intr["height"], width=intr["width"],
                          distortion_model="plumb_bob",
                          d=[0.0] * 5,
                          k=[intr["fx"], 0.0, intr["cx"],
                             0.0, intr["fy"], intr["cy"], 0.0, 0.0, 1.0],
                          r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                          p=[intr["fx"], 0.0, intr["cx"], 0.0,
                             0.0, intr["fy"], intr["cy"], 0.0,
                             0.0, 0.0, 1.0, 0.0])
        points = result["points"].astype("<f4")
        cloud = PointCloud2(
            header=header, height=1, width=len(points),
            fields=[PointField(name=n, offset=4 * i,
                               datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate("xyz")],
            is_bigendian=False, point_step=12, row_step=12 * len(points),
            data=points.tobytes(), is_dense=True)

        detection = {
            "practice_project": "ROS2 depth-camera demo, Dec 2026, simulated depth",
            "frame": self.frame_idx, "scene_t_s": round(t, 2),
            "plane": result["plane"], "obstacles": result["obstacles"],
            "n_raw_points": result["n_raw_points"],
            "n_downsampled_points": int(len(points)),
        }
        det_msg = String(data=json.dumps(detection))

        markers = MarkerArray()
        for obs in result["obstacles"]:
            lo = np.array(obs["bbox_min_camera_m"])
            hi = np.array(obs["bbox_max_camera_m"])
            centre = (lo + hi) / 2.0
            marker = Marker(header=header, ns="obstacles", id=obs["id"],
                            type=Marker.CUBE, action=Marker.ADD)
            marker.pose.position.x = float(centre[0])
            marker.pose.position.y = float(centre[1])
            marker.pose.position.z = float(centre[2])
            marker.pose.orientation.w = 1.0
            marker.scale.x = float(max(hi[0] - lo[0], 0.02))
            marker.scale.y = float(max(hi[1] - lo[1], 0.02))
            marker.scale.z = float(max(hi[2] - lo[2], 0.02))
            r, g, b = MARKER_COLORS[obs["id"] % len(MARKER_COLORS)]
            marker.color.r, marker.color.g, marker.color.b = float(r), float(g), float(b)
            marker.color.a = 0.35
            marker.lifetime.sec = 1
            markers.markers.append(marker)

        self.pub_rgb.publish(rgb_msg)
        self.pub_depth.publish(depth_msg)
        self.pub_info.publish(info)
        self.pub_points.publish(cloud)
        self.pub_det.publish(det_msg)
        self.pub_markers.publish(markers)
        if self.frame_idx % 10 == 0 or self.frame_idx == self.max_frames - 1:
            nearest = (result["obstacles"][0]["nearest_point_m"]
                       if result["obstacles"] else None)
            self.get_logger().info(
                f"frame {self.frame_idx} t={t:.1f}s points={len(points)} "
                f"plane_height={result['plane']['camera_height_m']:.3f} m "
                f"obstacles={len(result['obstacles'])} nearest={nearest} m")
        self.frame_idx += 1
        if self.max_frames and self.frame_idx >= self.max_frames:
            self.done = True


def main():
    rclpy.init()
    node = DepthObstacleNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(f"published {node.frame_idx} frames, shutting down")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

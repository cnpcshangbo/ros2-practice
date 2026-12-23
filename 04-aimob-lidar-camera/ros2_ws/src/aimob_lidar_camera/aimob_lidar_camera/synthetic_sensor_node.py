"""Synthetic LiDAR + camera publisher (ROS 2 practice, Dec 2026).

Stands in for the two real capture drivers of the AIMOB roadside rig
(Ouster OS-1-128 over UDP + Axis camera over RTSP) so the ROS 2 side of
the pipeline can be developed and recorded without touching the lab's
production collection. Data is synthetic (see scene.py) and labelled as
such in every frame_id / log line.

Topics:
  /points            sensor_msgs/PointCloud2  (x,y,z,intensity,ring) 10 Hz
  /camera/image_raw  sensor_msgs/Image        rgb8 640x360            10 Hz
  /camera/camera_info sensor_msgs/CameraInfo

The camera stamp is offset by `camera_stamp_offset_ms` (default +12 ms)
to emulate the real rig, where the camera clock and the LiDAR internal
oscillator (TIME_FROM_INTERNAL_OSC) are not hardware-synced; downstream
nodes must therefore use approximate-time synchronisation.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo

from aimob_lidar_camera import scene


def make_pointcloud2(stamp, scan):
    xyz, inten, ring = scan["xyz"], scan["intensity"], scan["ring"]
    n = len(xyz)
    buf = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                             ("intensity", "<f4"), ("ring", "<u2"),
                             ("pad", "<u2")])
    buf["x"], buf["y"], buf["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    buf["intensity"], buf["ring"] = inten, ring
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = "os1_lidar_synthetic"
    msg.height, msg.width = 1, n
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12,
                   datatype=PointField.FLOAT32, count=1),
        PointField(name="ring", offset=16,
                   datatype=PointField.UINT16, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = buf.dtype.itemsize          # 20 bytes
    msg.row_step = msg.point_step * n
    msg.is_dense = True
    msg.data = buf.tobytes()
    return msg


class SyntheticSensorNode(Node):
    def __init__(self):
        super().__init__("synthetic_sensor_node")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("n_cols", 256)
        self.declare_parameter("camera_stamp_offset_ms", 12.0)
        self.declare_parameter("duration_s", 0.0)   # 0 = run forever
        self.rate = float(self.get_parameter("rate_hz").value)
        self.n_cols = int(self.get_parameter("n_cols").value)
        self.offset_ns = int(
            float(self.get_parameter("camera_stamp_offset_ms").value) * 1e6)
        self.duration = float(self.get_parameter("duration_s").value)

        # sensor-data QoS: best-effort, keep-last-5 (typical for LiDAR)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        # /points: best-effort sensor QoS (as ouster_ros). Image: reliable,
        # otherwise rosbag2 + sync subscribers drop most 0.7 MB frames.
        self.pub_points = self.create_publisher(PointCloud2, "/points", qos)
        self.pub_image = self.create_publisher(Image, "/camera/image_raw", 10)
        self.pub_info = self.create_publisher(
            CameraInfo, "/camera/camera_info", 10)

        self.t0 = self.get_clock().now()
        self.frame = 0
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            "synthetic_sensor_node up: /points + /camera/image_raw "
            f"at {self.rate} Hz (SYNTHETIC data, ROS2 practice Dec 2026)")

    def tick(self):
        now = self.get_clock().now()
        t = (now - self.t0).nanoseconds / 1e9
        if self.duration and t > self.duration:
            self.get_logger().info("duration reached, shutting down")
            rclpy.shutdown()
            return

        scan = scene.lidar_scan(t, n_cols=self.n_cols, rng_seed=self.frame)
        self.pub_points.publish(
            make_pointcloud2(now.to_msg(), scan))

        img = scene.camera_frame(t)
        cam_stamp = rclpy.time.Time(
            nanoseconds=now.nanoseconds + self.offset_ns).to_msg()
        msg = Image()
        msg.header.stamp = cam_stamp
        msg.header.frame_id = "axis_camera_synthetic"
        msg.height, msg.width = img.shape[0], img.shape[1]
        msg.encoding = "rgb8"
        msg.is_bigendian = False
        msg.step = img.shape[1] * 3
        msg.data = img.tobytes()
        self.pub_image.publish(msg)

        info = CameraInfo()
        info.header = msg.header
        info.height, info.width = msg.height, msg.width
        f = (msg.width / 2) / np.tan(np.deg2rad(45.0))
        info.k = [f, 0.0, msg.width / 2, 0.0, f, msg.height / 2,
                  0.0, 0.0, 1.0]
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        self.pub_info.publish(info)

        if self.frame % int(self.rate) == 0:
            self.get_logger().info(
                f"t={t:5.1f}s frame={self.frame} points={len(scan['xyz'])} "
                f"image={msg.width}x{msg.height}")
        self.frame += 1


def main():
    rclpy.init()
    node = SyntheticSensorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

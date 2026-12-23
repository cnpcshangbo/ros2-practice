"""cerra_bridge: publish the three CERRA cameras as ROS2 image topics.

Topics: /cerra/cam_<name>/image_raw  (sensor_msgs/Image, rgb8)
Practice run: SimulatedSource at 10 Hz (production collectors sample
0.5-1 Hz; the bridge rate is a parameter, see README production plan).
"""
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from sources import SimulatedSource, W, H

CAMERAS = ["mckeldin", "kim", "bosch"]


class CerraBridge(Node):
    def __init__(self):
        super().__init__("cerra_bridge")
        self.declare_parameter("rate_hz", 10.0)
        rate = self.get_parameter("rate_hz").value
        self.sources = {c: SimulatedSource(c) for c in CAMERAS}
        self.pubs = {c: self.create_publisher(
            Image, f"/cerra/cam_{c}/image_raw", 10) for c in CAMERAS}
        self.t0 = time.monotonic()
        self.count = {c: 0 for c in CAMERAS}
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f"cerra_bridge up: {CAMERAS} simulated @ {rate} Hz")

    def tick(self):
        t = time.monotonic() - self.t0
        stamp = self.get_clock().now().to_msg()
        for cam, src in self.sources.items():
            frame = src.read(t)
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = f"cerra_{cam}"
            msg.height, msg.width = H, W
            msg.encoding = "rgb8"
            msg.step = W * 3
            msg.data = frame.tobytes()
            self.pubs[cam].publish(msg)
            self.count[cam] += 1
        if self.count[CAMERAS[0]] % 50 == 0:
            self.get_logger().info(f"published {self.count}")


def main():
    rclpy.init()
    node = CerraBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

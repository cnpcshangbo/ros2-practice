"""Trajectory publisher node (ROS2 practice project, Dec 2026).

Publishes a smooth Cartesian pick-and-place-style path for the tool tip:

  /arm/ee_target   geometry_msgs/PoseStamped   20 Hz, frame "base_link"
  /arm/phase       std_msgs/String             human-readable segment name

Each segment is interpolated with cosine easing (zero velocity at both ends),
so the controller's IK always tracks a slowly moving target. After the last
segment the node publishes "done" and shuts itself down, which is also the
signal the controller uses to finish and write its log.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String

from kinova_arm_demo.kinematics import HOME_Q, forward_kinematics

RATE_HZ = 20.0
# (phase label, target xyz in metres, segment duration in seconds)
# Pick point (0.45, -0.25), place point (0.45, +0.25); z=0.12 is just above
# the top of the 0.10 m cube drawn by the visualiser.
WAYPOINTS = [
    ("1. Move above the cube", (0.45, -0.25, 0.35), 3.0),
    ("2. Descend to grasp", (0.45, -0.25, 0.12), 2.5),
    ("3. Lift the cube", (0.45, -0.25, 0.40), 2.5),
    ("4. Transfer across", (0.55, 0.00, 0.45), 3.0),
    ("5. Move above place point", (0.45, 0.25, 0.40), 3.0),
    ("6. Descend to place", (0.45, 0.25, 0.12), 2.5),
    ("7. Retreat", (0.45, 0.25, 0.35), 2.5),
    ("8. Return toward home", None, 3.0),  # None = FK(HOME_Q)
]


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__("trajectory_publisher")
        self.target_pub = self.create_publisher(PoseStamped, "/arm/ee_target", 10)
        self.phase_pub = self.create_publisher(String, "/arm/phase", 10)
        home_ee, _, _, _ = forward_kinematics(HOME_Q)
        self.start = home_ee
        self.segments = []
        prev = home_ee
        for label, xyz, duration in WAYPOINTS:
            goal = home_ee if xyz is None else xyz
            self.segments.append((label, prev, goal, duration))
            prev = goal
        self.seg_idx = 0
        self.seg_t = 0.0
        self.timer = self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info(
            f"trajectory_publisher up: {len(self.segments)} segments, "
            f"home EE at {home_ee.round(3).tolist()} m, publishing /arm/ee_target @ {RATE_HZ:.0f} Hz"
        )

    def tick(self):
        if self.seg_idx >= len(self.segments):
            self.phase_pub.publish(String(data="done"))
            self.get_logger().info("trajectory complete, published phase=done")
            self.timer.cancel()
            rclpy.shutdown()
            return
        label, p0, p1, duration = self.segments[self.seg_idx]
        # Re-publish every tick: with default (volatile) QoS a one-shot phase
        # message can be missed if DDS matching has not finished yet.
        self.phase_pub.publish(String(data=label))
        if self.seg_t == 0.0:
            self.get_logger().info(f"phase: {label} -> {list(p1)}")
        s = min(self.seg_t / duration, 1.0)
        ease = 0.5 - 0.5 * math.cos(math.pi * s)
        pos = [p0[i] + (p1[i] - p0[i]) * ease for i in range(3)]
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pos
        msg.pose.orientation.w = 1.0  # position-only task; orientation unused
        self.target_pub.publish(msg)
        self.seg_t += 1.0 / RATE_HZ
        if self.seg_t > duration:
            self.seg_idx += 1
            self.seg_t = 0.0


def main():
    rclpy.init()
    node = TrajectoryPublisher()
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

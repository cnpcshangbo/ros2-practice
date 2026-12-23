"""Arm controller node (ROS2 practice project, Dec 2026).

Subscribes to Cartesian tool-tip targets, solves position IK (damped least
squares, seeded from the current posture), and publishes the result:

  in   /arm/ee_target   geometry_msgs/PoseStamped
  in   /arm/phase       std_msgs/String
  out  /joint_states    sensor_msgs/JointState     (what RViz / robot_state_publisher consume)
  out  /arm/ee_pose     geometry_msgs/PoseStamped  (FK of the solved joints)
  out  /arm/ik_error_m  std_msgs/Float64

Every target is also appended to a CSV log (parameter ``log_csv``); the
visualiser renders the demo video from that log, so the video shows the
actual joints this node solved for, not a re-simulation. On phase "done"
the node writes a summary line and shuts down.
"""

import csv
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from kinova_arm_demo.kinematics import (
    HOME_Q,
    JOINT_NAMES,
    forward_kinematics,
    inverse_kinematics,
)


class ArmController(Node):
    def __init__(self):
        super().__init__("arm_controller")
        self.declare_parameter("log_csv", "/tmp/arm_run_log.csv")
        self.log_csv = self.get_parameter("log_csv").value
        self.q = HOME_Q.copy()
        self.phase = "starting"
        self.t0 = time.monotonic()
        self.n_targets = 0
        self.max_err = 0.0
        self.rows = []
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.ee_pub = self.create_publisher(PoseStamped, "/arm/ee_pose", 10)
        self.err_pub = self.create_publisher(Float64, "/arm/ik_error_m", 10)
        self.create_subscription(PoseStamped, "/arm/ee_target", self.on_target, 10)
        self.create_subscription(String, "/arm/phase", self.on_phase, 10)
        ee, _, _, _ = forward_kinematics(self.q)
        self.get_logger().info(
            f"arm_controller up: home EE {ee.round(3).tolist()} m, "
            f"waiting on /arm/ee_target, log -> {self.log_csv}"
        )

    def on_phase(self, msg):
        if msg.data != self.phase:  # publisher repeats phase every tick
            self.get_logger().info(f"phase <- {msg.data}")
        self.phase = msg.data
        if self.phase == "done":
            self.finish()

    def on_target(self, msg):
        target = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        self.q, err, iters = inverse_kinematics(target, self.q)
        ee, _, _, _ = forward_kinematics(self.q)
        self.n_targets += 1
        self.max_err = max(self.max_err, err)
        stamp = self.get_clock().now().to_msg()

        js = JointState()
        js.header.stamp = stamp
        js.name = JOINT_NAMES
        js.position = [float(v) for v in self.q]
        self.joint_pub.publish(js)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "base_link"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(ee[0]),
            float(ee[1]),
            float(ee[2]),
        )
        pose.pose.orientation.w = 1.0
        self.ee_pub.publish(pose)
        self.err_pub.publish(Float64(data=float(err)))

        self.rows.append(
            [round(time.monotonic() - self.t0, 3), self.phase]
            + [round(v, 5) for v in target]
            + [round(float(v), 5) for v in ee]
            + [round(float(v), 5) for v in self.q]
            + [f"{err:.6f}", iters]
        )
        if self.n_targets % 20 == 1:  # ~1 Hz console log
            self.get_logger().info(
                f"[{self.phase}] target={ [round(v,3) for v in target] } "
                f"ee={ee.round(3).tolist()} ik_err={err*1000:.2f} mm iters={iters}"
            )

    def finish(self):
        os.makedirs(os.path.dirname(os.path.abspath(self.log_csv)), exist_ok=True)
        with open(self.log_csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(
                ["t_s", "phase", "target_x", "target_y", "target_z",
                 "ee_x", "ee_y", "ee_z"]
                + JOINT_NAMES
                + ["ik_error_m", "ik_iters"]
            )
            w.writerows(self.rows)
        self.get_logger().info(
            f"DONE: {self.n_targets} targets tracked, max IK error "
            f"{self.max_err*1000:.3f} mm, {len(self.rows)} rows -> {self.log_csv}"
        )
        rclpy.shutdown()


def main():
    rclpy.init()
    node = ArmController()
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

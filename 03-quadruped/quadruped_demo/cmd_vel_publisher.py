"""ROS2 node: publishes a /cmd_vel (geometry_msgs/Twist) command sequence.

Dec 2026 practice project. Runs on simulation time (/clock published by
the controller node), so the sequence stays in sync with the physics
even though rendering makes wall-clock time run slower.

Sequence (profile "full", 18 s):
  0- 2 s  stand still
  2- 8 s  forward            vx = 0.4 m/s
  8-12 s  forward + turn     vx = 0.2 m/s, omega = +0.5 rad/s (left)
 12-15 s  forward            vx = 0.3 m/s
 15-18 s  stop
Profile "forward" (9 s, for gait-frequency comparison runs):
  0-2 s stand, 2-8 s vx = 0.4 m/s, 8-9 s stop.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

PROFILES = {
    "full": [
        (2.0, 0.0, 0.0, "stand"),
        (8.0, 0.4, 0.0, "forward 0.4 m/s"),
        (12.0, 0.2, 0.5, "forward + turn left"),
        (15.0, 0.3, 0.0, "forward 0.3 m/s"),
        (18.0, 0.0, 0.0, "stop"),
    ],
    "forward": [
        (2.0, 0.0, 0.0, "stand"),
        (8.0, 0.4, 0.0, "forward 0.4 m/s"),
        (9.0, 0.0, 0.0, "stop"),
    ],
}


class CmdVelPublisher(Node):
    def __init__(self):
        super().__init__("cmd_vel_publisher")
        self.declare_parameter("profile", "full")
        profile = self.get_parameter("profile").value
        self.sequence = PROFILES[profile]
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.phase_pub = self.create_publisher(String, "/demo_phase", 10)
        self.t0 = None
        self.phase = ""
        # 10 Hz on the (simulated) node clock.
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(f"cmd_vel_publisher up, profile={profile}")

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            if now <= 0:
                return  # wait for /clock
            self.t0 = now
        t = now - self.t0
        vx = omega = 0.0
        phase = "done"
        for t_end, s_vx, s_om, label in self.sequence:
            if t < t_end:
                vx, omega, phase = s_vx, s_om, label
                break
        msg = Twist()
        msg.linear.x = vx
        msg.angular.z = omega
        self.cmd_pub.publish(msg)
        if phase != self.phase:
            self.phase = phase
            self.phase_pub.publish(String(data=phase))
            self.get_logger().info(f"t={t:.1f}s phase={phase} vx={vx} omega={omega}")


def main():
    rclpy.init()
    node = CmdVelPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()

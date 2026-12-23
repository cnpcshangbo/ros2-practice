"""ROS2 node: MuJoCo quadruped (Unitree Go2) driven by /cmd_vel.

Dec 2026 practice project -- classical control only (trot foot-trajectory
gait + analytic IK + joint PD), no RL.

Subscriptions:
  /cmd_vel     geometry_msgs/Twist   body velocity command (vx, vy, omega)
  /demo_phase  std_msgs/String       label used for the video overlay
Publications:
  /odom        nav_msgs/Odometry     ground-truth pose/velocity from the
                                     simulator (labelled as such; a real
                                     robot would estimate this)
  /clock       rosgraph_msgs/Clock   simulation time (this node is the
                                     clock master)
  /joint_states sensor_msgs/JointState

The physics loop runs in the main thread and steps MuJoCo at 500 Hz,
spinning ROS callbacks between steps. Frames with a text overlay are
rendered offscreen (OSMesa) at `fps` and written as JPEGs for ffmpeg.
A CSV log (t, cmd, actual body velocity, pose) is written for metrics.
"""
import csv
import json
import math
import os

import numpy as np
import mujoco
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from quadruped_demo.gait import TrotController

JOINT_NAMES = [f"{leg}_{j}_joint" for leg in ("FL", "FR", "RL", "RR")
               for j in ("hip", "thigh", "calf")]


def yaw_of(quat_wxyz):
    w, x, y, z = quat_wxyz
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class QuadrupedController(Node):
    def __init__(self):
        super().__init__("quadruped_controller")
        self.declare_parameter("model_path", "model/scene.xml")
        self.declare_parameter("output_dir", "output")
        self.declare_parameter("duration", 19.0)     # sim seconds
        self.declare_parameter("kp", 150.0)
        self.declare_parameter("kd", 4.0)
        self.declare_parameter("gait_freq", 2.2)
        self.declare_parameter("render", True)
        self.declare_parameter("fps", 20)
        p = {k: self.get_parameter(k).value for k in
             ("model_path", "output_dir", "duration", "kp", "kd",
              "gait_freq", "render", "fps")}
        self.p = p
        os.makedirs(os.path.join(p["output_dir"], "frames"), exist_ok=True)

        self.model = mujoco.MjModel.from_xml_path(p["model_path"])
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.data.qpos[2] = 0.32
        self.gait = TrotController(freq=p["gait_freq"])
        self.cmd = (0.0, 0.0, 0.0)       # vx, vy, omega from /cmd_vel
        self.phase = "stand"
        self.prev_q_des = None

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(String, "/demo_phase", self.on_phase, 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)

        self.renderer = None
        if p["render"]:
            self.model.vis.global_.offwidth = 1280
            self.model.vis.global_.offheight = 960
            self.renderer = mujoco.Renderer(self.model, 720, 960)
            self.cam = mujoco.MjvCamera()
            self.cam.distance = 1.7
            self.cam.elevation = -18
            self.cam.azimuth = -125
        self.log_rows = []
        self.get_logger().info(
            f"quadruped_controller up: kp={p['kp']} kd={p['kd']} "
            f"gait_freq={p['gait_freq']} render={p['render']}")

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)

    def on_phase(self, msg):
        self.phase = msg.data

    def body_velocity(self):
        """Actual body-frame (vx, vy, omega) from simulator ground truth."""
        yaw = yaw_of(self.data.qpos[3:7])
        vx_w, vy_w = self.data.qvel[0], self.data.qvel[1]
        vx = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
        vy = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
        return vx, vy, self.data.qvel[5], yaw

    def publish_state(self, t):
        clock = Clock()
        clock.clock.sec = int(t)
        clock.clock.nanosec = int((t - int(t)) * 1e9)
        self.clock_pub.publish(clock)

        odom = Odometry()
        odom.header.stamp = clock.clock
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(self.data.qpos[0])
        odom.pose.pose.position.y = float(self.data.qpos[1])
        odom.pose.pose.position.z = float(self.data.qpos[2])
        odom.pose.pose.orientation.w = float(self.data.qpos[3])
        odom.pose.pose.orientation.x = float(self.data.qpos[4])
        odom.pose.pose.orientation.y = float(self.data.qpos[5])
        odom.pose.pose.orientation.z = float(self.data.qpos[6])
        vx, vy, om, _ = self.body_velocity()
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.angular.z = float(om)
        self.odom_pub.publish(odom)

        js = JointState()
        js.header.stamp = clock.clock
        js.name = JOINT_NAMES
        js.position = [float(v) for v in self.data.qpos[7:19]]
        js.velocity = [float(v) for v in self.data.qvel[6:18]]
        self.js_pub.publish(js)

    def render_frame(self, t, frame_idx):
        from PIL import Image, ImageDraw, ImageFont
        self.cam.lookat[:] = self.data.qpos[:3]
        self.renderer.update_scene(self.data, camera=self.cam)
        img = Image.fromarray(self.renderer.render())
        draw = ImageDraw.Draw(img, "RGBA")
        try:
            font = ImageFont.load_default(size=19)
            font_big = ImageFont.load_default(size=22)
        except TypeError:
            font = font_big = ImageFont.load_default()
        vx, vy, om, yaw = self.body_velocity()
        # Exponentially smoothed actuals for display: instantaneous body
        # velocity oscillates within each trot cycle.
        if not hasattr(self, "_disp"):
            self._disp = (vx, om)
        self._disp = (0.85 * self._disp[0] + 0.15 * vx,
                      0.85 * self._disp[1] + 0.15 * om)
        vx, om = self._disp
        draw.rectangle([0, 0, 960, 34], fill=(0, 0, 0, 170))
        draw.text((12, 6), "ROS2 practice demo, Dec 2026 | Unitree Go2 (MuJoCo) "
                           "trot gait, classical PD control",
                  fill=(255, 255, 255), font=font)
        draw.rectangle([0, 720 - 62, 960, 720], fill=(0, 0, 0, 170))
        draw.text((12, 720 - 56),
                  f"t={t:5.1f}s  phase: {self.phase}",
                  fill=(255, 220, 120), font=font_big)
        draw.text((12, 720 - 28),
                  f"cmd: vx={self.cmd[0]:+.2f} m/s, om={self.cmd[2]:+.2f} rad/s"
                  f"   actual: vx={vx:+.2f} m/s, om={om:+.2f} rad/s"
                  f"   pos=({self.data.qpos[0]:.2f},{self.data.qpos[1]:.2f}) m"
                  f"   yaw={math.degrees(yaw):.0f} deg",
                  fill=(255, 255, 255), font=font)
        img.save(os.path.join(self.p["output_dir"], "frames",
                              f"frame_{frame_idx:05d}.jpg"), quality=88)

    def run(self):
        dt = self.model.opt.timestep          # 0.002 s (500 Hz physics)
        steps = int(self.p["duration"] / dt)
        frame_every = int(round(1.0 / (self.p["fps"] * dt)))
        frame_idx = 0
        for i in range(steps):
            t = i * dt
            rclpy.spin_once(self, timeout_sec=0)
            vx, vy, om = self.cmd
            q_des = np.array(self.gait.joint_targets(vx, vy, om, dt))
            if self.prev_q_des is None:
                qd_des = np.zeros(12)
            else:
                qd_des = (q_des - self.prev_q_des) / dt
            self.prev_q_des = q_des
            tau = (self.p["kp"] * (q_des - self.data.qpos[7:19])
                   + self.p["kd"] * (qd_des - self.data.qvel[6:18]))
            self.data.ctrl[:] = np.clip(
                tau, self.model.actuator_ctrlrange[:, 0],
                self.model.actuator_ctrlrange[:, 1])
            mujoco.mj_step(self.model, self.data)

            if i % 10 == 0:                    # 50 Hz clock/odom/log
                self.publish_state(t)
                bvx, bvy, bom, yaw = self.body_velocity()
                self.log_rows.append(
                    [round(t, 3), vx, vy, om, round(bvx, 4), round(bvy, 4),
                     round(bom, 4), round(float(self.data.qpos[0]), 4),
                     round(float(self.data.qpos[1]), 4),
                     round(float(self.data.qpos[2]), 4),
                     round(math.degrees(yaw), 2), self.phase])
            if self.renderer is not None and i % frame_every == 0:
                self.render_frame(t, frame_idx)
                frame_idx += 1
        self.save_outputs(frame_idx)

    def save_outputs(self, n_frames):
        out = self.p["output_dir"]
        with open(os.path.join(out, "log.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "cmd_vx", "cmd_vy", "cmd_omega", "actual_vx",
                        "actual_vy", "actual_omega", "x", "y", "z",
                        "yaw_deg", "phase"])
            w.writerows(self.log_rows)
        rows = self.log_rows
        # Steady-state forward tracking: last 2 s of the 0.4 m/s phase
        # (t in [6, 8] for both profiles).
        fwd = [r for r in rows if 6.0 <= r[0] <= 8.0]
        metrics = {
            "gait_freq_hz": self.p["gait_freq"], "kp": self.p["kp"],
            "kd": self.p["kd"], "duration_s": self.p["duration"],
            "frames_rendered": n_frames,
            "final_x_m": rows[-1][7], "final_y_m": rows[-1][8],
            "final_z_m": rows[-1][9], "final_yaw_deg": rows[-1][10],
            "distance_travelled_m": round(sum(
                math.hypot(rows[i][7] - rows[i - 1][7],
                           rows[i][8] - rows[i - 1][8])
                for i in range(1, len(rows))), 3),
            "fwd_cmd_vx": 0.4,
            "fwd_steady_actual_vx_mean": round(
                sum(r[4] for r in fwd) / len(fwd), 4) if fwd else None,
            "fwd_steady_vx_rmse": round(math.sqrt(
                sum((r[4] - 0.4) ** 2 for r in fwd) / len(fwd)), 4) if fwd else None,
        }
        with open(os.path.join(out, "metrics.json"), "w") as f:
            json.dump(metrics, f, indent=2)
        self.get_logger().info(f"done: {json.dumps(metrics)}")


def main():
    rclpy.init()
    node = QuadrupedController()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()

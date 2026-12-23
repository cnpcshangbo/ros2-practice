# 01 — 7-DOF arm pick-and-place in ROS 2

> **ROS2 practice project, Dec 2026.** This is a hands-on exercise built in
> December 2026 to practice ROS 2. It is **not** prior work experience, not a
> product, and not connected to any real robot. The arm model is a simplified,
> hand-written **Kinova Gen3-inspired** chain (alternating Z/Y joint axes,
> ~0.9 m reach, round-number link lengths) — it is **not** Kinova's official
> kortex URDF and must not be used to control real hardware.

![poster](output/poster.png)

## What it does

Two real ROS 2 (Jazzy, `rclpy`) nodes run in the official
`ros:jazzy-ros-base` Docker image:

```
+------------------------+   /arm/ee_target    +------------------------+
| trajectory_publisher   |  PoseStamped 20 Hz  | arm_controller         |
| 8-segment Cartesian    | ------------------> | damped-least-squares   |
| pick-and-place path,   |   /arm/phase        | position IK (7-DOF,    |
| cosine easing          |  String ----------> | redundant) + FK        |
+------------------------+                     +-----------+------------+
                                                           |
                              /joint_states  JointState <--+
                              /arm/ee_pose   PoseStamped <-+
                              /arm/ik_error_m Float64    <-+
```

The tool tip moves above a cube at (0.45, −0.25), descends, "grasps"
(position only — there is no gripper model), lifts, transfers across to
(0.45, +0.25), places, retreats, and returns toward home. The controller
solves IK for every 20 Hz target, publishes `/joint_states`, and logs every
step to `output/run_log.csv`. The video is rendered from that log, so it
shows the exact joint solutions the controller published.

Kinematics (`kinova_arm_demo/kinematics.py`, no ROS dependency):

- **FK** — compose `Rot(axis_i, q_i) · Trans(offset_i)` down the chain
  (the same bookkeeping as a DH table, written as explicit axis/offset lists).
- **IK** — geometric Jacobian `J_i = axis_i × (p_ee − p_i)`, damped least
  squares `dq = Jᵀ(JJᵀ + λ²I)⁻¹e`, plus a null-space term pulling the posture
  toward home (redundancy resolution). Seeded from the previous solution, so
  tracking a moving target is smooth. **Position-only**: tool orientation is
  not controlled, so the wrist-roll joint stays near zero.
- A finite-difference check of the Jacobian is in `test/test_kinematics.py`.

## How to run

### Option A — as actually run here (Linux host + Docker)

```bash
cd ~/workspace/ros2-practice/01-kinova-arm
bash scripts/run_on_Linux host.sh     # rsync to a Linux host, docker run, copy output/ back
python3 tools/make_video.py     # render mp4 + plots from output/run_log.csv (VM: numpy/matplotlib/ffmpeg)
```

### Option B — any machine with Docker

```bash
cd 01-kinova-arm
docker pull ros:jazzy-ros-base
docker run --rm -v "$PWD":/demo ros:jazzy-ros-base bash /demo/scripts/run_inside_container.sh
python3 tools/make_video.py
```

Note: `ros:jazzy-ros-base` ships `rclpy` and the message packages but **no
colcon**, so `run_inside_container.sh` puts the package on `PYTHONPATH` and
starts the nodes as modules (`python3 -m kinova_arm_demo.arm_controller`).
That is still real ROS 2 — same nodes, topics, and DDS discovery
(`ros2 node list` / `ros2 topic echo` output is in `output/docker_run.log`).

### Option C — colcon workspace (full ROS 2 install)

```bash
cd ros2_ws && colcon build && source install/setup.bash
ros2 launch kinova_arm_demo arm_demo.launch.py log_csv:=/tmp/arm_run_log.csv
```

(This route is provided for completeness; the recorded run used Option A.)

### Kinematics check only (no ROS)

```bash
PYTHONPATH=ros2_ws/src/kinova_arm_demo \
  python3 ros2_ws/src/kinova_arm_demo/test/test_kinematics.py
```

## Files

| Path | What |
|---|---|
| `ros2_ws/src/kinova_arm_demo/kinova_arm_demo/kinematics.py` | FK, geometric Jacobian, DLS IK |
| `ros2_ws/src/kinova_arm_demo/kinova_arm_demo/trajectory_publisher.py` | node: Cartesian path → `/arm/ee_target`, `/arm/phase` |
| `ros2_ws/src/kinova_arm_demo/kinova_arm_demo/arm_controller.py` | node: IK → `/joint_states`, `/arm/ee_pose`, CSV log |
| `ros2_ws/src/kinova_arm_demo/launch/arm_demo.launch.py` | launch file (colcon route) |
| `ros2_ws/src/kinova_arm_demo/test/test_kinematics.py` | FK/Jacobian/IK checks |
| `urdf/gen3_inspired_7dof.urdf` | simplified URDF matching `kinematics.py` exactly (cylinder visuals, placeholder inertias) |
| `scripts/run_on_Linux host.sh` | sync + Docker run on a Linux host + copy results back |
| `scripts/run_inside_container.sh` | node startup + `ros2 node/topic` evidence inside the container |
| `tools/make_video.py` | render video/plots from `output/run_log.csv` |
| `output/kinova_arm_demo.mp4` | demo video, 1280×720, 15 fps, ~22 s, phase overlay |
| `output/poster.png` | representative frame (transfer phase) |
| `output/ee_trajectory.png` | commanded vs actual EE path + IK error over time |
| `output/run_log.csv` | per-target log: target, EE, 7 joints, IK error (447 rows) |
| `output/docker_run.log`, `publisher.log`, `controller.log` | run evidence |

## Recorded run (2026-12-22, Option A)

- Image: `ros:jazzy-ros-base` (883 MB) on a Linux host; `ROS_DISTRO=jazzy`,
  `rclpy` import OK; kinematics self-check passed inside the container.
- `ros2 node list` during the run: `/arm_controller`, `/trajectory_publisher`.
- `ros2 topic echo /joint_states --once` returned `joint_1…joint_7` with live
  positions; `/arm/ee_pose --once` returned the tool tip at the grasp point.
- **447 targets tracked at 20 Hz over 22.3 s; max IK residual 0.100 mm,
  mean 0.033 mm** (`output/run_log.csv`, `output/ee_trajectory.png`).
- Both nodes exited 0; the publisher ends by publishing phase `done`, which
  makes the controller write the CSV and shut down.

## Honest limitations / next steps

- Simplified model, position-only IK, no gripper, no dynamics, no collision
  checking, no MoveIt 2, no RViz/Gazebo (headless Docker + matplotlib instead).
- Joint limits are a symmetric ±2.6 rad placeholder, not Gen3 limits.
- Natural next exercises: orientation IK (6-DOF task), MoveIt 2 planning,
  `robot_state_publisher` + RViz with this URDF, an action server instead of
  a topic for the trajectory, and rosbag recording.

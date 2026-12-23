#!/bin/bash
# Runs INSIDE the official ros:jazzy-ros-base container (real ROS 2 Jazzy).
# ROS2 practice project, Dec 2026.
# The ros-base image ships rclpy + message packages but no colcon, so the
# package is put on PYTHONPATH and the nodes are started as modules. The
# same code builds under colcon in a full ROS 2 workspace (package.xml /
# setup.py / launch file are provided).
set +u  # /opt/ros/jazzy/setup.bash references unset vars; -u breaks it
source /opt/ros/jazzy/setup.bash
set -u
export PYTHONPATH="/demo/ros2_ws/src/kinova_arm_demo:${PYTHONPATH:-}"
mkdir -p /demo/output

echo "=== ROS 2 distro ==="
echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"
python3 -c "import rclpy; print('rclpy import OK')"

echo "=== kinematics self-check (inside container) ==="
python3 /demo/ros2_ws/src/kinova_arm_demo/test/test_kinematics.py

echo "=== starting arm_controller ==="
python3 -m kinova_arm_demo.arm_controller --ros-args \
  -p log_csv:=/demo/output/run_log.csv \
  > /demo/output/controller.log 2>&1 &
CTRL_PID=$!
sleep 3

echo "=== ros2 node list ==="
ros2 node list || true
echo "=== ros2 topic list ==="
ros2 topic list || true

echo "=== starting trajectory_publisher (background, ~22 s) ==="
python3 -m kinova_arm_demo.trajectory_publisher \
  > /demo/output/publisher.log 2>&1 &
PUB_PID=$!
sleep 4
echo "=== ros2 node list (both nodes up) ==="
ros2 node list || true
echo "=== ros2 topic echo /joint_states --once ==="
timeout 8 ros2 topic echo /joint_states --once || true
echo "=== ros2 topic echo /arm/ee_pose --once ==="
timeout 8 ros2 topic echo /arm/ee_pose --once || true
wait "$PUB_PID"
echo "publisher exit code: $?"

# Controller shuts itself down on phase=done; wait for it (max 15 s).
for _ in $(seq 1 30); do
  kill -0 "$CTRL_PID" 2>/dev/null || break
  sleep 0.5
done
if kill -0 "$CTRL_PID" 2>/dev/null; then
  echo "WARNING: controller still running, killing it"
  kill "$CTRL_PID" || true
fi
wait "$CTRL_PID" 2>/dev/null
echo "controller exit code: $?"

echo "=== publisher.log ==="
cat /demo/output/publisher.log
echo "=== controller.log (tail) ==="
tail -n 25 /demo/output/controller.log
echo "=== run_log.csv ==="
wc -l /demo/output/run_log.csv
head -n 3 /demo/output/run_log.csv
tail -n 2 /demo/output/run_log.csv

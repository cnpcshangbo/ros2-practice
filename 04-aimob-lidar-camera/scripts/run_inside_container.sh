#!/bin/bash
# Runs INSIDE ros:jazzy-ros-base (real ROS 2 Jazzy). ROS2 practice, Dec 2026.
# ros-base has no colcon, so the package goes on PYTHONPATH and nodes run
# as modules; package.xml/setup.py/launch are provided for a colcon build
# in a full workspace.
set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID=142  # isolate from other ROS graphs on the host
export PYTHONPATH="/demo/ros2_ws/src/aimob_lidar_camera:${PYTHONPATH:-}"
mkdir -p /demo/output
rm -rf /demo/output/bag

echo "=== ROS 2 distro ==="
echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"
python3 -c "import rclpy, message_filters; print('rclpy + message_filters OK')"
ros2 bag --help >/dev/null 2>&1 && echo "ros2 bag OK" || echo "ros2 bag MISSING"

echo "=== scene self-check ==="
python3 /demo/ros2_ws/src/aimob_lidar_camera/test/test_scene.py

echo "=== starting sync_monitor_node ==="
python3 -m aimob_lidar_camera.sync_monitor_node --ros-args \
  -p log_csv:=/demo/output/sync_log.csv \
  > /demo/output/sync_monitor.log 2>&1 &
MON_PID=$!

echo "=== starting rosbag2 record (14 s) ==="
timeout 14 ros2 bag record -o /demo/output/bag --compression-mode file --compression-format zstd \
  /points /camera/image_raw /camera/camera_info /sync/status \
  > /demo/output/rosbag.log 2>&1 &
BAG_PID=$!
sleep 2

echo "=== starting synthetic_sensor_node (12 s) ==="
python3 -m aimob_lidar_camera.synthetic_sensor_node --ros-args \
  -p duration_s:=12.0 > /demo/output/sensor.log 2>&1 &
SEN_PID=$!
sleep 4

echo "=== ros2 node list ===";  ros2 node list || true
echo "=== ros2 topic list ==="; ros2 topic list || true
echo "=== ros2 topic info /points ==="; ros2 topic info /points || true
echo "=== ros2 topic hz /points ==="
timeout 5 ros2 topic hz /points || true
echo "=== ros2 topic echo /sync/status --once ==="
timeout 8 ros2 topic echo /sync/status --once || true

wait "$SEN_PID"; echo "sensor exit code: $?"
wait "$BAG_PID"; echo "rosbag exit code: $? (124=timeout stop, expected)"
kill "$MON_PID" 2>/dev/null || true
wait "$MON_PID" 2>/dev/null; echo "monitor exit code: $?"

echo "=== ros2 bag info ==="
ros2 bag info /demo/output/bag || true
echo "=== sync_log.csv ==="
wc -l /demo/output/sync_log.csv; head -n 4 /demo/output/sync_log.csv
tail -n 2 /demo/output/sync_log.csv
echo "=== sensor.log (tail) ==="; tail -n 6 /demo/output/sensor.log
echo "=== sync_monitor.log (tail) ==="; tail -n 6 /demo/output/sync_monitor.log
echo "=== bag files ==="; ls -lh /demo/output/bag

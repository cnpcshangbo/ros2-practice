#!/usr/bin/env bash
# ROS2 practice demo, Dec 2026: simulated depth -> PointCloud2 + detections.
# Runs the publisher node and the subscriber inside ros:jazzy-ros-base,
# captures `ros2 topic list -v` and one /detections message as evidence,
# and leaves results/ros2_detections.jsonl + results/ros2_run.log.
# Usage: ./run_ros2_docker.sh [frames] [rate_hz]     (defaults 60, 5)
set -euo pipefail
cd "$(dirname "$0")"
FRAMES="${1:-60}"
RATE="${2:-5}"
case "$RATE" in *.*) ;; *) RATE="$RATE.0" ;; esac   # rclpy DOUBLE parameter
TIMEOUT=$(python3 -c "print(int($FRAMES / $RATE) + 30)")
mkdir -p results
docker run --rm -v "$PWD:/work" -w /work ros:jazzy-ros-base bash -c "
  set -o pipefail
  source /opt/ros/jazzy/setup.bash
  echo '=== ros2 depth-camera practice demo (Dec 2026, simulated depth) ==='
  python3 src/ros2_detection_listener.py --expected $FRAMES \
      --timeout $TIMEOUT --output results/ros2_detections.jsonl &
  LISTENER=\$!
  sleep 2
  python3 src/ros2_depth_node.py --ros-args \
      -p rate_hz:=$RATE -p max_frames:=$FRAMES &
  NODE=\$!
  sleep 4
  echo '--- ros2 topic list -v ---'
  ros2 topic list -v 2>&1 | tee results/ros2_topic_list.txt
  echo '--- ros2 topic echo --once --full-length /detections ---'
  timeout 10 ros2 topic echo --once --full-length /detections 2>&1 \
      | tee results/ros2_detections_echo.txt | head -c 2000; echo
  wait \$NODE; NODE_RC=\$?
  wait \$LISTENER; LISTENER_RC=\$?
  echo \"node_rc=\$NODE_RC listener_rc=\$LISTENER_RC\"
  exit \$LISTENER_RC
" 2>&1 | tee results/ros2_run.log

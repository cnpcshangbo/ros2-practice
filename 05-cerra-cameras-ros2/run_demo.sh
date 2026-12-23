#!/usr/bin/env bash
# Run the CERRA-cameras ROS2 practice prototype in an isolated container.
# Local only: simulated sources, no production traffic, nothing deployed.
# Usage (on a host with docker + ros:jazzy-ros-base, e.g. a Linux host):
#   bash run_demo.sh [seconds]
set -euo pipefail
cd "$(dirname "$0")"
SECONDS_RUN="${1:-14}"
mkdir -p frames evidence
docker run --rm \
  -v "$PWD/cerra_ros2:/work/cerra_ros2:ro" \
  -v "$PWD/frames:/work/frames" \
  -v "$PWD/evidence:/work/evidence" \
  -e RECORDER_OUT=/work/frames -e RECORDER_SECONDS="$SECONDS_RUN" \
  -e ROS_DOMAIN_ID=47 \
  ros:jazzy-ros-base bash -c '
    source /opt/ros/jazzy/setup.bash
    cd /work/cerra_ros2
    python3 bridge_node.py   > /work/evidence/bridge.log   2>&1 &
    python3 detector_node.py > /work/evidence/detector.log 2>&1 &
    sleep 3
    ros2 daemon stop >/dev/null 2>&1 || true
    sleep 3
    { echo "== ros2 node list"; ros2 node list
      echo "== ros2 topic list"; ros2 topic list
      echo "== topic hz (3 s each)"
      for t in /cerra/cam_mckeldin/image_raw /cerra/cam_kim/image_raw \
               /cerra/cam_bosch/image_raw \
               /cerra/cam_kim/image_annotated /cerra/cam_kim/detections; do
        echo "-- $t"; timeout 4 ros2 topic hz "$t" 2>/dev/null | head -3
      done
      echo "== one detections msg"
      timeout 5 ros2 topic echo --once /cerra/cam_kim/detections
    } > /work/evidence/ros2_topics.txt 2>&1
    python3 recorder_node.py > /work/evidence/recorder.log 2>&1
    echo recorder-done
  '
echo "frames: $(ls frames/*.ppm 2>/dev/null | wc -l)  stats: frames/stats.json"

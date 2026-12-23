#!/usr/bin/env bash
# Run the quadruped demo inside a ros:jazzy-ros-base container.
# Dec 2026 practice project. Usage (from this directory, on a machine
# with Docker):
#   ./run_in_docker.sh                 # full demo + video
#   ./run_in_docker.sh compare         # gait-freq comparison, no video
set -euo pipefail
cd "$(dirname "$0")"
MODE="${1:-demo}"

docker run --rm -v "$PWD":/work -w /work \
  -e MUJOCO_GL=osmesa ros:jazzy-ros-base bash -c "
set -e
apt-get update -qq
apt-get install -y -qq libosmesa6 libegl1 python3-pip ffmpeg > /dev/null
pip install -q --break-system-packages mujoco numpy pillow
source /opt/ros/jazzy/setup.bash
mkdir -p /tmp/ws/src
mkdir -p /tmp/ws/src/quadruped_demo_pkg
cp -r /work/quadruped_demo /work/launch /work/resource /work/package.xml /work/setup.py /work/setup.cfg /tmp/ws/src/quadruped_demo_pkg/
cd /tmp/ws && colcon build --packages-select quadruped_demo > /tmp/colcon.log 2>&1 \
  && echo 'colcon build OK' || { tail -20 /tmp/colcon.log; exit 1; }
source /tmp/ws/install/setup.bash
cd /work
if [ '$MODE' = 'compare' ]; then
  for f in 1.8 2.2 2.8; do
    echo \"=== gait_freq=\$f ===\"
    timeout 120 ros2 launch quadruped_demo demo.launch.py \
      profile:=forward duration:=10.0 render:=false \
      gait_freq:=\$f output_dir:=output_freq\$f > /tmp/run_\$f.log 2>&1 || true
    cat output_freq\$f/metrics.json
  done
else
  timeout 600 ros2 launch quadruped_demo demo.launch.py \
    output_dir:=output > output/run_demo.log 2>&1 || true
  tail -30 output/run_demo.log
  cat output/metrics.json output/monitor_summary.json
  ffmpeg -y -loglevel error -framerate 20 \
    -i output/frames/frame_%05d.jpg \
    -c:v libx264 -pix_fmt yuv420p -r 20 quadruped_demo.mp4
  ls -lh quadruped_demo.mp4
fi
"

# Depth-camera obstacle detection — ROS2 practice demo

> **Honest label: this is a Dec 2026 practice project** (started 2026-12-22
> as ROS/ROS2 hands-on practice). It is **not** past work experience.
> The RGB-D input is **simulated depth** rendered by analytic ray casting
> in [`src/scene.py`](src/scene.py) — no real depth camera and no public
> dataset were used. Everything below was actually run on 2026-12-22;
> the logs in `results/` are the evidence.

![poster](results/poster.png)

Video: [`results/depth_camera_demo.mp4`](results/depth_camera_demo.mp4)
(8.0 s, 1280×800, 20 fps, 160 frames, H.264, 5.4 MB) — left: simulated RGB
with detection boxes + simulated depth; right: point-cloud top view
(ground plane green, obstacles coloured) and per-obstacle distance /
azimuth / height. The magenta box moves left→right and is occluded by the
orange crate around t≈2 s; the camera drifts forward 0.45 m over the clip.

## What it does

```
simulated RGB-D (320x240, fx=fy=280 px, camera height 1.2 m, pitch 8 deg)
  -> depth back-projection to point cloud (optical frame x-right/y-down/z-fwd)
  -> voxel downsample (3 cm)
  -> RANSAC ground-plane fit (3 cm inlier band, up-direction prior so the
     back wall is not picked, plausible camera height 0.4-2.2 m, SVD refit)
  -> height gate: keep points 0.06-1.7 m above the plane, range 0.3-6.0 m
  -> connected-components clustering over 9 cm voxels (26-neighbourhood)
  -> per obstacle: visible-surface bbox, centroid, nearest-point distance,
     centroid range, azimuth, height above ground
```

Pure numpy (no Open3D / scipy / OpenCV), so the identical pipeline code
runs on the host and inside the ROS2 container.

### ROS2 interface (real ROS2, `ros:jazzy-ros-base` in Docker)

Publisher node `depth_obstacle_node` (`src/ros2_depth_node.py`, rclpy),
frame_id `camera_depth_optical_frame`:

| Topic | Type | Content |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | rgb8, simulated |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 32FC1, depth in metres (optical Z) |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | K from the simulated intrinsics |
| `/camera/depth/points` | `sensor_msgs/PointCloud2` | xyz float32, voxel-downsampled cloud |
| `/detections` | `std_msgs/String` | JSON: plane + obstacle list |
| `/obstacle_markers` | `visualization_msgs/MarkerArray` | bbox cubes for RViz |

Subscriber `src/ros2_detection_listener.py` records `/detections` to
JSONL and counts `/camera/depth/points` messages. Parameters:
`rate_hz` (default 5.0), `max_frames` (default 60, 0 = until Ctrl-C).
The scene loops every 8 s. These are plain rclpy scripts run directly —
not a colcon package, no launch file, no TF tree (frame_id only). That is
the honest scope of this exercise.

## Data source (simulated, stated plainly)

`src/scene.py` ray-casts a ground plane (checkerboard), a back wall at
7 m, four boxes and one sphere; one box moves, the camera sways/drifts.
Depth is optical-frame Z with Gaussian noise
(σ = 0.003 + 0.0008·Z² m) and ~1% random dropouts (depth = 0). No flying
pixels, multipath, or material effects are modelled, so detection numbers
are optimistic versus a real sensor. Ground truth (object centres/sizes)
is known exactly, which is why this route was chosen over downloading a
public RGB-D dataset for a first exercise.

One frame is saved in [`data/sample_frame.npz`](data/sample_frame.npz)
(`rgb` 240×320×3 uint8, `depth_m` 240×320 float32, intrinsics and ground
truth as JSON strings, plus a `source` field repeating the simulated-data
label), with [`data/sample_rgb.png`](data/sample_rgb.png) and
[`data/sample_depth.png`](data/sample_depth.png) for eyeballing.

## How to run

ROS2 in Docker (any machine with Docker; this was run on a local GPU
workstation that already had the image):

```bash
./run_ros2_docker.sh 60 5     # 60 frames at 5 Hz: publisher + listener
# writes results/ros2_detections.jsonl, results/ros2_topic_list.txt,
#        results/ros2_detections_echo.txt, results/ros2_run.log
```

No-ROS quick check (host Python + numpy only):

```bash
python3 src/run_local_demo.py --save-sample
```

Regenerate the video (host needs Pillow + ffmpeg; ~100 s for 160 frames):

```bash
python3 src/make_video.py --seconds 8 --fps 20
```

## Results actually observed (2026-12-22)

ROS2 run (`results/ros2_run.log`, 60 frames at 5 Hz in
`ros:jazzy-ros-base`): listener received **60/60 `/detections`** messages
and recorded **58 PointCloud2** messages; **5 obstacles in every frame**
(the 5 simulated objects); RANSAC plane height **1.199–1.200 m** against
the true camera height 1.200 m; plane inliers 52–66% of the downsampled
cloud (11.3k–14.0k points from ~35.7k–36.2k raw points); nearest obstacle
1.60–1.91 m over the run. `ros2 topic list -v` output is in
`results/ros2_topic_list.txt`.

Local check at t = 4.0 s (plane height 1.200 m, normal error 0.026° vs
the true up vector): nearest-point distances 1.72 / 1.96 / 2.90 / 3.90 /
4.49 m for the five obstacles, versus ground-truth centre ranges
2.03 / 2.48 / 3.31 / 4.31 / 4.83 m — consistently ~0.3–0.5 m closer, as
expected, because the reported distance/bbox describe the **visible front
surface**, not the object centre. Heights recovered: 0.41 / 0.70 / 0.60 /
1.10 / 0.60 m (true: 0.40 / 0.70 / 0.60 / 1.10 / 0.60 m).

## Limitations / not done

- Simulated input only; no real camera driver, no dataset evaluation.
- No tracking: obstacle ids are re-sorted by distance each frame, so ids
  are not persistent identities. No classification — geometry only.
- Occlusion shrinks the visible-surface bbox (e.g. the moving box at
  t≈2 s is mostly behind the crate; its reported bbox height collapses
  while `height_above_ground_m` stays correct from the visible top).
- Objects closer than ~5 cm surface-to-surface merge into one cluster at
  the 9 cm clustering voxel; ground is first visible at ~2.0 m given the
  camera height/pitch/FOV (near blind zone, annotated in the video).
- Plain rclpy scripts, not a colcon package; no launch file, no TF,
  detections as JSON-in-String rather than a custom message type.

## Files

```
src/scene.py                    simulated RGB-D generator (+ ground truth)
src/pipeline.py                 depth->cloud, RANSAC plane, clustering
src/ros2_depth_node.py          rclpy publisher node
src/ros2_detection_listener.py  rclpy subscriber / JSONL recorder
src/run_local_demo.py           no-ROS check + sample-frame export
src/make_video.py               demo video renderer (host only)
run_ros2_docker.sh              publisher+listener inside ros:jazzy-ros-base
data/sample_frame.npz           one simulated RGB-D frame + ground truth
data/sample_rgb.png, sample_depth.png
results/depth_camera_demo.mp4   8 s demo video
results/poster.png              mid-clip frame
results/ros2_run.log            ROS2 run log (60 frames, 5 Hz)
results/ros2_detections.jsonl   60 detection records from the listener
results/ros2_topic_list.txt     ros2 topic list -v during the run
results/ros2_detections_echo.txt  one /detections message via ros2 topic echo
```

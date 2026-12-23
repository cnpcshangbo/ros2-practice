# LiDAR + camera collection node — ROS 2 practice (Dec 2026)

Practice project, built 2026-12-22. Synthetic scene only; no lab
recordings were used and nothing was deployed on any lab machine.

A ROS 2 version of a roadside LiDAR-plus-camera collection pattern:
`/points` (PointCloud2) + `/camera/image_raw` at 10 Hz,
ApproximateTimeSynchronizer pairing, rosbag2 recording.
Verified run (ROS 2 Jazzy, Docker): 460 bag messages, 115/115
synchronized pairs over 11.5 s. QoS lesson: best-effort image QoS
recorded only 16/115 frames in the bag; reliable QoS recorded 115/115.

Run: see `scripts/` for the Docker entry point; the synthetic
publisher, sync node and recorder are under `ros2_ws/src/`.

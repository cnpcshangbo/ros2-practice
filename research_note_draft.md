# ROS 2 practice, in public: five small systems, built and measured (Dec 2026)

*Draft - not published. Practice projects started 2026-12-22, labeled as such.
Nothing here is past production experience; the experience line below is.*

## Why

A robotics company asked about my ROS/ROS 2 and physical-robot experience.
The honest answer: ROS 1 on real hardware since my 2013 master's thesis,
ROS 2 newer. So I built five small ROS 2 systems in public and measured
them, the same way I evaluate perception: define the measurement first.

## Experience line (real, dated)

- 2013, M.Eng. thesis, Northeastern University (China): "SLAM Research
  Based on ROS and Indoor Quadrotor" - Hector SLAM + ROS navigation stack
  integration and tuning on an indoor quadrotor. Package integration, not
  SLAM algorithm research.
- 2020-2022, Missouri S&T BIRDS: bridge-inspection flying robot, UAV
  guidance, clamping robot, ROS/NVIDIA Jetson integration, vision-based
  non-GPS flight near structures. U.S. Patent 12,296,994 B2 (co-inventor).
- 2022-2024, CCNY inspection robot: defect-detection CNNs/UNet, the iPad
  teleoperation interface, and data collection, with a small part in robot
  control (IEEE T-ASE 2025). Extended the defect model from crack to
  spalling and stain and deployed it as a containerized AWS Lambda
  service.
- Vaughn College MCE 355: Kinova arm course - DH, FK/IK, dynamics, and the
  interface students used to move the arm to a target pose.
- CCNY AIMOB roadside sensing: Ouster OS-1-128 LiDAR + Axis camera
  collection (sessions archived to MinIO; recording stopped 2026-04-17,
  verified read-only 2026-12-22).
- CERRA (UMD): live platform with three camera collectors feeding
  detection and counting for Maryland highway-safety work.

## The five practice systems (all ROS 2 Jazzy, Docker, Dec 2026)

1. Kinova-style 7DOF arm (`01-kinova-arm/`): trajectory publisher at
   20 Hz, damped-least-squares IK controller, joint_states/ee_pose topics.
   447 targets tracked, max IK error 0.100 mm. Simplified Gen3-inspired
   model, position IK only - stated plainly.
2. Depth camera (`02-depth-camera/`): simulated RGB-D, RANSAC ground
   plane, obstacle clustering, PointCloud2 + detections topics. 5/5
   obstacles per frame, plane height error under 1 mm against sim truth.
   Simulated input, labeled everywhere.
3. Quadruped (`03-quadruped/`): Unitree Go2 model (MuJoCo Menagerie),
   /cmd_vel trot gait, classical control, no RL. Forward segment tracked
   0.42 vs 0.40 m/s commanded; gait-frequency sweep 1.8/2.2/2.8 Hz with
   RMSE 0.101/0.058/0.041. Open-loop, flat ground - stated plainly.
4. LiDAR + camera collection node (`04-aimob-lidar-camera/`): the ROS 2
   version of the AIMOB collection pattern - /points + /camera/image_raw
   at 10 Hz, ApproximateTimeSynchronizer, rosbag2 (460 messages, 115/115
   pairs matched). Synthetic scene; real-machine deployment pending lab
   approval. QoS lesson recorded: best-effort image QoS lost most frames
   in the bag, reliable fixed it.
5. CERRA camera bridge (`05-cerra-cameras-ros2/`): three camera
   collectors republished as ROS 2 image topics with a detector node,
   local prototype only, production untouched. Simulated sources matching
   the three real scenes; production plan is a sidecar consumer that adds
   no egress.

Each directory has code, README with exact run commands, measured
evidence, and a video with overlays.

## What this does and does not claim

Does: current, verifiable ROS 2 building - nodes, topics, QoS, time sync,
rosbag2, launch, Docker deployment, and honest measurement of each.
Does not: years of ROS 2 production shipping. That gap is the reason for
building in public instead of claiming it on a resume.

# Quadruped /cmd_vel demo — ROS2 practice project (Dec 2026)

**Honest label:** this is a practice project built in December 2026 to learn
ROS2 hands-on (nodes, topics, launch files, sim time). It is *not* past
professional experience. The controller is **classical control only** —
trot foot-trajectory gait + analytic IK + joint PD. No reinforcement
learning, no learned policy anywhere.

A Unitree Go2 quadruped in MuJoCo walks under `geometry_msgs/Twist`
commands on `/cmd_vel`: stand → forward 0.4 m/s → forward + turn left
(0.2 m/s, 0.5 rad/s) → forward 0.3 m/s → stop, with real stepping
(diagonal trot pairs, swing/stance foot trajectories), not sliding.

Video: [`quadruped_demo.mp4`](quadruped_demo.mp4) (19 s, 960×720, 20 fps;
overlay shows phase, commanded vs actual velocity, position, yaw).

## Architecture

```
                 /cmd_vel (Twist, 10 Hz)
  cmd_vel_publisher ───────────────────► quadruped_controller
        │  /demo_phase (String)                │  MuJoCo Go2, 500 Hz physics
        └─────────────────────────────────────►│  trot gait + IK + PD torque
                                               │  renders frames + overlay
  odom_monitor ◄── /odom (Odometry, 50 Hz) ────┤
               ◄── /cmd_vel ───────────────────┤
                     /clock (controller is     │
                             clock master) ────┘
                     /joint_states (50 Hz)
```

- **`cmd_vel_publisher`** — publishes the command sequence above
  (profile `full`, or `forward` for comparison runs). Runs on sim time
  (`use_sim_time`), so the sequence stays locked to physics even though
  offscreen rendering makes wall time run slower.
- **`quadruped_controller`** — subscribes `/cmd_vel`; each physics step
  converts (vx, vy, ω) to per-leg foot targets (Raibert-style stride:
  each leg's stride includes the tangential velocity ω×r of its hip, so
  turning comes from differential stride length), analytic IK
  (abduction + 2-link sagittal chain), and joint PD torque
  (Kp=150, Kd=4, with desired joint-velocity feedforward).
  Publishes `/odom`, `/joint_states`, `/clock`; writes `log.csv`,
  `metrics.json`, and overlay frames.
- **`odom_monitor`** — independent subscriber proving topics flow between
  processes; counts `/cmd_vel` and `/odom` messages, writes
  `monitor_summary.json`.

`/odom` is simulator ground truth (labelled as such in the code); a real
robot would estimate this from encoders/IMU. There is no state
estimation, no terrain adaptation, and no feedback on body velocity —
the gait is open-loop apart from joint PD, with one calibrated
`stride_gain=1.4` compensating foot slip + PD tracking lag (without it
the robot reaches only ~0.27 m/s for a 0.4 m/s command).

## How to run

Needs Docker (tested with `ros:jazzy-ros-base`, ROS2 Jazzy):

```bash
./run_in_docker.sh            # full demo: builds the package with colcon,
                              # launches 3 nodes, renders, encodes mp4
./run_in_docker.sh compare    # gait-frequency comparison (no rendering)
```

The script installs MuJoCo/NumPy/Pillow/ffmpeg + OSMesa inside the
container, `colcon build`s this package, and runs
`ros2 launch quadruped_demo demo.launch.py`. Useful launch args:
`gait_freq:=2.8`, `profile:=forward`, `duration:=10.0`, `render:=false`,
`output_dir:=...`.

`test_local.py` is the no-ROS tuning harness used to develop the
controller (plain MuJoCo + the same `gait.py`); it needs
`pip install mujoco numpy`.

## Model source

`model/` is the Unitree Go2 MJCF from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(`unitree_go2/`, downloaded 2026-12-22; `go2_mjx`/preview files removed).
Licences are kept in `model/LICENSE` (Unitree, BSD-style) and
`model/MENAGERIE_LICENSE` (Apache-2.0). The model has 12 torque
actuators (hip abduction / thigh / calf × 4), total mass 15.2 kg.

## Measured results (2026-12-22 run, output/ + output_freq*/)

Full sequence (gait 2.2 Hz): distance travelled 4.15 m, final pose
(2.69, 1.29) m, yaw 100.7°, body height held at 0.29 m throughout.

| phase | command | actual (steady mean) |
|---|---|---|
| stand (0–2 s) | 0 | drift < 1 cm |
| forward (2–8 s) | vx 0.40 m/s | vx 0.42 m/s (t=6–8 s), RMSE 0.059 |
| fwd + turn (8–12 s) | vx 0.20, ω 0.50 rad/s | vx 0.17 m/s, ω 0.44 rad/s (t=10–12 s) |
| forward (12–15 s) | vx 0.30 m/s | vx 0.29 m/s |
| stop (15–19 s) | 0 | vx ≈ 0, drift 1.4 cm |

Topic flow, counted by the independent monitor node: 179 `/cmd_vel`
messages and 901 `/odom` messages received over the 19 s run.

Gait-frequency comparison (forward profile, vx command 0.4 m/s,
steady window t=6–8 s):

| gait freq | actual vx mean | vx RMSE | distance in 6 s fwd |
|---|---|---|---|
| 1.8 Hz | 0.447 m/s | 0.101 | 2.82 m |
| 2.2 Hz | 0.422 m/s | 0.058 | 2.58 m |
| 2.8 Hz | 0.408 m/s | 0.041 | 2.44 m |

Higher frequency → shorter strides → less slip/lag error, at the cost of
more steps per metre. 2.2 Hz was kept for the video as a middle ground
(turning was validated at 2.2 Hz).

## Limitations

- Open-loop gait: no body-velocity or attitude feedback, flat ground
  only, no disturbance rejection. Push it and it falls.
- `/odom` is ground truth, not an estimator.
- Rendering is OSMesa software GL in a container; sim runs slower than
  real time (19 s of sim ≈ 85 s wall including container setup).
- Speeds are modest (≤0.45 m/s); stride gain is hand-calibrated for
  this model/friction, not derived.

# Camera-stream ROS 2 bridge — practice prototype (Dec 2026)

Practice project, built 2026-12-22. Local prototype only; no production
system was touched and no real camera frames were used.

Three simulated sources, modelled on the scene types of three real
low-rate snapshot cameras, published as ROS 2 image topics at 10 Hz
(9 topics total including annotated and detection outputs, verified
16 s run). The detector is a practice-level background-subtraction
node (pure numpy), not a neural network; low-contrast targets can be
missed. Detection accuracy was not measured.

Run: `bash run_demo.sh` on a host with Docker + `ros:jazzy-ros-base`.

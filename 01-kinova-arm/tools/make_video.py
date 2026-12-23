"""Render demo video + trajectory plot from the controller's CSV log.

ROS2 practice project, Dec 2026. Runs on the VM (numpy + matplotlib +
ffmpeg); no ROS needed here. The arm poses come from output/run_log.csv,
i.e. the exact joint solutions the arm_controller node published on
/joint_states during the real ROS 2 run -- nothing is re-simulated.

Usage:
  python3 tools/make_video.py            # from the project directory
Outputs:
  output/kinova_arm_demo.mp4   1280x720, 15 fps, text overlay per phase
  output/ee_trajectory.png     target vs actual EE path + IK error
  output/poster.png            one representative frame
"""

import csv
import os
import subprocess
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..",
                                "ros2_ws", "src", "kinova_arm_demo"))
from kinova_arm_demo.kinematics import forward_kinematics  # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")
LOG = os.path.join(ROOT, "output", "run_log.csv")
FRAMES = "/tmp/arm_frames"
FPS = 15
PICK = np.array([0.45, -0.25, 0.05])   # cube centre at pick point
PLACE = np.array([0.45, 0.25, 0.05])   # cube centre at place point
CUBE = 0.10


def load():
    with open(LOG) as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["t_s"]) for r in rows])
    t -= t[0]
    phase = [r["phase"] if r["phase"] != "starting" else "1. Move above the cube"
             for r in rows]  # first row can precede DDS phase matching
    target = np.array([[float(r[f"target_{a}"]) for a in "xyz"] for r in rows])
    ee = np.array([[float(r[f"ee_{a}"]) for a in "xyz"] for r in rows])
    q = np.array([[float(r[f"joint_{i+1}"]) for i in range(7)] for r in rows])
    err = np.array([float(r["ik_error_m"]) for r in rows]) * 1000.0
    return t, phase, target, ee, q, err


def cube_center(phase, ee):
    n = int(phase.split(".")[0]) if phase[0].isdigit() else 1
    if n <= 2:
        return PICK
    if n <= 6:  # grasped: cube hangs just below the tool tip
        return np.array([ee[0], ee[1], ee[2] - 0.07])
    return PLACE


def draw_cube(ax, c):
    h = CUBE / 2
    v = np.array([[c[0] + dx, c[1] + dy, c[2] + dz]
                  for dx in (-h, h) for dy in (-h, h) for dz in (-h, h)])
    faces = [[v[i] for i in idx] for idx in
             [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
              (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]]
    ax.add_collection3d(Poly3DCollection(
        faces, alpha=0.85, facecolor="#2e9e5b", edgecolor="#14532d", linewidths=0.8))


def render_frame(idx, t, phase, target, ee, q, err, path):
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    fig.patch.set_facecolor("white")
    ax = fig.add_axes([0.0, 0.02, 0.66, 0.90], projection="3d")
    # table + pick/place pads
    gx, gy = np.meshgrid(np.linspace(-0.15, 0.9, 8), np.linspace(-0.6, 0.6, 9))
    ax.plot_surface(gx, gy, np.zeros_like(gx), color="#e8e8e8", alpha=0.6,
                    linewidth=0, shade=False)
    for c, lab in [(PICK, "PICK"), (PLACE, "PLACE")]:
        th = np.linspace(0, 2 * np.pi, 40)
        ax.plot(c[0] + 0.11 * np.cos(th), c[1] + 0.11 * np.sin(th),
                np.full_like(th, 0.002), color="#888888", lw=1.2)
        ax.text(c[0], c[1], 0.015, lab, fontsize=10, color="#222222",
                ha="center", fontweight="bold")
    # full target path (faint) + EE trail so far (solid)
    ax.plot(target[:, 0], target[:, 1], target[:, 2], "--",
            color="#bbbbbb", lw=1.2, label="commanded path")
    ax.plot(ee[:idx + 1, 0], ee[:idx + 1, 1], ee[:idx + 1, 2],
            color="#1f6fd6", lw=2.2, label="tool-tip trail")
    # arm from the logged joint solution
    _, _, _, pts = forward_kinematics(q[idx])
    pts = np.array(pts)
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color="#e67e22", lw=7,
            markersize=7, markerfacecolor="#7a3c0d", markeredgecolor="white",
            solid_capstyle="round", zorder=5)
    ax.scatter(*ee[idx], s=90, color="#1f6fd6", edgecolor="white", zorder=6)
    ax.scatter(*target[idx], s=110, marker="x", color="#d62728", linewidths=2.5,
               zorder=6)
    draw_cube(ax, cube_center(phase[idx], ee[idx]))
    ax.set_xlim(-0.15, 0.9)
    ax.set_ylim(-0.6, 0.6)
    ax.set_zlim(0, 0.95)
    ax.set_box_aspect((1.05, 1.2, 0.95))
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.view_init(elev=22, azim=-52)
    ax.legend(loc="lower left", fontsize=9, framealpha=0.9)

    # ---- text overlay / side panel: what is happening right now ----
    fig.text(0.015, 0.965,
             "ROS2 practice demo, Dec 2026 — 7-DOF arm pick-and-place",
             fontsize=17, fontweight="bold", va="top")
    fig.text(0.015, 0.928,
             "Kinova Gen3-inspired simplified model (not the official URDF) · "
             "real ROS 2 Jazzy nodes in Docker",
             fontsize=10.5, color="#444444", va="top")
    tx = fig.add_axes([0.675, 0.30, 0.315, 0.62])
    tx.axis("off")
    lines = [
        ("NOW", phase[idx], 19, "#b3540a", True),
        ("", f"t = {t[idx]:.1f} s", 13, "#222222", False),
        ("", f"target  ({target[idx,0]:.2f}, {target[idx,1]:.2f}, {target[idx,2]:.2f}) m",
         12.5, "#d62728", False),
        ("", f"tool tip ({ee[idx,0]:.2f}, {ee[idx,1]:.2f}, {ee[idx,2]:.2f}) m",
         12.5, "#1f6fd6", False),
        ("", f"IK error {err[idx]:.3f} mm", 12.5, "#222222", True),
        ("", "", 8, "#222222", False),
        ("", "trajectory_publisher  --/arm/ee_target-->", 10.5, "#444444", False),
        ("", "arm_controller: damped-least-squares IK", 10.5, "#444444", False),
        ("", "  --> /joint_states, /arm/ee_pose", 10.5, "#444444", False),
        ("", "", 8, "#222222", False),
        ("", "Position-only IK (orientation not", 10.5, "#666666", False),
        ("", "controlled). Practice project —", 10.5, "#666666", False),
        ("", "not prior work experience.", 10.5, "#666666", False),
    ]
    y = 1.0
    for _, text, size, color, bold in lines:
        tx.text(0, y, text, fontsize=size, color=color, va="top",
                fontweight="bold" if bold else "normal", family="DejaVu Sans")
        y -= 0.055 if size > 14 else 0.042
    # joint angles mini bar chart
    jx = fig.add_axes([0.69, 0.06, 0.29, 0.20])
    jx.bar(range(1, 8), np.degrees(q[idx]), color="#e67e22")
    jx.set_ylim(-160, 160)
    jx.set_xticks(range(1, 8))
    jx.set_xlabel("joint", fontsize=9)
    jx.set_ylabel("deg", fontsize=9)
    jx.set_title("/joint_states (deg)", fontsize=10)
    jx.tick_params(labelsize=8)
    jx.grid(axis="y", alpha=0.3)
    fig.savefig(path)
    plt.close(fig)


def trajectory_plot(t, target, ee, err):
    fig = plt.figure(figsize=(12.8, 5.2), dpi=100)
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    ax.plot(target[:, 0], target[:, 1], target[:, 2], "--", color="#d62728",
            lw=1.4, label="commanded /arm/ee_target")
    ax.plot(ee[:, 0], ee[:, 1], ee[:, 2], color="#1f6fd6", lw=1.8,
            label="actual tool tip (FK of /joint_states)")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
    ax.set_xlim(0.3, 0.75); ax.set_ylim(-0.4, 0.4); ax.set_zlim(0, 0.6)
    ax.set_title("End-effector trajectory (red dashed is under the blue:\nthey coincide to <0.1 mm)\nROS2 practice demo, Dec 2026", fontsize=11)
    ax.legend(fontsize=9)
    ax.view_init(elev=22, azim=-52)
    ax2 = fig.add_subplot(1, 2, 2)
    ax2.plot(t, err, color="#1f6fd6", lw=1.2)
    ax2.set_xlabel("t [s]"); ax2.set_ylabel("IK residual [mm]")
    ax2.set_title(f"IK tracking error (max {err.max():.3f} mm, "
                  f"mean {err.mean():.3f} mm)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    out = os.path.join(ROOT, "output", "ee_trajectory.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def main():
    t, phase, target, ee, q, err = load()
    print(f"log: {len(t)} rows, {t[-1]:.1f} s, max IK err {err.max():.3f} mm")
    trajectory_plot(t, target, ee, err)
    os.makedirs(FRAMES, exist_ok=True)
    for f in os.listdir(FRAMES):
        os.remove(os.path.join(FRAMES, f))
    n_frames = int(t[-1] * FPS) + 1
    for k in range(n_frames):
        idx = int(np.searchsorted(t, k / FPS))
        idx = min(idx, len(t) - 1)
        render_frame(idx, t, phase, target, ee, q, err,
                     os.path.join(FRAMES, f"frame_{k:04d}.png"))
        if k % 60 == 0:
            print(f"frame {k}/{n_frames} phase={phase[idx]}")
    # poster: a transfer-phase frame
    poster_idx = next(i for i, p in enumerate(phase) if p.startswith("4."))
    render_frame(poster_idx + 30, t, phase, target, ee, q, err,
                 os.path.join(ROOT, "output", "poster.png"))
    mp4 = os.path.join(ROOT, "output", "kinova_arm_demo.mp4")
    subprocess.run(
        ["ffmpeg", "-y", "-framerate", str(FPS),
         "-i", os.path.join(FRAMES, "frame_%04d.png"),
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
         "-movflags", "+faststart", mp4],
        check=True, capture_output=True, text=True)
    print("wrote", mp4, os.path.getsize(mp4), "bytes,", n_frames, "frames")


if __name__ == "__main__":
    main()

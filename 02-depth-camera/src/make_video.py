#!/usr/bin/env python3
"""Render the demo video: RGB + depth (left), point-cloud top view (right).

Dec 2026 practice project. Simulated RGB-D (scene.py) processed by the same
pipeline.py the ROS2 node uses. Host-only (needs Pillow + ffmpeg); the ROS2
container does not need this file.

Usage: python3 src/make_video.py [--seconds 8] [--fps 20]
Output: results/depth_camera_demo.mp4, results/poster.png,
        data/sample_rgb.png, data/sample_depth.png
"""
import argparse
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene  # noqa: E402
import pipeline  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
W, H = 1280, 800
BG = (18, 22, 28)
PANEL = (28, 34, 42)
TEXT = (235, 240, 245)
MUTED = (160, 172, 184)
ACCENT = (255, 193, 7)
OBS_COLORS = [(255, 82, 82), (105, 240, 140), (90, 170, 255),
              (255, 213, 79), (240, 98, 205), (77, 225, 225)]
FONT_DIR = "/usr/share/fonts/truetype/dejavu"


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(os.path.join(FONT_DIR, name), size)


def depth_colormap(depth):
    """Jet-like map, 0.5 m (red, near) -> 5.5 m (blue, far); invalid black."""
    z = 1.0 - np.clip((depth - 0.5) / 5.0, 0, 1)  # near=red, far=blue
    r = np.clip(1.5 - np.abs(4 * z - 3), 0, 1)
    g = np.clip(1.5 - np.abs(4 * z - 2), 0, 1)
    b = np.clip(1.5 - np.abs(4 * z - 1), 0, 1)
    img = (np.stack([r, g, b], axis=-1) * 255).astype(np.uint8)
    img[depth <= 0] = (0, 0, 0)
    return img


def project(points_cam, intr):
    u = intr["cx"] + intr["fx"] * points_cam[:, 0] / points_cam[:, 2]
    v = intr["cy"] + intr["fy"] * points_cam[:, 1] / points_cam[:, 2]
    return np.stack([u, v], axis=1)


def draw_rgb_panel(frame, result):
    img = Image.fromarray(frame["rgb"]).resize((452, 339), Image.NEAREST)
    draw = ImageDraw.Draw(img)
    sx, sy = 452 / scene.WIDTH, 339 / scene.HEIGHT
    for obs in result["obstacles"]:
        lo = np.array(obs["bbox_min_camera_m"])
        hi = np.array(obs["bbox_max_camera_m"])
        corners = np.array([[x, y, z] for x in (lo[0], hi[0])
                            for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        uv = project(corners, frame["intrinsics"])
        x0, y0 = uv.min(axis=0) * [sx, sy]
        x1, y1 = uv.max(axis=0) * [sx, sy]
        x0, y0 = max(x0, 1), max(y0, 1)
        x1, y1 = min(x1, 451), min(y1, 338)
        color = OBS_COLORS[obs["id"] % len(OBS_COLORS)]
        draw.rectangle([x0, y0, x1, y1], outline=color, width=3)
        label = f"#{obs['id']} {obs['nearest_point_m']:.2f}m"
        tw = draw.textlength(label, font=font(15, bold=True))
        ly = max(0, y0 - 20)
        x0 = min(x0, 452 - tw - 10)
        draw.rectangle([x0, ly, x0 + tw + 8, ly + 20], fill=(0, 0, 0))
        draw.text((x0 + 4, ly + 2), label, fill=color, font=font(15, bold=True))
    draw.rectangle([0, 339 - 24, 452, 339], fill=(0, 0, 0))
    draw.text((8, 339 - 20), "RGB (simulated) + detected obstacle boxes",
              fill=TEXT, font=font(15))
    return img


def draw_depth_panel(frame):
    img = Image.fromarray(depth_colormap(frame["depth"])).resize(
        (452, 339), Image.NEAREST)
    draw = ImageDraw.Draw(img)
    # Color bar: near -> far.
    for i in range(160):
        z = 0.5 + 5.0 * i / 159
        col = tuple(depth_colormap(np.array([[z]], dtype=float))[0, 0])
        draw.line([(452 - 176 + i, 339 - 14), (452 - 176 + i, 339 - 6)], fill=col)
    draw.rectangle([0, 339 - 24, 452, 339], fill=(0, 0, 0))
    draw.text((8, 339 - 20), "Depth (simulated, optical Z)", fill=TEXT,
              font=font(15))
    draw.text((452 - 176, 339 - 20), "0.5m", fill=TEXT, font=font(11))
    draw.text((452 - 40, 339 - 20), "5.5m", fill=TEXT, font=font(11))
    return img


def ground_frame(points, plane):
    """Camera points -> (right, forward, height-above-ground) coordinates."""
    up = np.array(plane["normal_camera"], dtype=float)
    up /= np.linalg.norm(up)
    right = np.cross(np.array([0.0, 0.0, 1.0]), up)
    right /= np.linalg.norm(right)
    fwd = np.cross(up, right)
    return (points @ right, points @ fwd, points @ up - plane["offset_m"])


def draw_topdown(result):
    pw, ph = 500, 686
    img = Image.new("RGB", (pw, ph), (12, 16, 20))
    draw = ImageDraw.Draw(img)
    x_range, z_range = (-2.6, 2.6), (0.0, 5.8)

    def to_px(x, z):
        return ((x - x_range[0]) / (x_range[1] - x_range[0]) * pw,
                ph - 30 - (z - z_range[0]) / (z_range[1] - z_range[0]) * (ph - 70))

    for gx in np.arange(-2, 2.1, 1.0):            # grid, 1 m
        a, b = to_px(gx, 0), to_px(gx, z_range[1])
        draw.line([a, b], fill=(40, 48, 56))
        draw.text((a[0] - 12, ph - 24), f"{gx:+.0f}m", fill=MUTED, font=font(12))
    for gz in np.arange(0, 5.1, 1.0):
        a, b = to_px(x_range[0], gz), to_px(x_range[1], gz)
        draw.line([a, b], fill=(40, 48, 56))
        draw.text((4, a[1] - 7), f"{gz:.0f}m", fill=MUTED, font=font(12))

    half_fov = np.arctan(scene.WIDTH / 2 / scene.FX)   # camera FOV wedge
    cam = to_px(0, 0)
    for sgn in (-1, 1):
        edge = to_px(sgn * np.tan(half_fov) * z_range[1], z_range[1])
        draw.line([cam, edge], fill=(90, 100, 110), width=1)

    blind_a, blind_b = to_px(-1.2, 1.98), to_px(1.2, 1.98)
    draw.line([blind_a, blind_b], fill=(120, 90, 40), width=1)
    draw.text((to_px(-2.55, 1.72)[0], to_px(-2.55, 1.72)[1]),
              "ground first visible ~2.0 m (near blind zone)",
              fill=(200, 160, 80), font=font(11))
    pts = result["points"]
    labels = result["point_labels"]
    xs, zs, _hs = ground_frame(pts, result["plane"])
    order = np.argsort(labels)                    # ground first, obstacles last
    for idx in order:
        if not (x_range[0] <= xs[idx] <= x_range[1]
                and z_range[0] <= zs[idx] <= z_range[1]):
            continue
        px, py = to_px(xs[idx], zs[idx])
        lab = labels[idx]
        if lab == -2:
            draw.point((px, py), fill=(70, 110, 80))       # ground plane
        elif lab >= 0:
            color = OBS_COLORS[lab % len(OBS_COLORS)]
            draw.ellipse([px - 1.6, py - 1.6, px + 1.6, py + 1.6], fill=color)
        else:
            draw.point((px, py), fill=(90, 95, 105))

    for obs in result["obstacles"]:               # obstacle footprints
        sel = labels == obs["id"]
        if not sel.any():
            continue
        x0, x1 = xs[sel].min(), xs[sel].max()
        z0, z1 = zs[sel].min(), zs[sel].max()
        a, b = to_px(x0, z1), to_px(x1, z0)
        color = OBS_COLORS[obs["id"] % len(OBS_COLORS)]
        draw.rectangle([a, b], outline=color, width=2)
        label = f"#{obs['id']} {obs['nearest_point_m']:.2f}m"
        draw.rectangle([a[0], a[1] - 19, a[0] + draw.textlength(
            label, font=font(14, bold=True)) + 8, a[1]], fill=(0, 0, 0))
        draw.text((a[0] + 4, a[1] - 17), label, fill=color,
                  font=font(14, bold=True))

    draw.polygon([(cam[0] - 9, cam[1]), (cam[0] + 9, cam[1]),
                  (cam[0], cam[1] - 16)], fill=ACCENT)
    draw.text((cam[0] + 13, cam[1] - 14), "camera", fill=ACCENT, font=font(13))
    draw.rectangle([0, 0, pw, 26], fill=(0, 0, 0))
    draw.text((8, 5), "Point cloud top view (ground = green, grid 1 m)",
              fill=TEXT, font=font(15))
    return img


def draw_stats(frame, result, t):
    pw, ph = 284, 686
    img = Image.new("RGB", (pw, ph), PANEL)
    draw = ImageDraw.Draw(img)
    y = 10
    draw.text((12, y), f"t = {t:4.1f} s", fill=ACCENT, font=font(20, bold=True))
    y += 34
    plane = result["plane"]
    lines = [
        "Ground plane (RANSAC)",
        f"  height {plane['camera_height_m']:.3f} m (true 1.200)",
        f"  inliers {plane['inlier_ratio']:.0%} of cloud",
        f"  normal [{plane['normal_camera'][0]:+.2f}, "
        f"{plane['normal_camera'][1]:+.2f}, {plane['normal_camera'][2]:+.2f}]",
        "",
        f"Obstacles above plane: {len(result['obstacles'])}",
        "(nearest pt / azimuth / height)",
    ]
    for line in lines:
        draw.text((12, y), line, fill=TEXT, font=font(14))
        y += 21
    y += 4
    for obs in result["obstacles"]:
        color = OBS_COLORS[obs["id"] % len(OBS_COLORS)]
        draw.rectangle([12, y + 3, 24, y + 15], fill=color)
        draw.text((30, y),
                  f"#{obs['id']}  {obs['nearest_point_m']:.2f} m  "
                  f"{obs['azimuth_deg']:+.0f} deg  h={obs['height_above_ground_m']:.2f} m",
                  fill=TEXT, font=font(14))
        y += 22
        size = obs["bbox_size_m"]
        draw.text((30, y), f"     visible bbox {size[0]:.2f} x {size[1]:.2f} "
                           f"x {size[2]:.2f} m", fill=MUTED, font=font(12))
        y += 24
    y += 8
    for line in ["Pipeline:", " depth -> point cloud",
                 " -> voxel downsample 3 cm", " -> RANSAC ground plane",
                 " -> height gate 0.06-1.7 m", " -> voxel clustering 9 cm",
                 " -> bbox / range / azimuth", "",
                 "ROS2: /camera/depth/points,", " /detections, /obstacle_markers",
                 "", "Magenta box moves L->R.", "Occluded by crate ~2 s."]:
        draw.text((12, y), line, fill=MUTED, font=font(13))
        y += 19
    return img


def render_frame(t):
    frame = scene.generate_frame(t)
    result = pipeline.detect(frame["depth"], frame["intrinsics"])
    canvas = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(canvas)
    draw.text((14, 8), "ROS2 practice demo, Dec 2026 - depth camera obstacle detection",
              fill=TEXT, font=font(23, bold=True))
    draw.text((14, 36), "Practice project (started 2026-12-22). Simulated RGB-D, "
                        "not real camera data, not past experience.",
              fill=ACCENT, font=font(14))
    canvas.paste(draw_rgb_panel(frame, result), (12, 62))
    canvas.paste(draw_depth_panel(frame), (12, 409))
    canvas.paste(draw_topdown(result), (476, 62))
    canvas.paste(draw_stats(frame, result, t), (984, 62))
    draw = ImageDraw.Draw(canvas)
    draw.text((14, H - 34),
              "Source: analytic ray-cast simulation (src/scene.py), 320x240, "
              "fx=fy=280 px, camera height 1.2 m, pitch 8 deg.  "
              "Boxes = visible-surface bbox; distance = nearest point.",
              fill=MUTED, font=font(13))
    return canvas, frame, result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--out", default=os.path.join(ROOT, "results",
                                                  "depth_camera_demo.mp4"))
    args = ap.parse_args()
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)

    n_frames = int(args.seconds * args.fps)
    proc = subprocess.Popen(
        ["ffmpeg", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(args.fps), "-i", "-",
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
         "-movflags", "+faststart", args.out],
        stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
    poster = None
    for i in range(n_frames):
        t = i / args.fps
        canvas, frame, _result = render_frame(t)
        if abs(t - args.seconds / 2) < 0.5 / args.fps:
            poster = canvas
            Image.fromarray(frame["rgb"]).resize((640, 480), Image.NEAREST).save(
                os.path.join(ROOT, "data", "sample_rgb.png"))
            Image.fromarray(depth_colormap(frame["depth"])).resize(
                (640, 480), Image.NEAREST).save(
                os.path.join(ROOT, "data", "sample_depth.png"))
        proc.stdin.write(canvas.tobytes())
        if i % 20 == 0:
            print(f"frame {i}/{n_frames} t={t:.1f}s", flush=True)
    proc.stdin.close()
    proc.wait()
    if poster is not None:
        poster.save(os.path.join(ROOT, "results", "poster.png"))
    print(f"wrote {args.out} ({n_frames} frames, {args.seconds}s @ {args.fps}fps)")


if __name__ == "__main__":
    main()

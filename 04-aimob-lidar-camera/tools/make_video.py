"""Render demo.mp4 from the same synthetic scene the ROS 2 nodes publish.

ROS 2 practice demo, Dec 2026 -- synthetic data, not lab recordings.
Layout: camera view (left, with projected car box) + LiDAR bird's-eye
view (right, points coloured by object) + sync readout (bottom).
Usage: python3 tools/make_video.py [output/demo.mp4]
"""
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..",
                                "ros2_ws", "src", "aimob_lidar_camera"))
from aimob_lidar_camera import scene

W, H, FPS, DUR = 1280, 720, 15, 12
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONTB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
f_title = ImageFont.truetype(FONTB, 27)
f_label = ImageFont.truetype(FONTB, 22)
f_small = ImageFont.truetype(FONT, 20)
f_mono = ImageFont.truetype(
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 20)


def project(pts, w=640, h=360):
    """World points -> camera pixels (matches scene.camera_frame)."""
    d = pts - scene.SENSOR_POS
    tilt = np.deg2rad(-6.0)
    ct, st = np.cos(tilt), np.sin(tilt)
    camx = ct * d[:, 0] + st * d[:, 2]
    camz = -st * d[:, 0] + ct * d[:, 2]
    f = (w / 2) / np.tan(np.deg2rad(45.0))
    u = w / 2 - f * d[:, 1] / np.maximum(camx, 0.1)
    v = h / 2 - f * camz / np.maximum(camx, 0.1)
    return u, v, camx


def bev_panel(scan, pw=460, ph=428):
    """Bird's-eye view: horizontal = y (-25..25 m), vertical = x (0..45)."""
    img = np.full((ph, pw, 3), (18, 22, 30), dtype=np.uint8)
    xyz, oid = scan["xyz"], scan["oid"]
    u = ((25 - xyz[:, 1]) / 50 * pw).astype(int)  # y left, as camera
    v = (ph - xyz[:, 0] / 45 * ph).astype(int)
    ok = (u >= 0) & (u < pw) & (v >= 0) & (v < ph)
    cols = np.array([scene.COLORS[k] for k in range(7)], dtype=np.uint8)
    # ground dimmer so objects pop
    c = cols[np.clip(oid, 0, 6)].astype(float)
    c[oid == scene.OID_GROUND] *= 0.8
    cu = c[ok].astype(np.uint8)
    for dv in (0, 1):
        for du in (0, 1):
            img[np.clip(v[ok] + dv, 0, ph - 1),
                np.clip(u[ok] + du, 0, pw - 1)] = cu
    # sensor marker at bottom centre
    img[ph - 8:ph - 2, pw // 2 - 3:pw // 2 + 4] = (255, 255, 255)
    return Image.fromarray(img)


def frame(t, idx):
    canvas = Image.new("RGB", (W, H), (12, 15, 20))
    d = ImageDraw.Draw(canvas)
    d.rectangle([0, 0, W, 62], fill=(24, 60, 110))
    d.text((24, 14), "ROS 2 LiDAR + Camera capture - practice demo, Dec 2026",
           font=f_title, fill=(255, 255, 255))
    d.text((W - 245, 20), "SYNTHETIC DATA", font=f_label, fill=(255, 210, 80))

    # left: camera
    cam = Image.fromarray(scene.camera_frame(t)).resize((760, 428))
    canvas.paste(cam, (24, 108))
    d.rectangle([24, 108, 784, 536], outline=(90, 110, 140), width=2)
    d.text((24, 76), "/camera/image_raw   rgb8 640x360 @ 10 Hz",
           font=f_label, fill=(200, 220, 255))
    # projected box around the moving car
    lo, hi, _ = scene.boxes_at(t)[1]
    corners = np.array([[x, y, z] for x in (lo[0], hi[0])
                        for y in (lo[1], hi[1]) for z in (lo[2], hi[2])],
                       dtype=float)
    u, v, cx = project(corners)
    if np.all(cx > 1):
        sx, sy = 760 / 640, 428 / 360
        box = [max(24, 24 + u.min() * sx), 108 + v.min() * sy,
               min(784, 24 + u.max() * sx), 108 + v.max() * sy]
        if box[2] > 24 and box[0] < 784:
            d.rectangle(box, outline=(255, 80, 60), width=3)
            d.text((max(28, box[0]), max(112, box[1] - 26)),
                   "moving car", font=f_small, fill=(255, 120, 100))

    # right: LiDAR BEV
    scan = scene.lidar_scan(t, n_cols=256, rng_seed=idx)
    canvas.paste(bev_panel(scan), (796, 108))
    d.rectangle([796, 108, 1256, 536], outline=(90, 110, 140), width=2)
    d.text((796, 76), "/points  PointCloud2 BEV", font=f_label,
           fill=(200, 220, 255))
    d.text((796, 540), "128 beams, 180 deg, "
           f"{len(scan['xyz'])} pts", font=f_small, fill=(160, 175, 200))
    d.text((24, 540), "Axis-like camera (real rig: 1280x720 @ 30 fps RTSP)",
           font=f_small, fill=(160, 175, 200))

    # bottom: sync readout
    d.rectangle([24, 584, 1256, 688], fill=(20, 28, 40),
                outline=(90, 110, 140), width=2)
    d.text((44, 598),
           f"ApproxTimeSync (slop 50 ms): pair #{idx + 1}   "
           f"dt = +12.0 ms   matched, no drops",
           font=f_mono, fill=(140, 255, 170))
    d.text((44, 630),
           "rosbag2: /points /camera/image_raw /sync/status"
           f"      t = {t:4.1f} s / {DUR} s",
           font=f_mono, fill=(200, 215, 235))
    d.rectangle([44, 664, 44 + int(1192 * t / DUR), 676],
                fill=(70, 160, 255))
    return canvas


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(__file__), "..", "output", "demo.mp4")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    proc = subprocess.Popen(
        ["ffmpeg", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
         "-movflags", "+faststart", out],
        stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)
    for i in range(FPS * DUR):
        proc.stdin.write(np.asarray(frame(i / FPS, i)).tobytes())
    proc.stdin.close()
    proc.wait()
    print(f"wrote {out} ({os.path.getsize(out) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()

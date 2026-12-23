"""Compose demo mp4 from recorder PPM triplets (runs on VM: PIL+ffmpeg).

Canvas 1280x720: title bar, three annotated panels side by side with
topic labels, footer with honesty label.  Frames are SIMULATED scenes
published through real ROS2 topics (see README).
"""
import glob
import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
FRAMES = os.path.join(HERE, "frames")
OUT = os.path.join(HERE, "cerra_cameras_ros2_demo.mp4")
CAMS = [("mckeldin", "cam_mckeldin (Axis snapshot)"),
        ("kim", "cam_kim (Verkada, red=count line)"),
        ("bosch", "cam_bosch (Bosch snapshot)")]


def font(size, bold=False):
    names = ["/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold
             else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"]
    for n in names:
        if os.path.exists(n):
            return ImageFont.truetype(n, size)
    return ImageFont.load_default()


def main():
    stats = json.load(open(os.path.join(FRAMES, "stats.json")))
    idx = sorted({os.path.basename(p)[:4]
                  for p in glob.glob(os.path.join(FRAMES, "*_kim.ppm"))})
    print(f"{len(idx)} triplets, stats={stats}")
    proc = subprocess.Popen(
        ["ffmpeg", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", "1280x720", "-r", "10", "-i", "-",
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
         "-movflags", "+faststart", OUT],
        stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
    f_title, f_lab, f_foot = font(30, True), font(19, True), font(20)
    for i, k in enumerate(idx):
        canvas = Image.new("RGB", (1280, 720), (18, 22, 30))
        d = ImageDraw.Draw(canvas)
        d.text((28, 18), "CERRA three cameras -> ROS2 bridge + detector",
               font=f_title, fill=(240, 244, 248))
        d.text((28, 58),
               "bridge_node publishes /cerra/cam_*/image_raw  |  "
               "detector_node: background-subtraction boxes -> "
               "/cerra/cam_*/image_annotated + /detections",
               font=font(17), fill=(170, 185, 200))
        for j, (cam, label) in enumerate(CAMS):
            img = Image.open(os.path.join(FRAMES, f"{k}_{cam}.ppm"))
            img = img.resize((400, 300), Image.NEAREST)
            x = 28 + j * 420
            canvas.paste(img, (x, 150))
            d.rectangle([x - 2, 148, x + 402, 452], outline=(90, 200, 140),
                        width=2)
            d.text((x, 112), f"/cerra/cam_{cam}/image_annotated",
                   font=f_lab, fill=(120, 230, 160))
            d.text((x, 462), label, font=font(16), fill=(200, 210, 220))
            d.text((x, 488), "SIMULATED scene (practice source)",
                   font=font(16, True), fill=(255, 196, 80))
        d.text((28, 560),
               f"frame {i + 1}/{len(idx)}   topics @ 10.0 Hz   "
               f"annotated msgs/cam: {stats['annotated_msgs']['kim']}   "
               f"detections total: mckeldin "
               f"{stats['detections']['mckeldin']['total_dets']} / kim "
               f"{stats['detections']['kim']['total_dets']} / bosch "
               f"{stats['detections']['bosch']['total_dets']}",
               font=f_foot, fill=(220, 228, 238))
        d.rectangle([0, 640, 1280, 720], fill=(52, 38, 10))
        d.text((28, 656),
               "ROS2 practice prototype, Dec 2026, local only - "
               "production untouched",
               font=font(24, True), fill=(255, 214, 110))
        d.text((28, 690),
               "Real CERRA pipeline unchanged; simulated sources stand in "
               "for the three production cameras (see README).",
               font=font(16), fill=(240, 220, 180))
        proc.stdin.write(canvas.tobytes())
        if i == len(idx) // 2:
            canvas.save(os.path.join(HERE, "demo_still.png"))
    proc.stdin.close()
    proc.wait()
    print("wrote", OUT, os.path.getsize(OUT), "bytes")


if __name__ == "__main__":
    sys.exit(main())

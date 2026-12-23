"""demo_recorder: save annotated triplets as PPM + topic stats JSON.

Runs inside the ROS2 container (no PIL/ffmpeg there); the demo mp4 is
composed on the VM by compose_video.py from these frames.
"""
import json
import os
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERAS = ["mckeldin", "kim", "bosch"]
OUT = os.environ.get("RECORDER_OUT", "/work/frames")
DURATION = float(os.environ.get("RECORDER_SECONDS", "14"))


class Recorder(Node):
    def __init__(self):
        super().__init__("demo_recorder")
        os.makedirs(OUT, exist_ok=True)
        self.latest, self.counts, self.det_counts = {}, {}, {}
        self.saved, self.t0, self.last_save = 0, time.monotonic(), 0.0
        for cam in CAMERAS:
            self.create_subscription(
                Image, f"/cerra/cam_{cam}/image_annotated",
                lambda m, c=cam: self.on_img(c, m), 10)
            self.create_subscription(
                String, f"/cerra/cam_{cam}/detections",
                lambda m, c=cam: self.on_det(c, m), 10)
        self.create_timer(0.05, self.tick)

    def on_img(self, cam, msg):
        self.latest[cam] = msg
        self.counts[cam] = self.counts.get(cam, 0) + 1

    def on_det(self, cam, msg):
        n = len(json.loads(msg.data)["detections"])
        s = self.det_counts.setdefault(cam, {"msgs": 0, "total_dets": 0,
                                             "max_dets": 0})
        s["msgs"] += 1
        s["total_dets"] += n
        s["max_dets"] = max(s["max_dets"], n)

    def tick(self):
        now = time.monotonic()
        if now - self.t0 > DURATION:
            stats = {"duration_s": round(now - self.t0, 2),
                     "annotated_msgs": self.counts,
                     "detections": self.det_counts,
                     "triplets_saved": self.saved}
            with open(os.path.join(OUT, "stats.json"), "w") as f:
                json.dump(stats, f, indent=2)
            self.get_logger().info(f"DONE {stats}")
            raise SystemExit(0)
        if len(self.latest) < 3 or now - self.last_save < 0.1:
            return
        # skip first 1.5 s while detector background converges
        if now - self.t0 < 1.5:
            return
        for cam in CAMERAS:
            m = self.latest[cam]
            path = os.path.join(OUT, f"{self.saved:04d}_{cam}.ppm")
            with open(path, "wb") as f:
                f.write(f"P6\n{m.width} {m.height}\n255\n".encode())
                f.write(bytes(m.data))
        self.saved += 1
        self.last_save = now


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

"""cerra_detector: motion/blob detection on the three bridge topics.

Subscribes /cerra/cam_<name>/image_raw, running-background subtraction +
connected components (pure numpy; production uses RT-DETR on a Linux host -
this practice node deliberately stays dependency-light), publishes:
  /cerra/cam_<name>/image_annotated  (sensor_msgs/Image, boxes drawn)
  /cerra/cam_<name>/detections       (std_msgs/String, JSON boxes)
Kim camera also gets its production counting line (x=0.72) drawn.
"""
import json
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERAS = ["mckeldin", "kim", "bosch"]
MIN_AREA, MAX_BOXES = 220, 12


def label_components(mask):
    """Two-pass union-find connected components on a bool mask."""
    h, w = mask.shape
    labels = np.zeros((h, w), np.int32)
    parent = [0]

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    nxt = 1
    for y in range(h):
        row = mask[y]
        for x in range(w):
            if not row[x]:
                continue
            neigh = [labels[y, x - 1] if x else 0,
                     labels[y - 1, x] if y else 0]
            neigh = [n for n in neigh if n]
            if not neigh:
                labels[y, x] = nxt
                parent.append(nxt)
                nxt += 1
            else:
                m = min(neigh)
                labels[y, x] = m
                for n in neigh:
                    ra, rb = find(m), find(n)
                    if ra != rb:
                        parent[max(ra, rb)] = min(ra, rb)
    boxes = {}
    ys, xs = np.nonzero(labels)
    for y, x in zip(ys.tolist(), xs.tolist()):
        r = find(int(labels[y, x]))
        b = boxes.setdefault(r, [x, y, x, y, 0])
        b[0], b[1] = min(b[0], x), min(b[1], y)
        b[2], b[3] = max(b[2], x), max(b[3], y)
        b[4] += 1
    return [b for b in boxes.values() if b[4] >= MIN_AREA]


def draw_box(img, x0, y0, x1, y1, color=(0, 255, 90), th=2):
    h, w = img.shape[:2]
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(w - 1, x1), min(h - 1, y1)
    img[y0:y0 + th, x0:x1] = color
    img[y1 - th:y1, x0:x1] = color
    img[y0:y1, x0:x0 + th] = color
    img[y0:y1, x1 - th:x1] = color


class CerraDetector(Node):
    def __init__(self):
        super().__init__("cerra_detector")
        self.bg, self.warmup = {}, {}
        self.frame_no = {c: 0 for c in CAMERAS}
        self.ann_pub, self.det_pub = {}, {}
        for cam in CAMERAS:
            self.create_subscription(
                Image, f"/cerra/cam_{cam}/image_raw",
                lambda m, c=cam: self.on_image(c, m), 10)
            self.ann_pub[cam] = self.create_publisher(
                Image, f"/cerra/cam_{cam}/image_annotated", 10)
            self.det_pub[cam] = self.create_publisher(
                String, f"/cerra/cam_{cam}/detections", 10)
        self.get_logger().info("cerra_detector up")

    def on_image(self, cam, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 3).copy()
        gray = img.mean(axis=2)
        if cam not in self.bg:
            self.bg[cam] = gray.copy()  # movers start offscreen
        bg = self.bg[cam]
        diff = np.abs(gray - bg)
        mask = diff > 34
        # slow background adaptation; freeze where motion is present
        bg[~mask] += 0.01 * (gray[~mask] - bg[~mask])
        boxes = sorted(label_components(mask),
                       key=lambda b: -b[4])[:MAX_BOXES]
        dets = []
        for x0, y0, x1, y1, area in boxes:
            draw_box(img, x0, y0, x1, y1)
            dets.append({"x_min": int(x0), "y_min": int(y0),
                         "x_max": int(x1), "y_max": int(y1),
                         "area_px": int(area), "label": "moving_object"})
        if cam == "kim":  # production counting line x=0.72, y 0.82-0.97
            lx = int(0.72 * msg.width)
            img[int(0.82 * msg.height):int(0.97 * msg.height),
                lx - 1:lx + 2] = (255, 60, 60)
        out = Image()
        out.header = msg.header
        out.height, out.width = msg.height, msg.width
        out.encoding, out.step = "rgb8", msg.width * 3
        out.data = img.tobytes()
        self.ann_pub[cam].publish(out)
        self.det_pub[cam].publish(String(data=json.dumps(
            {"camera": cam, "frame": self.frame_no[cam],
             "detections": dets})))
        self.frame_no[cam] += 1
        if self.frame_no[cam] % 50 == 0:
            self.get_logger().info(
                f"{cam} frame {self.frame_no[cam]} dets={len(dets)}")


def main():
    rclpy.init()
    node = CerraDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

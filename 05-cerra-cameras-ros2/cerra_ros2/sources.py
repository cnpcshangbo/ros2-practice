"""Frame sources for the CERRA -> ROS2 bridge (practice prototype, Dec 2026).

Production CERRA cameras (verified read-only 2026-12-22, see README) are
snapshot/browser-frame sources sampled at 0.5-1 Hz by collector.py, NOT
RTSP/HLS streams.  Each source below mirrors one production input type so
the bridge can be re-pointed at the real feed by swapping one class:

  mckeldin : public Axis webcam, anonymous JPEG snapshot over HTTP
  kim      : Verkada domain-limited player, headless-browser frame grab
             -> live-frame.json manifest (base64 JPEG)
  bosch    : Bosch camera snapshot endpoint + /api/status age check

This practice run uses SimulatedSource for all three (no production
traffic, no credentials, production untouched).  SnapshotHttpSource /
ManifestSource show the real shapes but are never instantiated here.
"""
import time
import numpy as np

W, H = 320, 240


def _rect(img, x, y, w, h, color):
    x0, y0 = max(0, int(x)), max(0, int(y))
    x1, y1 = min(W, int(x + w)), min(H, int(y + h))
    if x1 > x0 and y1 > y0:
        img[y0:y1, x0:x1] = color


class SimulatedSource:
    """Synthetic stand-in scene per camera: static background + movers.

    Deterministic in t so the detector's background model can converge.
    Labels in the demo video state SIMULATED explicitly.
    """

    def __init__(self, camera):
        self.camera = camera
        rng = np.random.default_rng(abs(hash(camera)) % 2**32)
        self.texture = rng.integers(-6, 7, size=(H, W, 1)).astype(np.int16)
        if camera == "mckeldin":      # paths / lawn scene, pedestrians+bikes
            self.movers = [("ped", 14, 26, 150, 22.0, 0.0, (230, 200, 60)),
                           ("ped", 14, 26, 178, -17.0, 430.0, (240, 120, 60)),
                           ("bike", 34, 16, 196, 38.0, 10.0, (90, 200, 240)),
                           ("ped", 12, 24, 128, 15.0, 55.0, (240, 240, 240))]
        elif camera == "kim":         # crossing scene with counting line
            self.movers = [("car", 58, 26, 150, 46.0, 0.0, (220, 70, 60)),
                           ("car", 52, 24, 188, -40.0, 440.0, (70, 130, 230)),
                           ("ped", 13, 25, 118, 13.0, 60.0, (240, 220, 90))]
        else:                         # bosch: occupancy-only yard/road scene
            self.movers = [("truck", 72, 34, 142, 30.0, 0.0, (200, 200, 210)),
                           ("car", 50, 24, 192, -52.0, 450.0, (80, 210, 130)),
                           ("ped", 13, 25, 104, 18.0, 45.0, (250, 160, 200))]

    def _background(self):
        img = np.zeros((H, W, 3), np.uint8)
        if self.camera == "mckeldin":
            img[:] = (74, 128, 66)                      # lawn
            img[118:150] = (168, 158, 140)              # path band 1
            img[168:222] = (150, 142, 128)              # path band 2
            for x in range(18, W, 64):                  # trees
                _rect(img, x, 34, 26, 58, (46, 96, 48))
        elif self.camera == "kim":
            img[:] = (96, 104, 112)                     # buildings/sky grey
            img[:96] = (120, 140, 160)
            img[132:224] = (58, 58, 62)                 # roadway
            for x in range(6, W, 44):
                _rect(img, x, 176, 24, 4, (235, 220, 120))   # lane dashes
            img[112:132] = (170, 165, 155)              # sidewalk
        else:
            img[:] = (104, 112, 96)
            img[126:230] = (66, 66, 70)                 # road
            for x in range(10, W, 52):
                _rect(img, x, 182, 26, 4, (240, 240, 240))
            img[:70] = (128, 146, 166)
            for x in range(8, W, 58):
                _rect(img, x, 70, 40, 42, (140, 132, 118))   # buildings
        return img

    def read(self, t):
        img = self._background().astype(np.int16) + self.texture
        img = np.clip(img, 0, 255).astype(np.uint8)
        for kind, w, h, y, speed, phase, color in self.movers:
            span = W + 160
            x = ((phase + speed * t) % span) - 80
            _rect(img, x, y, w, h, color)
            if kind in ("car", "truck"):                # cabin + wheels
                _rect(img, x + w * 0.22, y - h * 0.38, w * 0.5, h * 0.42,
                      tuple(int(c * 0.75) for c in color))
                _rect(img, x + 5, y + h - 5, 11, 8, (22, 22, 22))
                _rect(img, x + w - 16, y + h - 5, 11, 8, (22, 22, 22))
            elif kind == "ped":                        # head
                _rect(img, x + 2, y - 9, 9, 9, (238, 205, 170))
        return img


class SnapshotHttpSource:  # real mckeldin/bosch shape; NOT used in practice
    """Poll a JPEG snapshot URL (production: 0.5 Hz, age/hash checked)."""

    def __init__(self, url, timeout=8):
        self.url, self.timeout = url, timeout

    def read(self, t):  # pragma: no cover - production path, needs Bo OK
        raise NotImplementedError(
            "Wire urllib JPEG fetch + decode here only after Bo approves "
            "pointing the bridge at a real CERRA camera.")


class ManifestSource:  # real kim shape; NOT used in practice
    """Read base64 JPEG from the browser player's live-frame.json."""

    def __init__(self, manifest_path):
        self.manifest_path = manifest_path

    def read(self, t):  # pragma: no cover - production path, needs Bo OK
        raise NotImplementedError(
            "Wire manifest read + staleness check here only after Bo "
            "approves pointing the bridge at the real CERRA camera.")

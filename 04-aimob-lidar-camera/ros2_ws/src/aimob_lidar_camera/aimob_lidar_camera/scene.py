"""Synthetic roadside scene shared by the LiDAR and camera publishers.

ROS 2 practice project (Dec 2026). This is a *synthetic* scene built to
exercise a ROS 2 LiDAR+camera capture pipeline. It is NOT lab data: no
CCNY AIMOB recording is read, replayed, or reproduced here.

Geometry mirrors the real rig's headline parameters (from the session
sensor_config.json, read-only check 2026-12-22): Ouster OS-1-128,
lidar_mode 1024x10, azimuth window 90-270 deg (180 deg), Axis camera
1280x720 @ 30 fps over RTSP. The demo decimates columns (1024 -> 256)
and image size (1280x720 -> 640x360) so it runs in a plain container.

World frame: x forward (across the road), y left, z up. Sensor at
(0, 0, 3.0) m on a roadside pole, looking along +x.
"""
import numpy as np

SENSOR_POS = np.array([0.0, 0.0, 3.0])
N_BEAMS = 128                 # OS-1-128
V_FOV_DEG = 45.0              # OS-1 vertical FOV
AZ_MIN_DEG, AZ_MAX_DEG = -90.0, 90.0   # 180 deg window (config: 90..270)
MAX_RANGE = 60.0

# object ids
OID_SKY, OID_GROUND, OID_WALL, OID_CAR, OID_PARKED, OID_POLE, OID_PED = range(7)
COLORS = {
    OID_SKY: (135, 180, 220),
    OID_GROUND: (70, 72, 76),
    OID_WALL: (150, 140, 128),
    OID_CAR: (200, 60, 50),
    OID_PARKED: (50, 90, 170),
    OID_POLE: (230, 200, 60),
    OID_PED: (60, 190, 110),
}


def boxes_at(t):
    """Axis-aligned boxes (min, max, oid) at time t seconds."""
    # moving car crossing left->right in front of the sensor, loops
    car_y = -20.0 + (t * 4.0) % 40.0
    # pedestrian walking the other way, closer to the sensor
    ped_y = 14.0 - (t * 1.4) % 28.0
    return [
        # back wall / building facade
        (np.array([40.0, -45.0, 0.0]), np.array([41.0, 45.0, 14.0]), OID_WALL),
        # moving car (4.5 x 1.8 x 1.6 m) at x=18
        (np.array([17.1, car_y - 2.25, 0.0]),
         np.array([18.9, car_y + 2.25, 1.6]), OID_CAR),
        # parked car at x=26
        (np.array([25.1, -8.0, 0.0]), np.array([26.9, -3.5, 1.55]), OID_PARKED),
        # poles
        (np.array([11.85, 9.85, 0.0]), np.array([12.15, 10.15, 6.0]), OID_POLE),
        (np.array([11.85, -12.15, 0.0]), np.array([12.15, -11.85, 6.0]), OID_POLE),
        # pedestrian
        (np.array([9.75, ped_y - 0.25, 0.0]),
         np.array([10.25, ped_y + 0.25, 1.75]), OID_PED),
    ]


def raycast(dirs, t):
    """dirs: (N,3) unit vectors. Returns range (N,), oid (N,), hit (N,3)."""
    origin = SENSOR_POS
    best = np.full(len(dirs), np.inf)
    oid = np.full(len(dirs), OID_SKY, dtype=np.int32)

    # ground plane z=0
    with np.errstate(divide="ignore", invalid="ignore"):
        rg = np.where(dirs[:, 2] < -1e-6, -origin[2] / dirs[:, 2], np.inf)
    m = rg < best
    best[m], oid[m] = rg[m], OID_GROUND

    # AABB slab test per box
    for lo, hi, box_oid in boxes_at(t):
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = 1.0 / dirs
            t0 = (lo - origin) * inv
            t1 = (hi - origin) * inv
        tmin = np.max(np.minimum(t0, t1), axis=1)
        tmax = np.min(np.maximum(t0, t1), axis=1)
        hit = (tmax >= np.maximum(tmin, 0.0)) & (tmin > 0.3)
        m = hit & (tmin < best)
        best[m], oid[m] = tmin[m], box_oid

    valid = np.isfinite(best) & (best <= MAX_RANGE)
    rng = np.where(valid, best, np.inf)
    oid = np.where(valid, oid, OID_SKY)
    pts = origin + dirs * np.where(valid, best, 0.0)[:, None]
    return rng, oid, pts


def lidar_scan(t, n_cols=256, rng_seed=0):
    """One OS-1-128-like scan. Returns dict of arrays for valid returns."""
    az = np.deg2rad(np.linspace(AZ_MIN_DEG, AZ_MAX_DEG, n_cols))
    el = np.deg2rad(np.linspace(-V_FOV_DEG / 2, V_FOV_DEG / 2, N_BEAMS))
    az_g, el_g = np.meshgrid(az, el)          # (128, n_cols)
    dirs = np.stack([np.cos(el_g) * np.cos(az_g),
                     np.cos(el_g) * np.sin(az_g),
                     np.sin(el_g)], axis=-1).reshape(-1, 3)
    rng, oid, pts = raycast(dirs, t)
    ring = np.repeat(np.arange(N_BEAMS), n_cols)
    valid = np.isfinite(rng)
    # intensity: brighter for retroreflective-ish objects, falls with range
    base = np.choose(np.clip(oid, 0, 6), [0, 40, 90, 160, 140, 255, 200])
    inten = np.clip(base * np.exp(-rng / 55.0), 0, 255)
    noise = np.random.default_rng(rng_seed).normal(0, 0.02, rng.shape)
    pts = pts + dirs * noise[:, None]
    return {
        "xyz": pts[valid].astype(np.float32),
        "intensity": inten[valid].astype(np.float32),
        "ring": ring[valid].astype(np.uint16),
        "oid": oid[valid],
        "range": rng[valid],
        "n_cols": n_cols,
    }


def camera_frame(t, width=640, height=360, hfov_deg=90.0):
    """Synthetic RGB frame (height, width, 3) uint8 from the same scene.

    Rendered by raycasting at half resolution and upscaling x2, so it is
    geometrically consistent with the LiDAR scan (same boxes, same t).
    """
    w2, h2 = width // 2, height // 2
    f = (w2 / 2) / np.tan(np.deg2rad(hfov_deg / 2))
    u, v = np.meshgrid(np.arange(w2), np.arange(h2))
    # camera looks along +x, y left, z up; slight downward tilt
    tilt = np.deg2rad(-6.0)
    dirs_cam = np.stack([np.ones_like(u, dtype=float),
                         -(u - w2 / 2) / f,
                         -(v - h2 / 2) / f], axis=-1)
    ct, st = np.cos(tilt), np.sin(tilt)
    dirs = np.stack([ct * dirs_cam[..., 0] - st * dirs_cam[..., 2],
                     dirs_cam[..., 1],
                     st * dirs_cam[..., 0] + ct * dirs_cam[..., 2]], axis=-1)
    dirs = dirs.reshape(-1, 3)
    dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    rng, oid, pts = raycast(dirs, t)

    img = np.zeros((len(dirs), 3), dtype=float)
    for k, col in COLORS.items():
        img[oid == k] = col
    # distance shading + lane stripes on the ground
    shade = np.where(np.isfinite(rng), np.exp(-np.nan_to_num(rng) / 70.0), 1.0)
    img *= (0.35 + 0.65 * shade)[:, None]
    ground = oid == OID_GROUND
    stripe = ground & (np.abs((pts[:, 0] % 7.0) - 3.5) < 0.12) & (pts[:, 0] > 6)
    img[stripe] = (235, 235, 220)
    img = img.reshape(h2, w2, 3).clip(0, 255).astype(np.uint8)
    return np.repeat(np.repeat(img, 2, axis=0), 2, axis=1)

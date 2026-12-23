"""Synthetic RGB-D scene generator.

Dec 2026 practice project (ROS2 hands-on exercise, started 2026-12-22).
This is NOT real camera data and NOT past work experience: every frame is
rendered here by analytic ray casting (ground plane + back wall + boxes +
one sphere) so the depth, intrinsics and ground truth are known exactly.
Pure numpy, so the same code runs on the host and inside ros:jazzy-ros-base.

World frame: X right, Y up, Z forward.  Ground is Y=0, back wall Z=7 m.
Camera optical frame: x right, y down, z forward, pitched down 8 degrees,
height 1.2 m.  Depth values are optical-frame Z (metres), like a real
depth camera, with Gaussian noise (sigma grows with Z^2) and ~1% dropouts
(depth == 0).  No flying pixels / multipath are modelled.
"""
import numpy as np

WIDTH, HEIGHT = 320, 240
FX = FY = 280.0
CX, CY = (WIDTH - 1) / 2.0, (HEIGHT - 1) / 2.0
INTRINSICS = {"width": WIDTH, "height": HEIGHT, "fx": FX, "fy": FY,
              "cx": CX, "cy": CY}
CAM_HEIGHT = 1.2
PITCH_DEG = 8.0
DURATION_S = 8.0  # scene loops over this period


def _camera_axes():
    th = np.deg2rad(PITCH_DEG)
    x_axis = np.array([1.0, 0.0, 0.0])
    y_axis = np.array([0.0, -np.cos(th), -np.sin(th)])   # camera y (down)
    z_axis = np.array([0.0, -np.sin(th), np.cos(th)])    # camera z (fwd)
    return x_axis, y_axis, z_axis


def true_up_in_camera():
    """World up (0,1,0) expressed in the camera optical frame."""
    x_axis, y_axis, z_axis = _camera_axes()
    up = np.array([0.0, 1.0, 0.0])
    return np.array([up @ x_axis, up @ y_axis, up @ z_axis])


def _objects(t):
    """(name, kind, center_world, size_or_radius, rgb) at time t seconds."""
    frac = (t % DURATION_S) / DURATION_S
    moving_x = -1.45 + 1.70 * frac          # crosses left -> centre
    return [
        ("crate_static", "box", np.array([-0.85, 0.35, 2.40]),
         np.array([0.70, 0.70, 0.70]), np.array([230, 126, 34])),
        ("small_box_near", "box", np.array([0.55, 0.20, 1.90]),
         np.array([0.40, 0.40, 0.40]), np.array([39, 174, 96])),
        ("box_moving", "box", np.array([moving_x, 0.30, 3.35]),
         np.array([0.60, 0.60, 0.60]), np.array([192, 57, 160])),
        ("tall_box_far", "box", np.array([1.25, 0.55, 4.30]),
         np.array([0.55, 1.10, 0.55]), np.array([41, 128, 185])),
        ("sphere_far", "sphere", np.array([1.85, 0.30, 4.60]),
         0.30, np.array([241, 196, 15])),
    ]


def camera_pose(t):
    frac = (t % DURATION_S) / DURATION_S
    pos = np.array([0.12 * np.sin(2 * np.pi * frac), CAM_HEIGHT, 0.45 * frac])
    return pos, _camera_axes()


def generate_frame(t, seed=0):
    """Return dict(rgb uint8 HxWx3, depth float32 HxW metres, intrinsics,
    ground_truth list, camera_position_world)."""
    rng = np.random.default_rng(seed + int(round(t * 1000)))
    cam_pos, (x_axis, y_axis, z_axis) = camera_pose(t)

    u, v = np.meshgrid(np.arange(WIDTH), np.arange(HEIGHT))
    rays_cam = np.stack([(u - CX) / FX, (v - CY) / FY,
                         np.ones_like(u, dtype=float)], axis=-1)
    rays_cam /= np.linalg.norm(rays_cam, axis=-1, keepdims=True)
    rays = (rays_cam[..., 0:1] * x_axis + rays_cam[..., 1:2] * y_axis
            + rays_cam[..., 2:3] * z_axis)               # HxWx3 world dirs

    best_t = np.full((HEIGHT, WIDTH), np.inf)
    best_id = np.full((HEIGHT, WIDTH), -1, dtype=int)    # -2 ground, -3 wall
    best_n = np.zeros((HEIGHT, WIDTH, 3))

    def consider(t_hit, mask, obj_id, normals):
        upd = mask & (t_hit < best_t) & (t_hit > 0.05)
        best_t[upd] = t_hit[upd]
        best_id[upd] = obj_id
        best_n[upd] = normals[upd] if normals.ndim == 3 else normals

    # Ground plane Y=0 and back wall Z=7.
    with np.errstate(divide="ignore", invalid="ignore"):
        t_ground = -cam_pos[1] / rays[..., 1]
        t_wall = (7.0 - cam_pos[2]) / rays[..., 2]
    consider(t_ground, rays[..., 1] < -1e-9, -2, np.array([0.0, 1.0, 0.0]))
    consider(t_wall, rays[..., 2] > 1e-9, -3, np.array([0.0, 0.0, -1.0]))

    objects = _objects(t)
    for i, (_name, kind, center, size, _rgb) in enumerate(objects):
        oc = cam_pos - center
        if kind == "box":
            half = size / 2.0
            with np.errstate(divide="ignore", invalid="ignore"):
                t1 = (-half - oc) / rays
                t2 = (half - oc) / rays
            tmin = np.max(np.minimum(t1, t2), axis=-1)
            tmax = np.min(np.maximum(t1, t2), axis=-1)
            axis = np.argmax(np.minimum(t1, t2), axis=-1)
            normals = np.zeros((HEIGHT, WIDTH, 3))
            for a in range(3):
                sel = axis == a
                normals[sel, a] = -np.sign(rays[sel, a])
            consider(tmin, tmax >= np.maximum(tmin, 0.0), i, normals)
        else:  # sphere
            b = np.sum(rays * oc, axis=-1)
            c = np.sum(oc * oc) - size ** 2
            disc = b * b - c
            t_hit = -b - np.sqrt(np.maximum(disc, 0.0))
            hit = cam_pos + rays * t_hit[..., None]
            normals = (hit - center) / size
            consider(t_hit, disc >= 0, i, normals)

    points_world = cam_pos + rays * best_t[..., None]
    depth = np.sum((points_world - cam_pos) * z_axis, axis=-1)  # optical Z

    # --- RGB shading -------------------------------------------------------
    light = np.array([-0.4, 0.8, 0.35])
    light /= np.linalg.norm(light)
    shade = 0.62 + 0.38 * np.maximum(0.0, np.sum(best_n * light, axis=-1))
    rgb = np.zeros((HEIGHT, WIDTH, 3), dtype=float)
    checker = ((np.floor(points_world[..., 0] / 0.5)
                + np.floor(points_world[..., 2] / 0.5)) % 2 == 0)
    ground_col = np.where(checker[..., None],
                          np.array([120, 125, 130]), np.array([95, 100, 108]))
    stripe = (np.floor(points_world[..., 0] / 0.7) % 2 == 0)
    wall_col = np.where(stripe[..., None],
                        np.array([170, 180, 195]), np.array([150, 162, 178]))
    rgb[best_id == -2] = ground_col[best_id == -2]
    rgb[best_id == -3] = wall_col[best_id == -3]
    for i, (_n, _k, _c, _s, col) in enumerate(objects):
        rgb[best_id == i] = col
    rgb = rgb * shade[..., None]
    rgb += rng.normal(0, 2.0, rgb.shape)
    rgb = np.clip(rgb, 0, 255).astype(np.uint8)

    # --- Depth noise + dropouts (simulated sensor effects) -----------------
    sigma = 0.003 + 0.0008 * depth ** 2
    depth_noisy = depth + rng.normal(0, 1, depth.shape) * sigma
    depth_noisy[rng.random(depth.shape) < 0.01] = 0.0
    depth_noisy = np.where(np.isfinite(depth_noisy), depth_noisy, 0.0)
    depth_noisy = np.maximum(depth_noisy, 0.0).astype(np.float32)

    ground_truth = []
    for name, kind, center, size, _col in objects:
        rel = center - cam_pos
        center_cam = np.array([rel @ x_axis, rel @ y_axis, rel @ z_axis])
        ground_truth.append({
            "name": name, "kind": kind,
            "center_world_m": [round(float(x), 3) for x in center],
            "center_camera_m": [round(float(x), 3) for x in center_cam],
            "size_m": ([round(float(x), 3) for x in size]
                       if kind == "box" else [2 * size] * 3),
            "range_to_center_m": round(float(np.linalg.norm(rel)), 3),
        })

    return {"rgb": rgb, "depth": depth_noisy, "intrinsics": dict(INTRINSICS),
            "ground_truth": ground_truth,
            "camera_position_world_m": [round(float(x), 3) for x in cam_pos],
            "t": float(t)}

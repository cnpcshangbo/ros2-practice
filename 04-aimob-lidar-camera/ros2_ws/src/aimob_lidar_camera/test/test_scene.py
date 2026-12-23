"""Offline scene checks (no ROS needed): python3 test/test_scene.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import numpy as np
from aimob_lidar_camera import scene


def main():
    scan = scene.lidar_scan(2.0, n_cols=256)
    xyz = scan["xyz"]
    assert xyz.ndim == 2 and xyz.shape[1] == 3, xyz.shape
    assert 5_000 < len(xyz) < 128 * 256, len(xyz)
    # top beams pass over the 14 m wall -> no return; most rings present
    assert scan["ring"].max() >= 100 and scan["ring"].min() == 0
    assert len(np.unique(scan["ring"])) >= 100
    assert np.all(np.isfinite(xyz))
    # moving car present at t=2 (car_y=-12): some car points near x=18
    car = xyz[scan["oid"] == scene.OID_CAR]
    assert len(car) > 50, len(car)
    assert 16.5 < car[:, 0].mean() < 19.5, car[:, 0].mean()

    img = scene.camera_frame(2.0)
    assert img.shape == (360, 640, 3) and img.dtype == np.uint8
    assert img.std() > 10, img.std()          # not a blank frame

    # car actually moves between t=1 and t=4
    y1 = scene.lidar_scan(1.0)["xyz"][
        scene.lidar_scan(1.0)["oid"] == scene.OID_CAR][:, 1].mean()
    s4 = scene.lidar_scan(4.0)
    y4 = s4["xyz"][s4["oid"] == scene.OID_CAR][:, 1].mean()
    assert y4 - y1 > 8.0, (y1, y4)
    print(f"OK points={len(xyz)} car_points={len(car)} "
          f"img_std={img.std():.1f} car_y {y1:.1f}->{y4:.1f}")


if __name__ == "__main__":
    main()

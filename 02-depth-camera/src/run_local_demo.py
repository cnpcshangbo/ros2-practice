#!/usr/bin/env python3
"""No-ROS quick check: synthetic RGB-D -> pipeline -> printed detections.

Dec 2026 practice project. Simulated depth (see scene.py), not real data.
Usage: python3 src/run_local_demo.py [--save-sample]
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene  # noqa: E402
import pipeline  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--save-sample", action="store_true",
                    help="write data/sample_frame.npz (one RGB-D frame)")
    args = ap.parse_args()

    for t in (0.0, 2.0, 4.0, 6.0):
        frame = scene.generate_frame(t)
        result = pipeline.detect(frame["depth"], frame["intrinsics"])
        true_up = scene.true_up_in_camera()
        normal = np.array(result["plane"]["normal_camera"])
        angle = np.rad2deg(np.arccos(np.clip(normal @ true_up, -1, 1)))
        print(f"t={t:3.1f}s raw_pts={result['n_raw_points']} "
              f"down_pts={len(result['points'])} "
              f"camera_height={result['plane']['camera_height_m']:.3f} m "
              f"(true height {scene.CAM_HEIGHT} m) "
              f"normal_err={angle:.3f} deg "
              f"inliers={result['plane']['inlier_ratio']:.1%} "
              f"obstacles={len(result['obstacles'])}")
        for obs in result["obstacles"]:
            print(f"  #{obs['id']} nearest={obs['nearest_point_m']:.2f} m "
                  f"centroid_range={obs['range_to_centroid_m']:.2f} m "
                  f"azimuth={obs['azimuth_deg']:+.1f} deg "
                  f"size={obs['bbox_size_m']} height={obs['height_above_ground_m']:.2f} m "
                  f"pts={obs['n_points']}")
        print("  ground truth centres (range m): " + ", ".join(
            f"{g['name']}={g['range_to_center_m']:.2f}"
            for g in frame["ground_truth"]))

    if args.save_sample:
        frame = scene.generate_frame(2.0)
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "..", "data", "sample_frame.npz")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        np.savez_compressed(
            out, rgb=frame["rgb"], depth_m=frame["depth"],
            intrinsics_json=json.dumps(frame["intrinsics"]),
            ground_truth_json=json.dumps(frame["ground_truth"]),
            source="SIMULATED depth, analytic ray casting, src/scene.py, "
                   "Dec 2026 practice project - not real camera data")
        print(f"saved {os.path.normpath(out)}")


if __name__ == "__main__":
    main()

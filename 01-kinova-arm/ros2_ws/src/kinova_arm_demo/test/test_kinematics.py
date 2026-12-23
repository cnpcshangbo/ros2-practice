"""Plain-assert kinematics checks (ROS2 practice project, Dec 2026).

Run anywhere numpy exists, no ROS needed:
  PYTHONPATH=ros2_ws/src/kinova_arm_demo python3 ros2_ws/src/kinova_arm_demo/test/test_kinematics.py
"""

import numpy as np

from kinova_arm_demo.kinematics import (
    HOME_Q,
    forward_kinematics,
    geometric_jacobian,
    inverse_kinematics,
)


def main():
    ee, _, _, points = forward_kinematics(HOME_Q)
    print("FK(HOME_Q) ee =", ee.round(4).tolist(), "link points:", len(points))
    assert len(points) == 9  # base + 7 links + tool tip

    # Jacobian vs finite differences.
    q = np.array([0.3, 0.5, -0.4, 1.0, 0.2, 0.6, -0.1])
    J = geometric_jacobian(q)
    eps = 1e-6
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = eps
        fd = (forward_kinematics(q + dq)[0] - forward_kinematics(q - dq)[0]) / (2 * eps)
        assert np.allclose(J[:, i], fd, atol=1e-5), f"Jacobian column {i} mismatch"
    print("geometric Jacobian matches finite differences")

    # IK reaches every demo waypoint to < 1 mm when seeded along the path.
    q = HOME_Q.copy()
    cur = forward_kinematics(q)[0]
    for wp in [(0.45, -0.25, 0.35), (0.45, -0.25, 0.12), (0.45, -0.25, 0.40),
               (0.55, 0.0, 0.45), (0.45, 0.25, 0.40), (0.45, 0.25, 0.12)]:
        wp = np.array(wp, dtype=float)
        for s in np.linspace(0, 1, 41)[1:]:
            q, err, _ = inverse_kinematics(cur + (wp - cur) * s, q)
        print(f"IK -> {wp.tolist()} residual {err*1000:.3f} mm")
        assert err < 1e-3
        cur = wp
    print("ALL KINEMATICS CHECKS PASSED")


if __name__ == "__main__":
    main()

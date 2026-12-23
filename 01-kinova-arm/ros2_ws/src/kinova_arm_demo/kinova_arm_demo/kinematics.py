"""Forward / inverse kinematics for a simplified 7-DOF arm.

ROS2 practice project, Dec 2026. Written as a hands-on exercise; this is
NOT production code and NOT Kinova's official model.

Model: a Gen3-*inspired* serial chain. Like the real Kinova Gen3 the joint
axes alternate (Z, Y, Z, Y, Z, Y, Z) and the reach is roughly 0.9 m, but the
link lengths below are round numbers chosen for this exercise. Do not use
them to control real hardware. The matching simplified URDF is in
``urdf/gen3_inspired_7dof.urdf``.

Method (the DH / FK / IK material, in code):
  * FK: compose one homogeneous transform per joint,
        T_i = Rot(axis_i, q_i) * Trans(offset_i)
    and multiply down the chain. This is the same bookkeeping as a DH table,
    written with explicit axis/offset lists instead of (a, alpha, d, theta).
  * IK: position-only (3-DOF task, 7-DOF arm -> redundant). Geometric
    Jacobian J with columns  axis_i_world x (p_ee - p_i), solved by damped
    least squares (Levenberg-style):
        dq = J^T (J J^T + lambda^2 I)^-1 e
    plus a null-space term that pulls the posture toward a home pose, which
    is what keeps the elbow behaving instead of drifting arbitrarily.
    Orientation of the tool is intentionally NOT controlled in this exercise,
    so the last (roll) joint stays near zero.
"""

import math

import numpy as np

# Joint rotation axes, expressed in each joint's local frame.
JOINT_AXES = [
    np.array([0.0, 0.0, 1.0]),
    np.array([0.0, 1.0, 0.0]),
    np.array([0.0, 0.0, 1.0]),
    np.array([0.0, 1.0, 0.0]),
    np.array([0.0, 0.0, 1.0]),
    np.array([0.0, 1.0, 0.0]),
    np.array([0.0, 0.0, 1.0]),
]

# Translation applied after each joint rotation, in the rotated frame (metres).
LINK_OFFSETS = [
    np.array([0.0, 0.0, 0.10]),  # base riser
    np.array([0.0, 0.0, 0.10]),  # shoulder
    np.array([0.0, 0.0, 0.28]),  # upper arm
    np.array([0.0, 0.0, 0.03]),  # elbow offset
    np.array([0.0, 0.0, 0.28]),  # forearm
    np.array([0.0, 0.0, 0.03]),  # wrist offset
    np.array([0.0, 0.0, 0.08]),  # wrist to flange
]
TOOL_OFFSET = np.array([0.0, 0.0, 0.05])  # flange to tool tip

JOINT_NAMES = [f"joint_{i + 1}" for i in range(7)]
HOME_Q = np.array([0.0, 0.45, 0.0, 0.90, 0.0, 0.45, 0.0])
JOINT_LIMIT = 2.6  # rad, simplified symmetric limit (not the official limits)


def _rotation(axis, angle):
    """Rodrigues' formula: rotation matrix about a unit axis."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ]
    )


def forward_kinematics(q):
    """Return (ee_position, joint_origins, axes_world, link_points).

    joint_origins[i] is a point on joint i's axis (needed for the Jacobian);
    link_points are the polyline vertices used for drawing the arm.
    """
    q = np.asarray(q, dtype=float)
    R = np.eye(3)
    p = np.zeros(3)
    joint_origins, axes_world = [], []
    link_points = [p.copy()]
    for i in range(7):
        joint_origins.append(p.copy())
        axes_world.append(R @ JOINT_AXES[i])
        R = R @ _rotation(JOINT_AXES[i], q[i])
        p = p + R @ LINK_OFFSETS[i]
        link_points.append(p.copy())
    ee = p + R @ TOOL_OFFSET
    link_points.append(ee.copy())
    return ee, joint_origins, axes_world, link_points


def geometric_jacobian(q):
    """3x7 position Jacobian: column i = axis_i x (p_ee - p_i)."""
    ee, origins, axes, _ = forward_kinematics(q)
    return np.column_stack(
        [np.cross(axes[i], ee - origins[i]) for i in range(7)]
    )


def inverse_kinematics(target, q_seed, tol=1e-4, max_iter=200, damping=0.03):
    """Damped-least-squares position IK seeded from the current posture.

    Returns (q, residual_error_m, iterations). Seeding from the previous
    solution is what makes tracking a moving Cartesian target smooth.
    """
    target = np.asarray(target, dtype=float)
    q = np.array(q_seed, dtype=float)
    err = float("inf")
    for it in range(1, max_iter + 1):
        ee, origins, axes, _ = forward_kinematics(q)
        e = target - ee
        err = float(np.linalg.norm(e))
        if err < tol:
            return q, err, it - 1
        J = np.column_stack(
            [np.cross(axes[i], ee - origins[i]) for i in range(7)]
        )
        A = J @ J.T + damping**2 * np.eye(3)
        dq = J.T @ np.linalg.solve(A, e)
        # Null-space posture bias toward HOME_Q (redundancy resolution).
        J_pinv = J.T @ np.linalg.inv(A)
        dq = dq + (np.eye(7) - J_pinv @ J) @ (0.02 * (HOME_Q - q))
        step = np.linalg.norm(dq)
        if step > 0.2:  # cap the step so a far target cannot make q jump
            dq *= 0.2 / step
        q = np.clip(q + dq, -JOINT_LIMIT, JOINT_LIMIT)
    ee, _, _, _ = forward_kinematics(q)
    return q, float(np.linalg.norm(target - ee)), max_iter

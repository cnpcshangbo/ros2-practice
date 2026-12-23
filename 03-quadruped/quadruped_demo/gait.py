"""Classic trot-gait controller for the Unitree Go2 MuJoCo model.

Dec 2026 practice project (ROS2 hands-on exercise). This is classical
control only: foot-trajectory generation + analytic IK + joint PD.
No reinforcement learning is used anywhere.

Approach
--------
- Each leg gets a desired foot position in its hip frame.
- Trot gait: diagonal leg pairs (FL+RR, FR+RL) move in phase, the two
  pairs are half a cycle apart. During stance the foot sweeps backward
  relative to the body at the commanded velocity; during swing it
  returns forward on a raised (sinusoidal) arc.
- Turning is handled Raibert-style: the per-leg stride vector includes
  the tangential velocity omega x r of that hip, so left/right legs
  take different stride lengths and the robot yaws.
- Foot targets are converted to joint angles with analytic IK
  (abduction + 2-link sagittal chain, L1 = L2 = 0.213 m) and tracked
  by a joint-space PD torque controller.
"""
import math

# Leg order used everywhere: FL, FR, RL, RR (matches the MJCF actuators).
LEG_NAMES = ["FL", "FR", "RL", "RR"]
# Hip (abduction joint) position in the base frame [m].
HIP_XY = [(0.1934, 0.0465), (0.1934, -0.0465),
          (-0.1934, 0.0465), (-0.1934, -0.0465)]
# Lateral offset from abduction axis to thigh sagittal plane [m] (signed).
HIP_LATERAL = [0.0955, -0.0955, 0.0955, -0.0955]
# Trot phase offsets: diagonal pairs together.
PHASE_OFFSET = [0.0, math.pi, math.pi, 0.0]

L1 = 0.213  # thigh length [m]
L2 = 0.213  # calf length [m]
NOMINAL_Z = -0.29  # nominal foot height below hip [m] (body rides ~0.30 m)


def leg_ik(leg, px, py, pz):
    """Analytic IK. Foot target (px, py, pz) relative to the hip
    (abduction) origin, in the base frame orientation.
    Returns (q_abduction, q_thigh, q_calf)."""
    lat = HIP_LATERAL[leg]
    # Abduction: rotate about x so the foot lands in the thigh plane (y'=lat).
    r = math.hypot(py, pz)
    phi = math.atan2(pz, py)
    cos_term = max(-1.0, min(1.0, lat / r))
    # Two branches; pick the one closer to zero abduction.
    cands = [phi - math.acos(cos_term), phi + math.acos(cos_term)]
    q0 = min(cands, key=lambda a: abs((a + math.pi) % (2 * math.pi) - math.pi))
    # Sagittal coordinates relative to the thigh origin.
    z_s = -math.sin(q0) * py + math.cos(q0) * pz
    x_s = px
    d = math.hypot(x_s, z_s)
    d = min(d, L1 + L2 - 1e-4)
    # Knee (calf) angle, negative = knee bent backward (Go2 convention).
    cos_knee = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q2 = -math.acos(max(-1.0, min(1.0, cos_knee)))
    alpha = math.atan2(x_s, -z_s)
    cos_beta = (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)
    beta = math.acos(max(-1.0, min(1.0, cos_beta)))
    # Positive thigh rotation swings the leg toward -x, hence -alpha.
    q1 = beta - alpha
    return q0, q1, q2


class TrotController:
    """Maps a body velocity command (vx, vy, omega) to joint targets."""

    def __init__(self, freq=2.2, step_height=0.10, duty=0.5,
                 stride_gain=1.4):
        self.freq = freq            # gait frequency [Hz]
        self.step_height = step_height
        self.duty = duty            # stance fraction of the cycle
        # Open-loop calibration: foot slip + PD tracking lag make the
        # achieved speed ~1/1.4 of the geometric stride prediction,
        # so strides are scaled up by this factor (measured, see README).
        self.stride_gain = stride_gain
        self.phase = 0.0            # global gait phase [rad]

    def foot_targets(self, vx, vy, omega, dt):
        """Advance the gait phase by dt and return 4 foot targets,
        each (x, y, z) relative to that leg's hip origin."""
        speed = math.hypot(vx, vy) + abs(omega) * 0.2
        # Only advance the gait when actually commanded to move; when the
        # command is ~zero the feet settle back to nominal stance.
        if speed > 0.02:
            self.phase = (self.phase + 2 * math.pi * self.freq * dt) % (2 * math.pi)
        period = 1.0 / self.freq
        targets = []
        for leg in range(4):
            hx, hy = HIP_XY[leg]
            # Velocity of this hip due to body motion; the foot must sweep
            # opposite to it during stance (Raibert-style stride placement).
            foot_vx = self.stride_gain * (vx - omega * hy)
            foot_vy = self.stride_gain * (vy + omega * hx)
            # Half-stride: foot travels foot_v * stance_time during stance,
            # centred on the nominal position.
            half_x = foot_vx * period * self.duty / 2.0
            half_y = foot_vy * period * self.duty / 2.0
            ph = (self.phase + PHASE_OFFSET[leg]) % (2 * math.pi)
            u = ph / (2 * math.pi)  # cycle fraction 0..1
            if speed <= 0.02:
                fx, fy, fz = 0.0, HIP_LATERAL[leg], NOMINAL_Z
            elif u < self.duty:
                # Stance: linear sweep from +half to -half, foot on ground.
                s = u / self.duty
                fx = half_x * (1 - 2 * s)
                fy = HIP_LATERAL[leg] + half_y * (1 - 2 * s)
                fz = NOMINAL_Z
            else:
                # Swing: return from -half to +half on a raised arc.
                s = (u - self.duty) / (1 - self.duty)
                fx = half_x * (2 * s - 1)
                fy = HIP_LATERAL[leg] + half_y * (2 * s - 1)
                fz = NOMINAL_Z + self.step_height * math.sin(math.pi * s)
            targets.append((fx, fy, fz))
        return targets

    def joint_targets(self, vx, vy, omega, dt):
        """12 joint position targets in MJCF actuator order."""
        out = []
        for leg, (fx, fy, fz) in enumerate(self.foot_targets(vx, vy, omega, dt)):
            out.extend(leg_ik(leg, fx, fy, fz))
        return out

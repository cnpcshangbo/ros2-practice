"""Local (no-ROS) smoke test of the trot controller against MuJoCo.
Used to tune gains before wiring the same controller into ROS2 nodes."""
import math, os, sys
import numpy as np
import mujoco
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "quadruped_demo"))
from gait import TrotController

HERE = os.path.dirname(os.path.abspath(__file__))
model = mujoco.MjModel.from_xml_path(os.path.join(HERE, "model", "scene.xml"))
print("timestep", model.opt.timestep, "nu", model.nu, "mass", model.body_mass.sum())

def run(seq, kp=80.0, kd=2.0, freq=2.5, label=""):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] = 0.32
    ctrl = TrotController(freq=freq)
    dt = model.opt.timestep
    log = []
    t = 0.0
    for dur, vx, vy, om in seq:
        steps = int(dur / dt)
        for i in range(steps):
            q_des = np.array(ctrl.joint_targets(vx, vy, om, dt))
            q = data.qpos[7:19]; qd = data.qvel[6:18]
            tau = kp * (q_des - q) - kd * qd
            data.ctrl[:] = np.clip(tau, model.actuator_ctrlrange[:, 0],
                                   model.actuator_ctrlrange[:, 1])
            mujoco.mj_step(model, data)
            t += dt
            if i % 250 == 0:
                log.append((t, *data.qpos[:3], *data.qvel[:3]))
    x, y, z = data.qpos[:3]
    quat = data.qpos[3:7]
    yaw = math.atan2(2*(quat[0]*quat[3]+quat[1]*quat[2]),
                     1-2*(quat[2]**2+quat[3]**2))
    print(f"{label}: end pos=({x:.2f},{y:.2f},{z:.2f}) yaw={math.degrees(yaw):.1f}deg")
    for row in log[::4]:
        print("  t=%5.1f pos=(%6.2f,%6.2f,%.2f) vel=(%5.2f,%5.2f,%5.2f)" % row)
    return data

seq = [(2,0,0,0),(6,0.4,0,0),(4,0.2,0,0.5),(3,0.3,0,0),(3,0,0,0)]
run(seq, label="kp80 kd2 f2.5")

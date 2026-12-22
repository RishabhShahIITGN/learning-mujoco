import mujoco
import mujoco.viewer
import numpy as np
import time
import math
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
xml_path = REPO_ROOT / "assets" / "universal_robots_ur5e" / "lesson7_ik.xml"

model = mujoco.MjModel.from_xml_path(str(xml_path))
data = mujoco.MjData(model)

# 1. TURN OFF THE WELD MAGIC!
# We set eq_active[0] to 0, which disables the <weld> tag.
model.eq_active0[0] = 0

mujoco.mj_resetDataKeyframe(model, data, 0)

target_id = model.body("target").mocapid[0]
site_id = model.site("attachment_site").id

# Prepare empty matrices to hold our mathematical derivatives (The Jacobian)
jacp = np.zeros((3, model.nv)) # 3D Position Jacobian
jacr = np.zeros((3, model.nv)) # 3D Rotation Jacobian

step_count = 0

with mujoco.viewer.launch_passive(model, data) as viewer:
    start_time = time.time()
    
    while viewer.is_running():
        time_now = time.time() - start_time
        
        # 1. Move the Red Ball (Our Target)
        target_pos = np.array([0.5, 0.5 * math.cos(time_now), 0.1])
        data.mocap_pos[target_id] = target_pos
        
        # ========================================================
        # 2. THE REAL INVERSE KINEMATICS MATH
        # ========================================================
        
        # Where is the white ball right now?
        current_pos = data.site_xpos[site_id]
        
        # What is the distance between the white ball and red ball?
        error = target_pos - current_pos
        
        # Get the Jacobian matrix from MuJoCo
        mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
        
        # Calculate the required joint changes using the Pseudo-Inverse (pinv)
        # Math translation: delta_angles = inverse_Jacobian * error_distance
        dq = np.linalg.pinv(jacp) @ error
        
        # Add these calculated changes to our current motor angles
        step_size = 0.5 # A speed multiplier so the arm doesn't fly out of control
        data.qpos += dq * step_size
        
        # Send these mathematically calculated angles to the robot's real motors!
        data.ctrl[:] = data.qpos
        # ========================================================

        mujoco.mj_step(model, data)
        viewer.sync()

        if step_count % 50 == 0:
            err_mm = np.linalg.norm(error) * 1000
            print(f"[math IK] err={err_mm:6.2f} mm | vec={np.round(error, 4)}")
        step_count += 1

        time.sleep(0.005)
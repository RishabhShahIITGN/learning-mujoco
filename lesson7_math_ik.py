import mujoco
import mujoco.viewer
import numpy as np
import time
import math
import os

current_dir = os.path.dirname(os.path.abspath(__file__))
xml_path = os.path.join(current_dir, "mujoco_menagerie/universal_robots_ur5e/lesson7_ik.xml")

model = mujoco.MjModel.from_xml_path(xml_path)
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

with mujoco.viewer.launch_passive(model, data) as viewer:
    start_time = time.time()
    
    while viewer.is_running():
        time_now = time.time() - start_time
        
        # 1. Move the Red Ball (Our Target)
        if int(time_now * 10) % 50 == 0: # Triggers every 5 seconds
            target_pos = np.array([0.5, np.random.uniform(-0.4, 0.4), 0.1])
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
        print(error)
        time.sleep(0.005)
import mujoco
import mujoco.viewer
import numpy as np
import time
import math
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
xml_path = REPO_ROOT / "assets" / "universal_robots_ur5e" / "lesson7_ik.xml"

# Check if file exists
if not xml_path.exists():
    print(f"Error: Could not find the XML file at: {xml_path}")
    exit()

model = mujoco.MjModel.from_xml_path(str(xml_path))
data = mujoco.MjData(model)

mujoco.mj_resetDataKeyframe(model, data, 0)

# Get the ID of the mocap body and end-effector site
target_id = model.body("target").mocapid[0]
site_id = model.site("attachment_site").id
step_count = 0

with mujoco.viewer.launch_passive(model, data) as viewer:
    print("IK Simulation Started! Watch the Karate Chop.")
    
    start_time = time.time()
    while viewer.is_running():
        time_now = time.time() - start_time
        
        # DEFINING A SWEEP MOTION
        # We want to sweep from Y = +0.5 to Y = -0.5
        # We use cos(time) to go back and forth
        
        sweep_y = 0.5 * math.cos(time_now)
        
        # Fixed X distance (Forward reach)
        x = 0.5
        
        # LOW HEIGHT (To hit the box)
        # We set Z to 0.1 so the hand scrapes just above the table
        z = 0.1
        
        # Update the ghost target position
        target_pos = np.array([x, sweep_y, z])
        data.mocap_pos[target_id] = target_pos
        
        mujoco.mj_step(model, data)
        viewer.sync()

        error = target_pos - data.site_xpos[site_id]
        if step_count % 50 == 0:
            err_mm = np.linalg.norm(error) * 1000
            print(f"[weld IK] err={err_mm:6.2f} mm | vec={np.round(error, 4)}")
        step_count += 1

        time.sleep(0.005)
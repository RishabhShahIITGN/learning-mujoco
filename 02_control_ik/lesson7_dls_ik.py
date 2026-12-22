import math
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
xml_path = REPO_ROOT / "assets" / "universal_robots_ur5e" / "lesson7_ik.xml"

if not xml_path.exists():
    print(f"Error: Could not find the XML file at: {xml_path}")
    exit()

model = mujoco.MjModel.from_xml_path(str(xml_path))
data = mujoco.MjData(model)

# Disable the <weld> constraint BEFORE resetting keyframe
model.eq_active0[0] = 0
mujoco.mj_resetDataKeyframe(model, data, 0)

target_id = model.body("target").mocapid[0]
site_id = model.site("attachment_site").id

jacp = np.zeros((3, model.nv))  # 3D Position Jacobian
jacr = np.zeros((3, model.nv))  # 3D Rotation Jacobian (reserved for 6-DOF upgrade)

damping = 0.05  # lambda: larger = smoother near singularities, slightly more lag
step_size = 0.5
eye3 = np.eye(3)
step_count = 0

with mujoco.viewer.launch_passive(model, data) as viewer:
    print(f"DLS IK Simulation Started (lambda={damping}, step_size={step_size}).")
    start_time = time.time()

    while viewer.is_running():
        time_now = time.time() - start_time

        # 1. Move the red ghost target
        target_pos = np.array([0.5, 0.5 * math.cos(time_now), 0.1])
        data.mocap_pos[target_id] = target_pos

        # 2. Compute position error
        current_pos = data.site_xpos[site_id]
        error = target_pos - current_pos

        # 3. Compute position Jacobian
        mujoco.mj_jacSite(model, data, jacp, jacr, site_id)

        # 4. Damped Least Squares (Levenberg-Marquardt) step:
        #    dq = J^T (J J^T + lambda^2 I)^(-1) error
        JJt = jacp @ jacp.T + (damping ** 2) * eye3
        dq = jacp.T @ np.linalg.solve(JJt, error)

        # 5. Apply damped step and align position actuators
        data.qpos += dq * step_size
        data.ctrl[:] = data.qpos

        mujoco.mj_step(model, data)
        viewer.sync()

        if step_count % 50 == 0:
            err_mm = np.linalg.norm(error) * 1000.0
            dq_norm = np.linalg.norm(dq)
            print(
                f"[DLS IK] err={err_mm:6.2f} mm | |dq|={dq_norm:6.3f} rad | "
                f"vec={np.round(error, 4)}"
            )
        step_count += 1

        time.sleep(0.005)

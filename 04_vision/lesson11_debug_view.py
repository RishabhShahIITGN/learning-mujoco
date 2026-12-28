import sys
from pathlib import Path
import mujoco
import numpy as np
import imageio

REPO_ROOT = Path(__file__).resolve().parent.parent
MEDIA_DIR = REPO_ROOT / "media"
MEDIA_DIR.mkdir(exist_ok=True)
sys.path.insert(0, str(REPO_ROOT / "03_rl"))
from ur5_env import UR5ReachEnv

# 1. Start Environment
env = UR5ReachEnv()
env.reset()

print("DEBUG MODE: Teleporting ball to face...")

# 2. Force Robot Pose (horizontal eye-in-hand camera, slight downward view via shoulder/elbow)
# [Base, Shoulder, Elbow, Wrist1, Wrist2, Wrist3]
pose = np.array([0, -1.57, 1.57, -1.57, -1.57, 0], dtype=np.float32)
env.data.qpos[:] = pose
mujoco.mj_forward(env.model, env.data)

# 3. Place the green target ball directly along the eye_in_hand optical axis (-Z)
cam_id = mujoco.mj_name2id(env.model, mujoco.mjtObj.mjOBJ_CAMERA, "eye_in_hand")
cam_pos = env.data.cam_xpos[cam_id]
cam_forward = -env.data.cam_xmat[cam_id].reshape(3, 3)[:, 2]
target_id = env.model.body("target").mocapid[0]
env.data.mocap_pos[target_id] = cam_pos + 0.30 * cam_forward

# 4. Update kinematics
mujoco.mj_forward(env.model, env.data)

# 5. Snap Picture
renderer = mujoco.Renderer(env.model, height=480, width=640)
renderer.update_scene(env.data, camera="eye_in_hand")
pixels = renderer.render()

output_path = MEDIA_DIR / "robot_view_debug.png"
imageio.imwrite(str(output_path), pixels)
print(f"Saved '{output_path}'. You MUST see the green ball now!")
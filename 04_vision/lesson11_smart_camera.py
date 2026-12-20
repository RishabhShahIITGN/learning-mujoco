import sys
from pathlib import Path
import mujoco
import numpy as np
import imageio
from stable_baselines3 import PPO

REPO_ROOT = Path(__file__).resolve().parent.parent
MEDIA_DIR = REPO_ROOT / "media"
MEDIA_DIR.mkdir(exist_ok=True)
MODEL_PATH = REPO_ROOT / "models" / "ur5_reach_model"
sys.path.insert(0, str(REPO_ROOT / "03_rl"))
from ur5_env import UR5ReachEnv

# 1. Setup Environment
env = UR5ReachEnv()
obs, _ = env.reset()

# 2. Load the Trained Brain
model = PPO.load(str(MODEL_PATH), env=env)
print("Brain loaded! Moving robot to the ball...")

# 3. Let the AI drive for 60 steps
# This moves the hand (and the camera) right up to the target
# ... inside the loop ...
for i in range(1000):
    action, _ = model.predict(obs, deterministic=True)
    obs, _, terminated, truncated, _ = env.step(action)
    
    # Calculate distance for debugging
    # The last 3 numbers of obs are the relative vector (Distance X, Y, Z)
    distance = np.linalg.norm(obs[-3:])
    print(f"Step {i}: Distance to ball = {distance:.3f} m")

    if terminated:
        print("TARGET HIT! Taking picture...")
        break

# 4. Snap the Picture
print("Taking photo now...")
renderer = mujoco.Renderer(env.model, height=480, width=640)
renderer.update_scene(env.data, camera="eye_in_hand")
pixels = renderer.render()

output_path = MEDIA_DIR / "robot_view_smart.png"
imageio.imwrite(str(output_path), pixels)
print(f"Success! Open '{output_path}'")
from pathlib import Path
from ur5_env import UR5ReachEnv
from stable_baselines3 import PPO

REPO_ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = REPO_ROOT / "models"
MODELS_DIR.mkdir(exist_ok=True)
model_path = MODELS_DIR / "ur5_reach_model"

# 1. Instantiate Environment
env = UR5ReachEnv(render_mode="human")

# 2. Create Model
model = PPO("MlpPolicy", env, verbose=1)

print("------------------------------------------------")
print("STARTING UR5e TRAINING (With Relative Coordinates)")
print("------------------------------------------------")

# 3. Train
# With relative coordinates, 100k steps should be enough to see hitting!
model.learn(total_timesteps=100000)

print("------------------------------------------------")
print("TRAINING DONE! SAVING MODEL...")
print("------------------------------------------------")

# 4. SAVE THE MODEL (Crucial Step!)
model.save(str(model_path))

print(f"Model saved as '{model_path}.zip'. Now you can run the test script.")
from pathlib import Path
from ur5_env import UR5ReachEnv
from stable_baselines3 import PPO

REPO_ROOT = Path(__file__).resolve().parent.parent
model_path = REPO_ROOT / "models" / "ur5_reach_model"

env = UR5ReachEnv(render_mode="human")

# Assuming your script saved the model as "ur5_reach_model" or similar
try:
    model = PPO.load(str(model_path), env=env)
except Exception:
    print(f"Model not found at '{model_path}.zip'! Did you save it?")
    exit()

obs, _ = env.reset()
while True:
    action, _ = model.predict(obs, deterministic=True)
    obs, _, terminated, truncated, _ = env.step(action)
    if terminated or truncated:
        obs, _ = env.reset()
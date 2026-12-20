from pathlib import Path
import gymnasium as gym
from stable_baselines3 import PPO

REPO_ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = REPO_ROOT / "models"
MODELS_DIR.mkdir(exist_ok=True)

# 1. CREATE ENVIRONMENT HEADLESS (Super Fast!)
env = gym.make("Reacher-v4")

# 2. DEFINE THE BRAIN
model = PPO("MlpPolicy", env, verbose=1)

print("---------------------------------------")
print("STARTING FAST HEADLESS TRAINING...")
print("---------------------------------------")

# 3. TRAIN
# Reaching is harder than balancing! 
# It usually needs 100k+ steps to get perfect, but 
# we will do 20k just to see it start learning.
model.learn(total_timesteps=200000)

print("---------------------------------------")
print("TRAINING FINISHED! Saving model...")
print("---------------------------------------")

# Save the brain
model.save(str(MODELS_DIR / "my_reacher_robot"))

# THE TRICK: Switch to "Human" mode for testing!
env.close() # Close the invisible background environment
env = gym.make("Reacher-v5", render_mode="human") # Reopen it with the screen!

# 4. TEST
obs, info = env.reset()

while True:
    action, _states = model.predict(obs, deterministic=True)
    obs, rewards, dones, truncated, info = env.step(action)
    
    # If the time runs out, reset
    if truncated or dones:
        obs, info = env.reset()
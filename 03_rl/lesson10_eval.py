from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from ur5_env import UR5ReachEnv

REPO_ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = REPO_ROOT / "models" / "ur5_reach_model"


def evaluate(n_episodes=100, seed=0):
    env = UR5ReachEnv(render_mode=None)
    model = PPO.load(str(MODEL_PATH), env=env)

    successes = 0
    min_distances_mm = []
    episode_returns = []
    steps_to_hit = []

    for ep in range(n_episodes):
        obs, _ = env.reset(seed=seed + ep)
        ep_return = 0.0
        min_dist = float("inf")

        for step in range(env.max_steps):
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            ep_return += reward
            dist = info["distance"]
            if dist < min_dist:
                min_dist = dist
            if terminated:
                successes += 1
                steps_to_hit.append(step + 1)
                break
            if truncated:
                break

        min_distances_mm.append(min_dist * 1000.0)
        episode_returns.append(ep_return)

    env.close()

    print(f"=== UR5ReachEnv Evaluation ({n_episodes} episodes, seed={seed}) ===")
    print(f"  Success rate (<50 mm):   {successes}/{n_episodes} ({100.0 * successes / n_episodes:.1f}%)")
    print(f"  Mean min distance:       {np.mean(min_distances_mm):.2f} mm")
    print(f"  Median min distance:     {np.median(min_distances_mm):.2f} mm")
    print(f"  Min / Max min distance:  {np.min(min_distances_mm):.2f} / {np.max(min_distances_mm):.2f} mm")
    print(f"  Mean episode return:     {np.mean(episode_returns):.2f}")
    if steps_to_hit:
        mean_steps = np.mean(steps_to_hit)
        print(f"  Mean steps to hit:       {mean_steps:.1f} ({mean_steps * 0.02:.2f} s sim time)")


if __name__ == "__main__":
    evaluate()

from pathlib import Path

import imageio
from stable_baselines3 import PPO
from ur5_env import UR5ReachEnv

REPO_ROOT = Path(__file__).resolve().parent.parent
model_path = REPO_ROOT / "models" / "ur5_reach_model"
media_dir = REPO_ROOT / "media"
media_dir.mkdir(exist_ok=True)


def main():
    env = UR5ReachEnv(render_mode="rgb_array")

    try:
        model = PPO.load(str(model_path), env=env)
        print("Model loaded successfully!")
    except Exception:
        print(f"Error: Could not find '{model_path}.zip'.")
        env.close()
        exit(1)

    print("Recording video (300 steps at 30 fps)...")
    frames = []
    obs, _ = env.reset(seed=42)

    for _ in range(300):
        action, _ = model.predict(obs, deterministic=True)
        obs, _, terminated, truncated, _ = env.step(action)
        frames.append(env.render())
        if terminated or truncated:
            obs, _ = env.reset()

    env.close()

    video_path = media_dir / "ur5_victory.mp4"
    imageio.mimsave(str(video_path), frames, fps=30)
    print(f"DONE! Video saved as '{video_path}'.")


if __name__ == "__main__":
    main()

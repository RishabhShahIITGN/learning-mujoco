from pathlib import Path

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.monitor import Monitor
from ur5_env import UR5ReachEnv

REPO_ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = REPO_ROOT / "models"
MODELS_DIR.mkdir(exist_ok=True)
model_path = MODELS_DIR / "ur5_reach_model"
best_dir = MODELS_DIR / "ur5_reach_best"

TOTAL_TIMESTEPS = 300_000


def main():
    # Headless training environment for high throughput
    train_env = Monitor(UR5ReachEnv(render_mode=None))
    eval_env = Monitor(UR5ReachEnv(render_mode=None))

    eval_callback = EvalCallback(
        eval_env,
        best_model_save_path=str(best_dir),
        eval_freq=20_000,
        n_eval_episodes=20,
        deterministic=True,
        verbose=1,
    )

    model = PPO(
        "MlpPolicy",
        train_env,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        seed=42,
        verbose=1,
    )

    print("Starting headless UR5e PPO training...")
    model.learn(total_timesteps=TOTAL_TIMESTEPS, callback=eval_callback)

    # Prefer the best evaluated checkpoint if it exists
    best_model_zip = best_dir / "best_model.zip"
    if best_model_zip.exists():
        best_model = PPO.load(str(best_dir / "best_model"), env=train_env)
        best_model.save(str(model_path))
        print(f"Saved best evaluated model to '{model_path}.zip'.")
    else:
        model.save(str(model_path))
        print(f"Saved final model to '{model_path}.zip'.")

    train_env.close()
    eval_env.close()


if __name__ == "__main__":
    main()

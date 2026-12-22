# `03_rl` — Reinforcement Learning with PPO (In-Depth Guide)

This folder moves from classical control (`02_control_ik/`) to **Deep Reinforcement Learning** using **Gymnasium** and **Stable-Baselines3 (PPO)** — starting with built-in MuJoCo benchmarks and culminating in a **custom 6-DOF UR5e reaching environment**.

Run any script from the repository root:

```bash
python 03_rl/lesson8_rl.py              # Train & watch InvertedPendulum-v5
python 03_rl/lesson9_reacher.py         # Train headless Reacher-v4, test Reacher-v5
python 03_rl/lesson10_test.py           # Evaluate saved models/ur5_reach_model.zip
python 03_rl/lesson10_train.py          # Retrain UR5e PPO policy (100k steps)
python 03_rl/lesson10_record_video.py   # Record 300-frame rollout to media/ur5_victory.mp4
```

---

## Core Mental Model (The RL Loop)

Every RL script in this folder runs the same feedback loop:

```text
Agent (PPO Policy) ──action──▶ Environment (MuJoCo)
        ▲                              │
        └──── obs, reward, done ───────┘
```

| Concept | What it is |
| :--- | :--- |
| **Observation (`obs`)** | Numbers the agent sees to decide what to do (e.g., joint angles, velocities, relative distance to target). |
| **Action (`action`)** | Continuous commands output by the neural network (e.g., torque or joint target deltas). |
| **Reward (`reward`)** | Scalar feedback signal telling the agent how well it is doing. RL maximizes cumulative reward. |
| **Policy (`MlpPolicy`)** | A standard multi-layer perceptron neural network mapping `obs → action`. |
| **PPO** | Proximal Policy Optimization — a stable, widely used on-policy RL algorithm for continuous control. |
| **`terminated` vs. `truncated`** | **`terminated`**: task succeeded/failed (e.g., target hit). **`truncated`**: episode ran out of time (`max_steps`). |

---

## Lesson 8: `lesson8_rl.py` — RL "Hello World" (`InvertedPendulum-v5`)

### What Happens
Trains a PPO agent (`MlpPolicy`) for **`50,000` timesteps** to keep a pole balanced upright on a moving cart, saves the policy to `models/my_balanced_stick.zip`, and loops forever demonstrating the trained policy deterministically.

### Key Concepts
- **Built-in Gymnasium MuJoCo env**: `gym.make("InvertedPendulum-v5", render_mode="human")` handles physics, observations, and rewards automatically.
- **Stochastic training vs. deterministic testing**: During `model.learn(...)`, PPO explores by sampling actions with noise. During evaluation, `model.predict(obs, deterministic=True)` picks the best mean action with no noise.
- **Why rendering slows training**: Passing `render_mode="human"` during training lets you watch learning live, but it is far slower than headless training (addressed in Lesson 9).

---

## Lesson 9: `lesson9_reacher.py` — Headless Training (`Reacher-v4` / `Reacher-v5`)

### What Happens
Trains a PPO agent on the 2-joint planar arm **headless** (`Reacher-v4`, no window) for **`200,000` timesteps**, saves to `models/my_reacher_robot.zip`, closes the training env, and reopens with `render_mode="human"` to watch the trained arm reach random targets.

### Key Concepts
- **Headless train → rendered test**: Separating training (`render_mode=None`) from visualization (`render_mode="human"`) gives a massive speedup while still letting you inspect the learned behavior.
- **Minor cleanup notes**:
  - The script comment says `"we will do 20k"`, while the code actually trains for **`200000`** steps.
  - It trains on `Reacher-v4` and evaluates on `Reacher-v5` — unifying both to `Reacher-v5` ensures exact env consistency.

---

## Lesson 10: Custom 6-DOF UR5e Reaching Environment

### `ur5_env.py` — The Custom `gym.Env` Wrapper
Bridges `assets/universal_robots_ur5e/lesson10_ur5_rl.xml` with Stable-Baselines3. The target is a solid green collision-free mocap sphere (`size="0.15"`, `rgba="0 1 0 1"`, `contype="0" conaffinity="0"`).

| Property | Value | Notes |
| :--- | :--- | :--- |
| **Action space** | `Box(-1.0, 1.0, shape=(6,))` | Incremental joint target delta: `ctrl = clip(ctrl + action * 0.1, -3.14, 3.14)` |
| **Observation space** | `Box(-inf, inf, shape=(15,))` | `[qpos (6), qvel (6), dist_vec (3)]` where `dist_vec = target_pos - hand_pos` |
| **Control rate** | `50 Hz` | `10` MuJoCo sub-steps per RL step (`10 × 0.002 s = 0.02 s`) |
| **Target sampling box** | `x ∈ [0.3, 0.7]`, `y ∈ [-0.3, 0.3]`, `z ∈ [0.2, 0.6]` | Uniformly sampled in meters each `reset()` |
| **Reset joint pose** | `[-1.57, -1.57, 1.57, -1.57, -1.57, 0]` | Fixed starting pose (`qvel = 0`) |
| **Reward** | `-distance` (+`100.0` bonus if `distance < 0.05 m`) | Dense shaping + sparse success bonus |
| **Episode end** | `distance < 0.05 m` (`terminated`) or `500` steps (`truncated`) | Max episode duration = `10.0 s` sim time |

### Why Relative Coordinates (`dist_vec`) Matter
Instead of feeding raw `target_pos` (`[x, y, z]`) to the neural network, `_get_obs()` computes:

```python
dist_vec = target_pos - hand_pos
return np.concatenate([qpos, qvel, dist_vec]).astype(np.float32)
```

Giving the agent the **error vector directly** makes learning dramatically faster — the network doesn't have to memorize forward kinematics from scratch just to figure out which direction the target is!

### `lesson10_train.py`, `lesson10_test.py`, `lesson10_record_video.py`
- **`lesson10_train.py`**: Instantiates `UR5ReachEnv(render_mode="human")`, runs `PPO("MlpPolicy", env).learn(total_timesteps=100000)`, and saves `models/ur5_reach_model.zip`.
- **`lesson10_test.py`**: Loads `models/ur5_reach_model.zip` and runs an infinite deterministic evaluation loop in the interactive viewer.
- **`lesson10_record_video.py`**: Runs `300` deterministic steps without a GUI window, renders frames with `mujoco.Renderer(env.model, height=480, width=640)`, and saves `media/ur5_victory.mp4` at `30 fps`.

---

## Known Limitations & High-Value Upgrades

Reading `ur5_env.py` closely reveals several concrete improvements worth making as a next step:

1. **`ctrl` is not reset in `reset()`**: `reset()` sets `self.data.qpos[:] = reset_pose` and `qvel[:] = 0`, but leaves `self.data.ctrl[:]` holding the previous episode's last command. Adding `self.data.ctrl[:] = reset_pose` prevents a jump on step 1.
2. **Non-reproducible RNG**: `reset()` calls `np.random.uniform(...)` instead of Gymnasium's `self.np_random.uniform(...)`, so passing `seed=` does not give deterministic target placement.
3. **Rendering during training**: `lesson10_train.py` uses `render_mode="human"`, which slows down 100k-step training significantly compared to `render_mode=None`.
4. **No `check_env()` / evaluation metrics**: Running `stable_baselines3.common.env_checker.check_env(UR5ReachEnv())` catches subtle Gymnasium API issues, and logging success rate over 100 episodes gives an objective metric (instead of just watching one rollout).
5. **No action smoothness penalty**: Adding a small penalty like `-0.01 * np.sum(action**2)` discourages jittery motions.
6. **Print spam inside `step()`**: Printing `"TARGET HIT! +100 Points"` inside the environment slows/clutters training logs; prefer putting `"is_success": True` in the returned `info` dict.
7. **`render_mode="rgb_array"`**: `lesson10_record_video.py` passes `render_mode="rgb_array"`, though `UR5ReachEnv` doesn't implement `render()` — it works because the recording script creates its own `mujoco.Renderer` directly.

---

## RL vs. Inverse Kinematics (`02_control_ik/`)

| Aspect | Inverse Kinematics (`lesson7_dls_ik.py`) | Reinforcement Learning (`lesson10`) |
| :--- | :--- | :--- |
| **How it solves reaching** | Explicit Jacobian math ($J^T (JJ^T + \lambda^2 I)^{-1} e$) | Learned neural network policy via PPO |
| **Training time** | **None** (works immediately) | `100k` steps of trial and error |
| **Accuracy on pure reaching** | Sub-millimeter (`~0.74 mm` headless) | Approximate (`< 50 mm` hit threshold) |
| **Where it shines** | Known geometry, precise pose tracking | Complex contacts, vision-in-the-loop, rewards without closed-form math |

Next, move on to **`04_vision/`** to attach an `eye_in_hand` camera to the UR5e and detect the green target with OpenCV.

# `03_rl` — Reinforcement Learning with PPO

Technical walkthrough of the Reinforcement Learning progression using **Gymnasium**, **Stable-Baselines3 (PPO)**, and **MuJoCo**, moving from standard control benchmarks to a custom **6-DOF UR5e** reaching environment.

```bash
python 03_rl/lesson8_rl.py              # Train & evaluate InvertedPendulum-v5
python 03_rl/lesson9_reacher.py         # Train headless Reacher-v4, evaluate visually
python 03_rl/lesson10_test.py           # Evaluate models/ur5_reach_model.zip visually
python 03_rl/lesson10_eval.py           # Quantitative 100-episode evaluation
python 03_rl/lesson10_train.py          # Retrain UR5e PPO policy headless (300k steps)
python 03_rl/lesson10_record_video.py   # Record 300-frame rollout to media/ur5_victory.mp4
```

---

## Core RL Loop

All scripts in this folder implement the standard Markov Decision Process (MDP) loop:

```text
          obs (state vector)
    ┌───────────────────────────┐
    ▼                           │
┌──────────┐            ┌───────────────┐
│  Policy  │ ─ action ─▶│  Environment  │
│  (PPO)   │            │   (MuJoCo)    │
└──────────┘            └───────────────┘
    ▲                           │
    └── reward, term, trunc ────┘
```

All three saved checkpoints use Stable-Baselines3's **`MlpPolicy`** (an **Actor-Critic** MLP architecture) with **`PPO`** defaults: `learning_rate = 3e-4`, `n_steps = 2048`, `batch_size = 64`, `n_epochs = 10`, `gamma = 0.99`, `gae_lambda = 0.95`, and `clip_range = 0.2`.

---

## Lesson 8: `lesson8_rl.py` — `InvertedPendulum-v5`

<p align="center">
  <img src="../media/lesson8_rl.gif" alt="Trained PPO agent balancing InvertedPendulum-v5 in MuJoCo" width="420" />
  <br />
  <em>Deterministic rollout of the trained PPO policy (<code>models/my_balanced_stick.zip</code>) on <code>InvertedPendulum-v5</code>. Using only the 4-element state vector, the policy applies continuous horizontal forces to keep the pole upright across the entire clip (reward: <strong>120 / 120</strong>, 0 falls).</em>
</p>

| Property | Value |
| :--- | :--- |
| **Environment** | `InvertedPendulum-v5` (MuJoCo cart-pole) |
| **Observation (`obs`)** | 4D continuous: `[x, theta, x_dot, theta_dot]` |
| **Action (`action`)** | 1D continuous horizontal force on the cart (`[-3.0, +3.0]`) |
| **Reward** | `+1` per timestep the pole remains upright (horizon: `1,000` steps) |
| **Training timesteps** | `51,200` (`25 × 2048`, rounded up from requested `50,000`) |
| **Checkpoint** | `models/my_balanced_stick.zip` |

### Key Implementation Details
- **Actor-Critic (`MlpPolicy`):** The Actor outputs an action distribution given `obs`; the Critic estimates state value $V(s)$ as a baseline for advantage estimation.
- **PPO Clipping (`clip_range = 0.2`):** Bounds the policy probability ratio within $[1 - \epsilon, 1 + \epsilon]$ so multi-epoch updates over each `2,048`-step rollout stay stable.
- **Training vs. Evaluation:** Exploration noise is active during `model.learn(...)`; evaluation uses `deterministic=True` to execute the mean learned action.
- **Monitoring:** `ep_rew_mean` progresses from `~10–30` (untrained) toward **`800–1000`** (converged).

---

## Lesson 9: `lesson9_reacher.py` — `Reacher-v4` (Headless Training)

<p align="center">
  <img src="../media/lesson9_reacher.gif" alt="Trained PPO agent reaching random targets on Reacher-v4" width="420" />
  <br />
  <em>Three consecutive deterministic evaluation episodes of <code>models/my_reacher_robot.zip</code> on <code>Reacher-v4</code> (50 steps per episode). The 2-link planar arm drives its fingertip toward each randomly placed red target (mean episode return: <strong>-9.06</strong>).</em>
</p>

| Property | Value |
| :--- | :--- |
| **Environment** | `Reacher-v4` (2-joint planar arm) |
| **Observation (`obs`)** | 11D continuous (joint sin/cos, target position, joint velocities, fingertip-to-target vector) |
| **Action (`action`)** | 2D continuous joint torques (`[-1.0, +1.0]`) |
| **Reward** | Negative Euclidean distance to target minus small control penalty |
| **Training timesteps** | `200,704` (`98 × 2048`, rounded up from requested `200,000`) |
| **Checkpoint** | `models/my_reacher_robot.zip` |

### Key Implementation Details
- **Headless Training Pattern:** Unlike Lesson 8, `lesson9_reacher.py` omits `render_mode="human"` during training for significantly higher simulation throughput, saves the checkpoint, and then reopens a rendered environment for evaluation.
- **Known Version Mismatch (`v4` vs. `v5`):** The script trains on **`Reacher-v4`** (11D observation) and attempts to evaluate on **`Reacher-v5`** (10D observation, removing the redundant zero z-coordinate). Loading the saved `v4` checkpoint into `v5` raises a `ValueError` due to mismatched observation spaces. Unifying both calls to `Reacher-v5` resolves this.
- **Comment Discrepancy:** The inline comment references `20k` steps, whereas `model.learn(total_timesteps=200000)` trains for `200,000` steps.

---

## Lesson 10: Custom 6-DOF UR5e Reaching (`ur5_env.py`)

<p align="center">
  <img src="../media/lesson10_ur5_rl.gif" alt="Trained PPO agent controlling 6-DOF UR5e to hit 4 consecutive green targets" width="420" />
  <br />
  <em>Four consecutive deterministic episodes of the upgraded PPO policy (<code>models/ur5_reach_model.zip</code>) in <code>UR5ReachEnv</code>. The policy reaches all <strong>4 / 4</strong> randomly placed 5 cm green targets directly, achieving <strong>100.0% (100 / 100)</strong> success rate over evaluation.</em>
</p>

### Environment Specification (`ur5_env.py`)
Wraps `assets/universal_robots_ur5e/lesson10_ur5_rl.xml` in a Gymnasium-compliant `gym.Env` (validated with `stable_baselines3.common.env_checker.check_env`). The visual target sphere radius is **`0.05 m`** (`rgba="0 1 0 1"`), matching the exact hit threshold.

| Property | Value | Notes |
| :--- | :--- | :--- |
| **Action space** | `Box(-1.0, 1.0, shape=(6,))` | Incremental joint targets clamped to UR5e actuator limits (`actuator_ctrlrange`) |
| **Observation space** | `Box(-inf, inf, shape=(15,))` | `[qpos (6), qvel (6), dist_vec (3)]`, where `dist_vec = target_pos - hand_pos` |
| **Control frequency** | `50 Hz` | `10` MuJoCo sub-steps per RL step (`10 × 0.002 s = 0.02 s`) |
| **Target sampling box** | `x ∈ [0.3, 0.7]`, `y ∈ [-0.3, 0.3]`, `z ∈ [0.2, 0.6]` | Sampled via `self.np_random` for reproducible seeding |
| **Reset pose** | `[-1.57, -1.57, 1.57, -1.57, -1.57, 0]` | Resets `qpos`, `qvel = 0`, and **`ctrl = reset_pose`** |
| **Reward** | `-distance - 0.01 * ||action||²` (+`10.0` on hit) | Dense distance shaping + smoothness penalty + goal bonus |
| **Episode end** | `distance < 0.05 m` (`terminated`) or `300` steps (`truncated`) | Maximum episode duration: `6.0 s` sim time |
| **Training timesteps** | `300,000` (headless, `EvalCallback` every `20k` steps) | Best checkpoint saved to `models/ur5_reach_model.zip` |

### Why Relative Coordinates (`dist_vec`) Matter
Replacing absolute `target_pos` with the relative vector **`dist_vec = target_pos - hand_pos`** gives the policy direct directional error feedback at every step, rather than forcing the network to implicitly infer forward kinematics from joint angles alone.

### Scripts
- **`lesson10_train.py`:** Headless PPO training (`300,000` steps, `~1,500–2,000 fps` on CPU) with `Monitor` and `EvalCallback` saving the best evaluated checkpoint to `models/ur5_reach_model.zip`.
- **`lesson10_eval.py`:** Runs `100` deterministic evaluation episodes (`seed=0`) and reports success rate, distance distribution, mean return, and steps to hit.
- **`lesson10_test.py`:** Loads `models/ur5_reach_model.zip` and runs an infinite deterministic evaluation loop in the interactive viewer.
- **`lesson10_record_video.py`:** Uses `env.render()` (`render_mode="rgb_array"`) to record `300` frames to [`media/ur5_victory.mp4`](../media/ur5_victory.mp4).

### Before vs. After Optimization

| Metric | Initial (`100k`, rendered) | Upgraded (`300k`, headless + fixes) |
| :--- | :---: | :---: |
| **Target sphere radius** | `0.15 m` (mismatched `0.05 m` threshold) | **`0.05 m`** (matches threshold) |
| **`ctrl` reset & `self.np_random`** | Missing | **Fixed (`check_env` passed)** |
| **Success rate (`< 50 mm`)** | `1 / 20` (`5.0%`) | **`100 / 100` (`100.0%`)** |
| **Mean min distance** | `187.4 mm` | **`41.65 mm`** |
| **Median min distance** | `153.1 mm` | **`42.26 mm`** |
| **Max min distance (100 eps)** | — | **`49.86 mm`** |
| **Mean episode return** | — | **`-7.52`** |
| **Mean steps to hit** | `137.0` (`2.74 s`) | **`30.7` (`0.61 s` sim time)** |

---

## Comparison: RL (`03_rl/`) vs. Classical IK (`02_control_ik/`)

| Aspect | DLS IK (`lesson7_dls_ik.py`) | PPO RL (`lesson10`) |
| :--- | :--- | :--- |
| **Control mechanism** | Explicit Jacobian math ($J^T (JJ^T + \lambda^2 I)^{-1} e$) | Learned neural network policy |
| **Training required** | None | `300k` headless steps (`~3 min` on CPU) |
| **Reaching accuracy** | `0.74 mm` mean (headless sweep) | `41.65 mm` mean min distance (`100%` hit rate `< 50 mm`) |
| **Primary advantage** | Sub-millimeter, immediate pose tracking | Generalizes to contacts, vision inputs, and non-analytical rewards |

Next, proceed to **`04_vision/`** to attach an `eye_in_hand` camera to the UR5e and detect the green target using OpenCV.

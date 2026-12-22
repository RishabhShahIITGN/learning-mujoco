# `03_rl` — Lesson 8: Reinforcement Learning with PPO (`InvertedPendulum-v5`)

<p align="center">
  <img src="../media/lesson8_rl.gif" alt="Trained PPO agent balancing InvertedPendulum-v5 in MuJoCo" width="420" />
  <br />
  <em>Deterministic rollout of the trained PPO policy (<code>models/my_balanced_stick.zip</code>) on <code>InvertedPendulum-v5</code>. Using only the 4-element state vector, the policy applies continuous horizontal forces to keep the pole upright across the entire clip (reward: <strong>120 / 120</strong>, 0 falls).</em>
</p>

Technical walkthrough of [`lesson8_rl.py`](lesson8_rl.py), which trains a continuous-control **Proximal Policy Optimization (PPO)** agent to balance an inverted pendulum in MuJoCo using **Gymnasium** and **Stable-Baselines3**.

```bash
python 03_rl/lesson8_rl.py
```

---

## 1. Overview of Reinforcement Learning

Reinforcement Learning (RL) frames control as a sequential decision-making loop. Rather than hand-coding a controller (e.g., PID or Jacobian IK), an agent interacts with an environment, observes states, takes actions, and optimizes a parameterized policy to maximize cumulative reward.

| Component | Definition | Role in `lesson8_rl.py` |
| :--- | :--- | :--- |
| **Environment** | Simulated dynamics and reward interface | `InvertedPendulum-v5` (MuJoCo physics via Gymnasium) |
| **Agent** | Decision-making algorithm | `PPO` (Stable-Baselines3) |
| **Policy** | Mapping from observations to actions | `MlpPolicy` (Actor-Critic neural network) |
| **Observation (`obs`)** | State vector provided to the agent | 4D continuous state (cart/pole position and velocity) |
| **Action (`action`)** | Control command applied to the system | 1D continuous horizontal force on the cart (`[-3, 3]`) |
| **Reward (`reward`)** | Scalar feedback signal per step | `+1` for each timestep the pole remains upright |
| **Episode** | Single rollout until reset | Ends on pole failure (`terminated`) or 1,000 steps (`truncated`) |

---

## 2. Environment Interaction Loop

At every step during training and evaluation, the agent executes the standard Markov Decision Process (MDP) loop:

```text
          obs = [x, theta, x_dot, theta_dot]
    ┌───────────────────────────────────────────┐
    ▼                                           │
┌──────────┐                          ┌───────────────────┐
│  Policy  │ ── action = [force] ──▶  │ InvertedPendulum  │
│  (PPO)   │                          │  (MuJoCo / Gym)   │
└──────────┘                          └───────────────────┘
    ▲                                           │
    └──── reward (+1), terminated, truncated ───┘
```

### State Space (`obs`, 4 dimensions)
1. **Cart position** `x` (m) — horizontal displacement along the track.
2. **Pole angle** `θ` (rad) — angular deviation from vertical (`0` = upright).
3. **Cart velocity** `ẋ` (m/s) — horizontal linear velocity.
4. **Pole angular velocity** `θ̇` (rad/s) — rate of angular tilt.

### Action Space (`action`, 1 dimension)
- Continuous force applied to the cart in **`[-3.0, +3.0]`** (positive pushes right, negative pushes left).

---

## 3. Policy Architecture and Algorithm

```python
model = PPO("MlpPolicy", env, verbose=1)
```

### Actor-Critic Policy (`MlpPolicy`)
`MlpPolicy` instantiates two multi-layer perceptron (MLP) networks under an **Actor-Critic** architecture:
- **Actor (Policy Network):** Maps the observation vector `obs` to a probability distribution over actions (mean and standard deviation).
- **Critic (Value Network):** Estimates the expected discounted return $V(s)$ from the current state, providing a baseline to evaluate whether an action performed better or worse than expected.

### Proximal Policy Optimization (PPO)
PPO is an on-policy policy-gradient method designed for stable continuous control. Standard policy-gradient updates can degrade performance if a single batch shifts the policy too far. PPO constrains each update by **clipping** the probability ratio between the updated and previous policy within $[1 - \epsilon, 1 + \epsilon]$ (`clip_range = 0.2`), enabling multiple optimization passes over each rollout safely.

### Saved Model Configuration (`models/my_balanced_stick.zip`)
The trained checkpoint committed in this repository uses the following configuration:

| Parameter | Value | Description |
| :--- | :---: | :--- |
| **`learning_rate`** | `3e-4` | Adam optimizer step size |
| **`n_steps`** | `2048` | Environment transitions collected per rollout |
| **`batch_size`** | `64` | Mini-batch size per gradient update |
| **`n_epochs`** | `10` | Optimization passes per rollout buffer |
| **`gamma`** | `0.99` | Discount factor for future rewards |
| **`gae_lambda`** | `0.95` | Generalized Advantage Estimation (GAE) smoothing factor |
| **`clip_range`** | `0.2` | PPO surrogate objective clipping threshold ($\epsilon$) |
| **`num_timesteps`** | `51,200` | Total training steps (`25 × 2048`, rounded up from `50,000`) |

---

## 4. Code Walkthrough

1. **Environment Initialization**
   ```python
   env = gym.make("InvertedPendulum-v5", render_mode="human")
   ```
   Instantiates the MuJoCo cart-pole task with interactive rendering enabled. Removing `render_mode="human"` enables headless training for significantly higher throughput.

2. **Agent Initialization**
   ```python
   model = PPO("MlpPolicy", env, verbose=1)
   ```
   Constructs the Actor and Critic networks with random weights and enables periodic console logging (`verbose=1`).

3. **Training**
   ```python
   model.learn(total_timesteps=50000)
   ```
   Alternates between collecting `n_steps = 2048` transitions using the stochastic policy (for exploration) and updating both networks over `10` epochs. Because PPO completes full rollouts, training finishes at `51,200` timesteps.

4. **Checkpointing**
   ```python
   model.save(str(MODELS_DIR / "my_balanced_stick"))
   ```
   Serializes network weights, optimizer state, and hyperparameters to `models/my_balanced_stick.zip`.

5. **Deterministic Evaluation**
   ```python
   obs, info = env.reset()
   while True:
       action, _states = model.predict(obs, deterministic=True)
       obs, rewards, dones, truncated, info = env.step(action)
       if dones or truncated:
           obs, info = env.reset()
   ```
   During evaluation, `deterministic=True` disables exploration noise and selects the mean action of the learned policy. On termination (pole fall) or truncation (`1,000` steps elapsed), the environment resets to begin the next episode.

---

## 5. Monitoring Training Progress

When `verbose=1` is set, Stable-Baselines3 logs rollout metrics after each update. The primary indicator of task performance is **`ep_rew_mean`** (mean undiscounted episode return):

| `ep_rew_mean` | Interpretation |
| :--- | :--- |
| **`10 – 30`** | Untrained policy; pole falls shortly after reset |
| **`100 – 400`** | Partial stabilization; policy recovers briefly before failing |
| **`800 – 1000`** | Converged policy; pole balanced across nearly the full episode horizon (`1,000` steps) |

---

## 6. Suggested Experiments

- **Headless training:** Train with `render_mode=None`, save the checkpoint, and re-instantiate with `render_mode="human"` for evaluation (demonstrated in `lesson9_reacher.py`).
- **Stochastic vs. deterministic evaluation:** Set `deterministic=False` during testing to observe the effect of action sampling variance on stability.
- **Sample efficiency:** Compare `total_timesteps=2000` against `50000` to observe convergence progression.
- **Hyperparameter sensitivity:** Evaluate higher learning rates (e.g., `1e-2`) or tighter/looser `clip_range` values to observe policy stability trade-offs.

---

Subsequent sections covering `lesson9_reacher.py` and the custom 6-DOF UR5e environment (`ur5_env.py`) will be documented separately.

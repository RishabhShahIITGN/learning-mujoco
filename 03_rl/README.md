# `03_rl` — Lesson 8: Reinforcement Learning Explained from Scratch

This guide explains **[lesson8_rl.py](lesson8_rl.py)** step by step — designed so that even if you have **little or no background in Reinforcement Learning (RL)**, you can understand exactly what happens when the code runs.

```bash
python 03_rl/lesson8_rl.py
```

---

## 1. What Is Reinforcement Learning (in Plain English)?

Imagine teaching someone to **balance a broomstick upright on their hand** without ever telling them physics equations.

- You don't give them a manual saying *"if the stick tilts 5° right, push 2.3 N right."*
- Instead, you let them **try**:
  - Every split second they stay upright, they get **`+1` point**.
  - The moment the stick falls over, the round ends (`reset`).
- At first, they wiggle randomly and drop the stick immediately.
- Over thousands of attempts, their brain notices patterns (*"oh, when it leans left, moving left catches it!"*) and gets better until it can balance the stick indefinitely.

**That is Reinforcement Learning.**

| RL Term | Broomstick Analogy | In `lesson8_rl.py` |
| :--- | :--- | :--- |
| **Environment** | The stick, cart, gravity, and physics | `InvertedPendulum-v5` (MuJoCo sim inside Gymnasium) |
| **Agent** | The person balancing the stick | The `PPO` model |
| **Policy ("Brain")** | The person's reflexes/strategy | `MlpPolicy` (a small neural network) |
| **Observation (`obs`)** | What your eyes see right now | 4 numbers describing the cart & pole |
| **Action (`action`)** | How hard you push the cart | 1 number: horizontal force on the cart (`-3` to `+3`) |
| **Reward (`reward`)** | Points scored | `+1` for every step the pole stays upright |
| **Episode** | One try, from start until it falls | Ends when pole falls (`terminated`) or hits 1000 steps (`truncated`) |

---

## 2. The RL Loop (What Happens Every Step)

Every single moment inside `model.learn(...)` and the final `while True:` loop follows the same 4-step cycle:

```text
          1. obs (4 numbers: cart pos, pole angle, cart vel, pole vel)
    ┌──────────────────────────────────────────────────────────┐
    ▼                                                          │
┌──────────┐                                          ┌─────────────────┐
│  Agent   │                                          │   Environment   │
│  (PPO)   │ ── 2. action (1 number: push force) ──▶  │ InvertedPendulum│
└──────────┘                                          └─────────────────┘
    ▲                                                          │
    └──── 3. reward (+1) & done (fell over? yes/no) ───────────┘
                        4. update brain
```

### What Are the 4 Observation Numbers (`obs`)?
In `InvertedPendulum-v5`, the agent does **not** look at pixels — it receives 4 clean numbers directly from MuJoCo:

1. **Cart position** (`x` in meters) — where the cart is on the track.
2. **Pole angle** (`θ` in radians) — `0` means straight up; positive/negative means tilting left/right.
3. **Cart velocity** (`ẋ` in m/s) — how fast the cart is moving.
4. **Pole angular velocity** (`θ̇` in rad/s) — how fast the pole is tipping over.

### What Is the 1 Action Number (`action`)?
- A single continuous force applied to the cart, roughly in **`[-3, +3]`**:
  - **Positive** pushes the cart right.
  - **Negative** pushes the cart left.
  - **Zero** applies no push.

---

## 3. What Are `MlpPolicy` and `PPO`?

In `lesson8_rl.py`:

```python
model = PPO("MlpPolicy", env, verbose=1)
```

### What is `MlpPolicy`?
**MLP** stands for *Multi-Layer Perceptron* — the simplest kind of neural network. It just multiplies the 4 input numbers (`obs`) through hidden layers of weights and outputs the push force (`action`).

Inside Stable-Baselines3, `MlpPolicy` actually builds **two** small neural networks (an **Actor-Critic** architecture):
1. **Actor (Policy network):** Takes `obs` → decides what `action` to take.
2. **Critic (Value network):** Takes `obs` → predicts how much total future reward this state will earn (*"is this situation looking good or about to fall?"*).

### What is `PPO` (Proximal Policy Optimization)?
Think of updating the neural network like tuning a recipe:
- If you change the weights **too drastically** after one lucky/unlucky batch of tries, you can wreck everything the agent already learned.
- **PPO** prevents that by **clipping** each update (`clip_range = 0.2`) so the new strategy never jumps too far from the old strategy in a single update.
- That makes PPO **stable, reliable, and forgiving** — which is why it's the most popular starter RL algorithm for robotics.

### Actual Settings Saved in `models/my_balanced_stick.zip`
These are the exact PPO settings from the trained model in this repo:

| Parameter | Value | Plain-English Meaning |
| :--- | :---: | :--- |
| **`learning_rate`** | `0.0003` | How big each neural network weight tweak is. |
| **`n_steps`** | `2048` | Steps collected before each brain update (one "rollout"). |
| **`batch_size`** | `64` | Mini-batch size used during gradient updates. |
| **`n_epochs`** | `10` | How many times PPO reuses each `2048`-step rollout to learn. |
| **`gamma`** | `0.99` | How much future rewards matter compared to immediate rewards. |
| **`gae_lambda`** | `0.95` | Smoothing factor for estimating whether an action was better than expected. |
| **`clip_range`** | `0.2` | Safety cap preventing overly aggressive policy updates. |
| **`num_timesteps`** | `51,200` | Actual steps trained (`25 × 2048 = 51,200`, the first rollout multiple ≥ `50,000`). |

---

## 4. Line-by-Line Walkthrough of `lesson8_rl.py`

### Step 1 — Create the environment
```python
env = gym.make("InvertedPendulum-v5", render_mode="human")
```
- Creates the cart-pole MuJoCo simulation wrapped in Gymnasium's standard API.
- `render_mode="human"` opens a live viewer window so you can watch it fail at first and gradually improve. *(Tip: removing `render_mode="human"` makes training much faster!)*

### Step 2 — Create the PPO agent
```python
model = PPO("MlpPolicy", env, verbose=1)
```
- Initializes the Actor and Critic neural networks with **random weights** (it knows nothing yet).
- `verbose=1` prints training progress tables in the terminal (like `ep_rew_mean`, the average score per episode).

### Step 3 — Train the agent
```python
model.learn(total_timesteps=50000)
```
- Repeats this cycle until at least `50,000` steps are collected (`51,200` actual):
  1. Collect `2,048` steps of experience using the current policy (with **random exploration noise** so it tries new moves).
  2. Ask the Critic: *"Which actions led to staying upright longer than expected?"*
  3. Update the Actor and Critic networks for `10` epochs (`batch_size=64`) using PPO's clipped objective.
- As training progresses, `ep_rew_mean` climbs from ~`5–20` (falls immediately) toward **`1000`** (stays upright for the full episode limit!).

### Step 4 — Save the trained brain
```python
model.save(str(MODELS_DIR / "my_balanced_stick"))
```
- Saves the trained neural network weights, optimizer state, and settings into `models/my_balanced_stick.zip` so you don't have to retrain from scratch next time.

### Step 5 — Test the trained agent
```python
obs, info = env.reset()
while True:
    action, _states = model.predict(obs, deterministic=True)
    obs, rewards, dones, truncated, info = env.step(action)
    if dones or truncated:
        obs, info = env.reset()
```
- Notice **`deterministic=True`**!
  - During **training**, the agent adds randomness to *explore* and discover better strategies.
  - During **testing**, we turn off randomness so it always picks its **single best learned action**.
- When `dones` (pole fell over) or `truncated` (reached `1000` steps without falling!) is `True`, `env.reset()` puts the cart and pole back at the start for another round.

---

## 5. How to Tell If Training Worked

When running `lesson8_rl.py`, watch **`ep_rew_mean`** in the terminal log:
- **`~10–30`**: Still guessing randomly, falling almost immediately.
- **`~100–400`**: Learning to catch the pole briefly, then losing balance.
- **`~800–1000`**: Balanced! It keeps the pole upright for nearly the entire episode.

---

## 6. Try It Yourself (Great Learning Experiments)

1. **Train faster without rendering:** Change `render_mode="human"` to `render_mode=None` during training, then reopen with `render_mode="human"` for the test loop (that's the exact trick used in `lesson9_reacher.py`).
2. **See the difference between random and deterministic:** Change `deterministic=True` to `deterministic=False` in the test loop and watch the stick wobble slightly.
3. **Break it on purpose:** Reduce `total_timesteps=50000` to `2000` and compare how poorly it balances.
4. **Watch the math fail gracefully:** Look at `clip_range` or `learning_rate` in PPO (`learning_rate=0.01` often makes training unstable!).

---

## Simulation Preview

*(Placeholder — `gymnasium` and `stable-baselines3` are not yet installed in the local Python environment to render `models/my_balanced_stick.zip` into `media/lesson8_rl.gif`.)*

Once you're ready, we'll expand this README to cover `lesson9_reacher.py` and the custom 6-DOF UR5e environment in `ur5_env.py`.

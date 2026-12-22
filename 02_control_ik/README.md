# `02_control_ik` — UR5e Control & Inverse Kinematics

This folder transitions from toy inline XMLs to a real **6-DOF industrial manipulator** (Universal Robots UR5e from MuJoCo Menagerie) and builds up to **real-time Inverse Kinematics (IK)** — first using MuJoCo's built-in constraint solver, and then from scratch with the **Jacobian pseudo-inverse**.

Run any lesson from the repository root:

```bash
python 02_control_ik/lesson6_ur5.py
python 02_control_ik/lesson7_ik.py
python 02_control_ik/lesson7_math_ik.py
```

---

## Core Mental Model

| Concept | What it is |
| :--- | :--- |
| **`<include file="ur5e.xml"/>`** | Splits scene setup (floor, lights, targets) from the robot definition (`assets/universal_robots_ur5e/ur5e.xml`), keeping models modular. |
| **Position vs. Motor Actuators** | Unlike the raw torque `<motor>` in `01_basics/`, the UR5e Menagerie model uses **position actuators**, so `data.ctrl[i]` sets a **target joint angle (radians)** rather than raw torque. |
| **`mocap="true"` body** | A kinematic "ghost" body whose pose is set directly via `data.mocap_pos[mocapid]`. Physics forces cannot push it around. |
| **Site (`<site>`)** | A massless reference frame attached to a body (e.g., `attachment_site` at the UR5e wrist flange). Used for sensors, Jacobians, and constraints. |
| **Forward vs. Inverse Kinematics** | **FK:** joint angles `q` → end-effector pose `x`. **IK:** desired pose `x*` → required joint angles `q*`. |

---

## Lesson 6: `lesson6_ur5.py` — Loading the UR5e & Commanding Joints

### What Happens
Loads `assets/universal_robots_ur5e/scene.xml`, prints the name and index of each actuator, and waves the robot's base (`ctrl[0]`) and wrist (`ctrl[4]`) with sine/cosine signals.

### Key Concepts in the Code
- **Path resolution**: Uses `REPO_ROOT = Path(__file__).resolve().parent.parent` so the script finds `assets/universal_robots_ur5e/scene.xml` regardless of your working directory.
- **Inspecting actuators programmatically**:
  ```python
  for i in range(model.nu):
      name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
      print(f"Index {i}: {name}")
  ```
  - `model.nu` is the number of actuators (`6` for UR5e).
  - Note: The script prints `"Joint names:"`, though it technically queries `mjOBJ_ACTUATOR`. On UR5e, each of the 6 joints has a matching actuator in the same order, so indices `0–5` align.
- **Actuator indices**: `ctrl[0]` rotates the base (`shoulder_pan`) by `±0.5 rad`, and `ctrl[4]` tilts `wrist_2` by `±1.0 rad`.

### Try It Yourself
1. Print `model.njnt` and query `mjOBJ_JOINT` names alongside `mjOBJ_ACTUATOR` names to verify the 1-to-1 mapping.
2. Print `model.jnt_range` and `model.actuator_ctrlrange` to inspect the UR5e's joint limits.
3. Try waving `ctrl[1]` (shoulder lift) and `ctrl[2]` (elbow) — watch out for the floor plane!

---

## Lesson 7A: `lesson7_ik.py` — Shortcut IK with a `<weld>` Constraint

### What Happens
Loads `assets/universal_robots_ur5e/lesson7_ik.xml`, resets the arm to keyframe `0` (a safe bent "home" pose), and sweeps a translucent red mocap sphere back and forth along the Y-axis (`y = 0.5 * cos(t)`) at `x = 0.5, z = 0.1`. The robot's end-effector automatically follows it.

### Key MJCF & Code Concepts
- **`mujoco.mj_resetDataKeyframe(model, data, 0)`**: Initializes `qpos` and `ctrl` to a pre-defined keyframe in `ur5e.xml` instead of the awkward all-zeros pose.
- **Ghost target body** (in `lesson7_ik.xml`):
  ```xml
  <body name="target" pos="0.5 0 0.1" mocap="true">
    <geom type="sphere" size="0.05" rgba="1 0 0 0.5" contype="0" conaffinity="0"/>
    <site name="target_site" pos="0 0 0"/>
  </body>
  ```
  `contype="0" conaffinity="0"` disables collisions so the ball never physically bumps the arm.
- **Equality `<weld>` constraint**:
  ```xml
  <equality>
    <weld site1="target_site" site2="attachment_site"/>
  </equality>
  ```
  This tells MuJoCo's physics solver to **pull the two sites together in both position and orientation**. Moving `data.mocap_pos[target_id]` drags the robot arm automatically — no IK math required.
- **Why it's a "shortcut"**: Real robots do not have an invisible spring welded to space! It's great for rapid prototyping, visualizing workspaces, or generating reference motions, but you shouldn't rely on it for real control algorithms.

### Try It Yourself
1. Change `sweep_y` to trace a circle in the YZ plane: `y = 0.3 * math.cos(time_now)`, `z = 0.4 + 0.2 * math.sin(time_now)`.
2. Check how far the end-effector lags behind the target by printing `np.linalg.norm(data.site("target_site").xpos - data.site("attachment_site").xpos)`.
3. Comment out the `<weld>` tag in `lesson7_ik.xml` temporarily to see the red ball move without the robot following.

---

## Lesson 7B: `lesson7_math_ik.py` — Real-Time Jacobian Pseudo-Inverse IK

### What Happens
Uses the **exact same** `lesson7_ik.xml`, disables the `<weld>` constraint at runtime, and manually computes the joint angle updates every step using the **geometric Jacobian** and its **Moore-Penrose pseudo-inverse** to track the moving red target.

### The Math Behind It
For small joint changes $\Delta q$, the change in end-effector position $\Delta x \in \mathbb{R}^3$ is linearly approximated by the **position Jacobian** $J_p(q) \in \mathbb{R}^{3 \times n}$:

$$\Delta x \approx J_p(q)\,\Delta q$$

Because the UR5e has 6 joints ($n = 6$) controlling only 3 position coordinates ($x, y, z$), the system is **redundant** ($J_p$ is a wide `3 × 6` matrix and has no ordinary inverse). We solve for the minimum-norm joint step using the **Moore-Penrose pseudo-inverse** $J_p^+$:

$$\Delta q = J_p^+\,e, \qquad e = x_{\text{target}} - x_{\text{current}}$$

Then apply a damped step:

$$q \leftarrow q + \alpha\,\Delta q$$

where `step_size` $\alpha = 0.5$ prevents overshooting or violent jumps.

### Key Code Walkthrough
1. **Disable the weld before resetting**:
   ```python
   model.eq_active0[0] = 0
   mujoco.mj_resetDataKeyframe(model, data, 0)
   ```
   Order matters: `mj_resetDataKeyframe` copies `model.eq_active0` into `data.eq_active`. Setting `eq_active0[0] = 0` beforehand guarantees the weld stays off.
2. **Compute the Jacobian**:
   ```python
   mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
   ```
   Fills `jacp` (`3 × 6` translational Jacobian) and `jacr` (`3 × 6` rotational Jacobian) at `attachment_site`.
3. **Solve & apply**:
   ```python
   error = target_pos - current_pos
   dq = np.linalg.pinv(jacp) @ error
   data.qpos += dq * step_size
   data.ctrl[:] = data.qpos
   ```
   Mirroring `data.ctrl[:] = data.qpos` keeps the position actuators aligned with the newly computed angles so they don't pull the arm back during `mj_step`.

### Limitations Worth Knowing (Great Upgrade Ideas!)
1. **No singularity damping**: Near full extension or aligned wrist axes, `np.linalg.pinv(jacp)` can blow up and produce huge joint spikes. The standard fix is **Damped Least Squares (Levenberg-Marquardt)**:
   $$\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$$
2. **Position-only tracking**: `jacr` is allocated (`np.zeros((3, model.nv))`) but never used, so end-effector orientation drifts freely.
3. **Direct `qpos` mutation**: Adding `dq * step_size` directly to `data.qpos` bypasses realistic velocity/torque dynamics. A physics-respecting controller sends `q_target` only to `data.ctrl[:]` (or uses joint velocity/torque control).
4. **No joint-limit clamping**: `data.qpos` is not clipped against `model.jnt_range`.
5. **Wall-clock pacing**: Like earlier lessons, `time_now` uses `time.time()` instead of `data.time`.

### Try It Yourself
1. Replace `np.linalg.pinv(jacp) @ error` with **Damped Least Squares** (`lam = 0.05`) and test targets near the edge of the UR5e workspace.
2. Print `np.linalg.norm(error)` instead of the full vector to measure tracking accuracy in millimeters.
3. Remove `data.qpos += dq * step_size` and instead set `data.ctrl[:] = data.qpos + dq * step_size` to see how actuator dynamics change the motion.

---

## Error Analysis: Weld IK vs. Jacobian Math IK

Both scripts now print position error in millimeters (`err=... mm | vec=[x, y, z]`) every 50 steps so you can observe tracking behavior live.

To compare them fairly without CPU/sleep jitter, both models were run headlessly over the **exact same trajectory** (`target_pos = [0.5, 0.5 cos(t), 0.1]`, `dt = 0.002 s`, `3500` steps = `7.0 s` sim time, steady state measured after the first `0.5 s` settling transient):

| Metric (`t ∈ [0.5, 7.0] s`) | `lesson7_ik.py` (`<weld>`) | `lesson7_math_ik.py` (Jacobian `pinv`) |
| :--- | :---: | :---: |
| **Initial error (step 0)** | `845.58 mm` | `845.58 mm` |
| **Steady-state min** | `2.44 mm` | `0.35 mm` |
| **Steady-state mean** | **`19.81 mm`** | **`0.72 mm`** |
| **Steady-state median** | `17.52 mm` | `0.74 mm` |
| **Steady-state max** | `37.46 mm` | `1.04 mm` |
| **Turnaround (`\|Y\| > 0.45 m`, slowest)** | `15.77 mm` | `0.42 mm` |
| **Midpoint (`\|Y\| < 0.05 m`, fastest)** | `23.12 mm` (`\|e_y\| = 22.64 mm`) | `1.02 mm` (`\|e_y\| = 1.00 mm`) |
| **Orientation error (mean / max)** | **`9.37° / 17.42°`** | **`119.59° / 133.12°`** |

> **Why live error looks ~10× larger in `lesson7_math_ik.py`:** In the interactive viewer script, `time_now` uses wall-clock `time.time()` with `time.sleep(0.005)`. Each step advances the red ball by ~`5–10 ms` of wall time instead of `0.002 s` of sim time, so peak live midpoint error grows from `~1.0 mm` (headless at `dt = 0.002 s`) to **`~10.0–10.65 mm`** (live viewer). Using `data.time` removes this speed dependence.

### Key Conclusions & Why Each Method Matters

1. **Why Weld IK has larger position error (`19.81 mm` mean):**
   In MuJoCo, `<equality><weld>` is a **soft physical constraint**, not a hard teleport. Because the arm's position actuators still pull toward the initial `home` keyframe while inertia resists rapid motion, the weld acts like a stiff invisible spring that stretches `15–37 mm` during the sweep.
2. **Why Math IK has ~27× tighter position error (`0.72 mm` mean):**
   `lesson7_math_ik.py` computes the geometric Jacobian (`jacp`) every step, solves `dq = pinv(jacp) @ error`, updates `data.qpos` directly, and mirrors `data.ctrl[:] = data.qpos`. That eliminates actuator fight and inertia lag.
3. **Why velocity lag still appears at the midpoint (`Y = 0`):**
   Both models have peak error in the **Y-component** at `Y = 0`, where `cos(t)` moves fastest (`|v_y| = 0.5 m/s`). At the turnarounds (`Y = ±0.5`), target velocity drops to zero and Math IK converges to `0.35–0.42 mm`. Adding a **feedforward velocity term** (`v_target`) removes most of this dynamic lag.
4. **The hidden trade-off — Orientation control (6-DOF vs. 3-DOF):**
   - **Weld IK** constrains **both position and orientation** (`9.37°` mean drift).
   - **Math IK** only tracks position using `jacp` (`3 × 6`) and ignores `jacr`, so wrist orientation drifts **`119.59°` mean / `133.12°` max**. For real tasks (grasping, welding, camera aiming), you need the full `6 × 6` Jacobian `[jacp; jacr]`.
5. **When to use which:**
   - Use **`lesson7_ik.py` (`<weld>`)** for rapid prototyping, workspace checks, and visual demos where you want 6-DOF pose following with zero math.
   - Use **`lesson7_math_ik.py` (Jacobian IK)** as the foundation for **real robotics control** — and upgrade it with Damped Least Squares (DLS), orientation (`jacr`), joint limits, and actuator-only commands to make it hardware-ready.

---

## Summary Comparison: Weld IK vs. Jacobian IK

| Aspect | `lesson7_ik.py` (`<weld>`) | `lesson7_math_ik.py` (Jacobian `pinv`) |
| :--- | :--- | :--- |
| **How it solves IK** | MuJoCo equality constraint solver | Explicit matrix math (`J^+ @ error`) |
| **Position accuracy (mean)** | `19.81 mm` (spring-like lag) | **`0.72 mm`** (tight tracking) |
| **Tracks orientation?** | Yes (`9.37°` mean error) | No (`119.59°` drift — `jacp` only) |
| **Transfers to real robot?** | No (sim-only shortcut) | Yes (core building block of real controllers) |
| **Main risk** | Masks real control dynamics | Singularities / joint spikes without damping |

Next, move on to **`03_rl/`** to see how a **Reinforcement Learning (PPO)** agent learns to reach random 3D targets without computing a Jacobian at all.

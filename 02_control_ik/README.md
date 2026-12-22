# `02_control_ik` — UR5e Control & Inverse Kinematics

This folder moves from toy scenes (`01_basics/`) to a **6-DOF Universal Robots UR5e** manipulator and progresses through three ways to make it follow a moving 3D target:

```text
lesson6_ur5.py       →  Load the UR5e & command joints directly
lesson7_ik.py        →  Weld constraint IK (MuJoCo physics shortcut)
lesson7_math_ik.py   →  Jacobian pseudo-inverse IK (pinv)
lesson7_dls_ik.py    →  Damped Least Squares (DLS) IK (singularity-safe)
```

Run any script from the repository root:

```bash
python 02_control_ik/lesson6_ur5.py
python 02_control_ik/lesson7_ik.py
python 02_control_ik/lesson7_math_ik.py
python 02_control_ik/lesson7_dls_ik.py
```

---

## Key Terms (Quick Reference)

| Term | Meaning |
| :--- | :--- |
| **`<include file="ur5e.xml"/>`** | Loads the robot definition cleanly inside a scene XML (`scene.xml` or `lesson7_ik.xml`). |
| **Position actuator** | Unlike torque `<motor>` in `01_basics/`, UR5e's `data.ctrl[i]` sets a **target joint angle (radians)**. |
| **`mocap="true"` body** | A collision-free "ghost" target whose `(x, y, z)` pose is set directly from Python. |
| **`<site>` (`attachment_site`)** | Massless frame at the UR5e wrist tip (`0.1 m` past the flange) — shown as the small **white ball**. |
| **FK vs. IK** | **FK:** joint angles `q` → tip pose `x`. **IK:** desired tip pose `x*` → required joint angles `q*`. |

---

## Lesson 6: `lesson6_ur5.py` — Loading the UR5e

<p align="center">
  <img src="../media/lesson6_ur5.gif" alt="UR5e waving base and wrist joints in MuJoCo" width="480" />
</p>

Loads `assets/universal_robots_ur5e/scene.xml`, prints each actuator's index and name (`model.nu = 6`), and waves `shoulder_pan` (`ctrl[0]`) and `wrist_2` (`ctrl[4]`) with sine/cosine signals.

```python
data.ctrl[0] = 0.5 * math.sin(now)  # Base rotation (rad)
data.ctrl[4] = 1.0 * math.cos(now)  # Wrist 2 tilt (rad)
```

---

## Lesson 7A: `lesson7_ik.py` — Weld Constraint IK

<p align="center">
  <img src="../media/lesson7_ik.gif" alt="UR5e following moving red target via weld constraint" width="480" />
</p>

Moves a red ghost ball along `y = 0.5 * cos(t)` at `x = 0.5, z = 0.1`. In `lesson7_ik.xml`, an equality `<weld>` links `target_site` (red ball) to `attachment_site` (white ball), so **MuJoCo's physics solver drags the arm automatically** — no IK math required.

```xml
<equality>
  <weld site1="target_site" site2="attachment_site"/>
</equality>
```

- **Pros:** Zero math; locks **both position and orientation** (6-DOF).
- **Cons:** Sim-only shortcut; acts like a stiff virtual spring fighting inertia and actuators.

---

## Lesson 7B: `lesson7_math_ik.py` — Jacobian Pseudo-Inverse IK (`pinv`)

<p align="center">
  <img src="../media/lesson7_math_ik.gif" alt="UR5e tracking target with Jacobian pseudo-inverse IK" width="480" />
</p>

Disables the weld (`model.eq_active0[0] = 0` **before** `mj_resetDataKeyframe`) and computes joint updates from the **3 × 6 position Jacobian** (`jacp`):

$$\Delta q = J_p^+\,e, \qquad e = x_{\text{target}} - x_{\text{current}}, \qquad q \leftarrow q + \alpha\,\Delta q$$

```python
error = target_pos - data.site_xpos[site_id]
mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
dq = np.linalg.pinv(jacp) @ error
data.qpos += dq * 0.5
data.ctrl[:] = data.qpos
```

- **Pros:** Very tight position tracking (`~0.72 mm` mean headless); real IK math.
- **Cons:** Ignores orientation (`jacr`), and `pinv` can **explode near singularities or unreachable targets**.

---

## Lesson 7C: `lesson7_dls_ik.py` — Damped Least Squares IK (DLS)

<p align="center">
  <img src="../media/lesson7_dls_ik.gif" alt="UR5e tracking target with Damped Least Squares IK" width="480" />
</p>

Replaces `pinv` with **Levenberg-Marquardt damping** (`λ = 0.05`) so the solver stays smooth even when the target is near a singularity or out of reach:

$$\Delta q = J_p^T \left(J_p J_p^T + \lambda^2 I\right)^{-1} e$$

```python
JJt = jacp @ jacp.T + (damping ** 2) * eye3
dq = jacp.T @ np.linalg.solve(JJt, error)  # Faster & cleaner than inv()
```

- **Small `λ` (→ 0):** behaves like exact `pinv`.
- **Larger `λ`:** smoother and safer near singularities, with slightly more lag.

---

## Error Analysis (Headless Benchmark)

### 1. Normal Sweep (`target = [0.5, 0.5 cos(t), 0.1]`, `t ∈ [0.5, 7.0] s`, `dt = 0.002 s`)

| Metric | `lesson7_ik.py` (`<weld>`) | `lesson7_math_ik.py` (`pinv`) | `lesson7_dls_ik.py` (DLS, `λ=0.05`) |
| :--- | :---: | :---: | :---: |
| **Initial error (step 0)** | `845.58 mm` | `845.58 mm` | `845.58 mm` |
| **Mean error** | `19.81 mm` | **`0.72 mm`** | **`0.74 mm`** |
| **Max error** | `37.46 mm` | `1.04 mm` | `1.06 mm` |
| **Turnaround (`\|Y\| > 0.45 m`)** | `15.77 mm` | `0.42 mm` | `0.43 mm` |
| **Midpoint (`\|Y\| < 0.05 m`)** | `23.12 mm` | `1.02 mm` | `1.03 mm` |
| **Orientation error (mean / max)** | **`9.37° / 17.42°`** | `119.59° / 133.12°` | `120.29° / 133.93°` |

> **Live viewer note:** Because the viewer scripts advance `target_pos` using wall-clock `time.time()` with `time.sleep(0.005)`, live peak midpoint error is **`~10 mm`** instead of `~1 mm` (headless uses exact `data.time`).

### 2. Unreachable Target Stress Test (`[1.2, 0.0, 0.5]`, `500` steps)

| Metric | `lesson7_math_ik.py` (`pinv`) | `lesson7_dls_ik.py` (DLS, `λ=0.05`) |
| :--- | :---: | :---: |
| **Stability** | **Unstable (`NaN/Inf` in `QACC` at `t=0.12 s`)** | **Stable (no warnings)** |
| **Peak joint step `max \|dq\|`** | `63.995 rad` | **`5.890 rad`** (**~10.9× smaller**) |
| **Final position error** | `913.58 mm` (diverged) | **`351.20 mm`** (closest reachable pose) |

---

## Takeaways

1. **Weld IK (`19.81 mm` mean)** is a spring-like physics constraint — easy for quick 6-DOF demos, but not how real robots work.
2. **`pinv` IK (`0.72 mm` mean)** tracks tightly inside the workspace, but blows up at singularities/unreachable poses.
3. **DLS IK (`0.74 mm` mean)** costs only **`+0.02 mm`** normally while staying completely stable out of reach — the standard foundation for real robot controllers.
4. **Next upgrade:** Both `pinv` and DLS currently track **position only** (`jacp`, `3 × 6`), letting wrist orientation drift `~120°`. Stacking `J = [jacp; jacr]` (`6 × 6`) with DLS adds full 6-DOF pose control.

Next, continue to **`03_rl/`** to see how a **PPO Reinforcement Learning** agent learns to reach random 3D targets without computing a Jacobian at all.

# `01_basics` — MuJoCo Fundamentals

This folder covers the core building blocks of **MuJoCo**: defining models in MJCF (XML), compiling `MjModel` vs. `MjData`, stepping physics, joints & degrees of freedom, actuators, state readout, and contact friction.

Run any lesson from the repository root:

```bash
python 01_basics/lesson1_basics.py
python 01_basics/lesson2_pendulum.py
python 01_basics/lesson3_motor.py
python 01_basics/lesson4_sensors.py
python 01_basics/lesson5_friction.py
```

---

## Core Mental Model (Applies to Every Lesson)

| Concept | What it is |
| :--- | :--- |
| **MJCF (`xml`)** | MuJoCo's XML modeling language. Describes bodies, joints, geoms (shapes/collisions), lights, options, and actuators. |
| **`MjModel`** | **Static** compiled description of the world (masses, inertias, geometry sizes, joint axes, friction, actuator gear ratios). Rarely changes during simulation. |
| **`MjData`** | **Dynamic** simulation state (`qpos`, `qvel`, `ctrl`, `time`, contact forces, Jacobians). Updated every `mj_step()`. |
| **`mj_step(model, data)`** | Advances the physics engine by one timestep (`model.opt.timestep`, default **`0.002 s` = 500 Hz**). |
| **`viewer.sync()`** | Copies the current `data` state to the passive 3D viewer window. Physics and rendering are decoupled. |

---

## Lesson 1: `lesson1_basics.py` — Falling Sphere & Simulation Loop

<p align="center">
  <img src="../media/lesson1_basics.gif" alt="Lesson 1: Red sphere falling onto the ground plane in MuJoCo" width="480" />
</p>

### What Happens
A red sphere of radius `0.1 m` starts at `(0, 0, 1)` above a static ground plane and falls under default gravity (`0, 0, -9.81 m/s²`), colliding with the floor.

### Key MJCF & Code Concepts
- **`<worldbody>`**: The root stationary frame. Any `<geom>` placed directly inside `<worldbody>` (like the `plane`) is **fixed to the world**.
- **`<body pos="0 0 1">`**: Creates a movable coordinate frame `1 m` above the origin.
- **`<joint type="free"/>`**: Grants the body **6 degrees of freedom** (3 translation + 3 rotation). Without a joint, a child body would be rigidly welded to `<worldbody>`.
  - **Subtle detail:** A free joint uses **7 values in `data.qpos`** (`x, y, z, qw, qx, qy, qz` — position + unit quaternion) and **6 values in `data.qvel`** (`vx, vy, vz, wx, wy, wz` — linear + angular velocity).
- **Real-time pacing**: `mj_step` advances simulation time by `0.002 s`, while `time.sleep(0.005)` pauses `5 ms` of wall-clock time per step. That means the simulation runs roughly **2.5× slower than real time** (`0.002 / 0.005 = 0.4×` speed) so it is easy to watch.

### Try It Yourself
1. Print `model.nq`, `model.nv`, `data.qpos.shape`, and `data.qvel.shape` to see the `7` vs. `6` free-joint layout.
2. Replace `time.sleep(0.005)` with `time.sleep(model.opt.timestep)` to run closer to real time.
3. Add a second sphere at `pos="0.05 0 1.6"` to observe sphere-on-sphere contact.

---

## Lesson 2: `lesson2_pendulum.py` — Double Pendulum & Hinge Joints

<p align="center">
  <img src="../media/lesson2_pendulum.gif" alt="Lesson 2: Double pendulum swinging chaotically in MuJoCo" width="480" />
</p>

### What Happens
Two `1 m` capsule links are connected in a kinematic chain by hinge joints rotating around the **Y-axis**. An initial angular velocity of `5 rad/s` is injected into the top joint, producing swinging, chaotic motion.

### Key MJCF & Code Concepts
- **Nested `<body>` hierarchy**: The green link is defined *inside* the red link at `pos="0 0 -1"`. Its pose is always **relative to its parent body**, so it automatically hangs from the bottom tip of the red link.
- **`<joint type="hinge" axis="0 1 0"/>`**: Restricts motion to a single rotational degree of freedom around the Y-axis (`1` entry in `qpos` and `qvel` per hinge). Total state size here: `nq = 2`, `nv = 2`.
- **`<geom type="capsule" size=".05" fromto="0 0 0 0 0 -1"/>`**: Draws a capsule of radius `0.05 m` from the body origin to `1 m` straight down. MuJoCo automatically computes mass and inertia from the geometry volume and default density (`1000 kg/m³`, like water).
- **Setting initial state directly**: `data.qvel[0] = 5` sets the shoulder angular velocity (`rad/s`) before the loop starts.
- **Zero-damping chaos**: Because no joint damping is specified, energy dissipates very slowly (only via numerical integration), making the double pendulum highly sensitive to tiny changes in initial conditions.

### Try It Yourself
1. Change `data.qvel[0] = 5` to `5.01` and compare how quickly the trajectories diverge.
2. Add `damping="0.5"` inside each `<joint .../>` tag to see physically realistic energy loss.
3. Add a 3rd link inside the green body to make a triple pendulum.

---

## Lesson 3: `lesson3_motor.py` — Actuators & Open-Loop Torque Control

<p align="center">
  <img src="../media/lesson3_motor.gif" alt="Lesson 3: Sinusoidal motor torque driving the double pendulum shoulder" width="480" />
</p>

### What Happens
A motor actuator is attached to the named `shoulder` joint and driven with a sinusoidal control signal. The lower (green) arm has **no motor** — it swings purely due to coupling forces and gravity (an **underactuated** system, just like the Acrobot).

### Key MJCF & Code Concepts
- **Naming joints for actuators**: Adding `name="shoulder"` lets the `<actuator>` block reference it with `joint="shoulder"`.
- **`<motor name="my_motor" joint="shoulder" gear="500"/>`**:
  - A `<motor>` actuator applies **generalized torque**:
    $$\tau = \text{gear} \times \text{ctrl}$$
  - With `gear="500"` and `ctrl = sin(2t) ∈ [-1, 1]`, the motor applies torque between **`-500 Nm` and `+500 Nm`**.
- **Open-loop control**: `control_signal = math.sin(current_time * 2)` depends only on time — it does **not** read the joint angle or velocity (`qpos`/`qvel`).
- **Wall-clock vs. simulation time**: This script uses `current_time = time.time() - start_time` (wall-clock time). In headless or slow simulations, it is better practice to use `data.time` (simulation time) so control stays deterministic and independent of CPU speed.

### Try It Yourself
1. Lower `gear="500"` to `gear="100"` and notice how gravity starts dominating the swing.
2. Replace `time.time() - start_time` with `data.time` and compare the oscillation speed.
3. Add a second motor on the elbow joint and drive both out of phase (`math.cos(data.time * 2)`).

---

## Lesson 4: `lesson4_sensors.py` — Constant Torque & State Readout

<p align="center">
  <img src="../media/lesson4_sensors.gif" alt="Lesson 4: Constant 40 Nm shoulder torque on the double pendulum" width="480" />
</p>

### What Happens
Applies a constant torque to the shoulder joint (`ctrl = 0.2`, `gear = 200` → **`40 Nm`**) and periodically prints simulation time, shoulder angle (`qpos[0]`), and angular velocity (`qvel[0]`).

### Key MJCF & Code Concepts
- **Direct state access**: MuJoCo stores exact joint positions and velocities in `data.qpos` and `data.qvel`, so you can inspect internal state without defining `<sensor>` tags.
  - `data.qpos[0] = 0` → hanging straight down (`-Z`).
  - `data.qpos[0] = ±1.57 rad` (`±90°`) → horizontal.
- **Gravity equilibrium**: The constant `40 Nm` torque pushes the pendulum upward until gravitational torque balances it (and it oscillates around that equilibrium because there is no damping).
- **Subtle quirk in the print condition**: `if data.time % 0.5 < 0.01:` triggers on **multiple consecutive steps** every `0.5 s` (since `timestep = 0.002 s`, `0.01 / 0.002 = 5` prints per interval). Using a step counter (`step % 250 == 0`) prints cleanly once every `0.5 s`.
- **Note on units & signs**: All angles in MuJoCo are **radians**, angular velocities are **rad/s**, and positive rotation follows the **right-hand rule** around the joint axis (`axis="0 1 0"`).

### Try It Yourself
1. Replace the print condition with a step counter (`step_count % 250 == 0`) to print once every `0.5 s`.
2. Print `data.qpos[1]` and `data.qvel[1]` too so you can watch the unactuated lower arm whip around.
3. Add `<sensor><jointpos name="sh_pos" joint="shoulder"/></sensor>` to see how simulated hardware sensors compare to reading `data.qpos[0]` directly.

---

## Lesson 5: `lesson5_friction.py` — Free Joint & Sliding Friction

<p align="center">
  <img src="../media/lesson5_friction.gif" alt="Lesson 5: Blue cube decelerating under sliding friction in MuJoCo" width="480" />
</p>

### What Happens
A blue cube rests on a floor plane with explicit friction coefficients and receives an initial horizontal push of `5 m/s` along the X-axis. Sliding friction gradually decelerates it to a stop.

### Key MJCF & Code Concepts
- **Box `size` = half-extents**: `<geom type="box" size=".1 .1 .1"/>` creates a **`0.2 m × 0.2 m × 0.2 m` cube** (NOT `0.1 m`). Because its center is at `pos="0 0 0.1"`, its bottom face sits **exactly flush** on the `z = 0` plane.
- **Three friction coefficients**: `friction="1.0 0.005 0.0001"` specifies:
  1. **Sliding friction (`1.0`)**: Tangential resistance opposing linear slip (dominant here).
  2. **Torsional friction (`0.005`)**: Resistance to spinning in place around the contact normal.
  3. **Rolling friction (`0.0001`)**: Resistance to rolling (matters more for spheres/cylinders).
- **Kinematics check**: On a flat plane with `μ = 1.0` and `g = 9.81 m/s²`, deceleration is $a = -\mu g \approx -9.81\,\text{m/s}^2$. With initial speed $v_0 = 5\,\text{m/s}$:
  - Stopping time: $t = v_0 / (\mu g) \approx 0.51\,\text{s}$
  - Stopping distance: $d = v_0^2 / (2 \mu g) \approx 1.27\,\text{m}$
- **Free-joint velocity indexing**: `data.qvel[0] = 5` sets `vx`. Indices `0, 1, 2` are linear velocity `(vx, vy, vz)` and `3, 4, 5` are angular velocity `(wx, wy, wz)`.

### Try It Yourself
1. Lower sliding friction to `0.1` (ice-like) and confirm it slides ~10× farther before stopping.
2. Print `data.qpos[0]` when `abs(data.qvel[0]) < 0.01` to compare the simulated stopping distance with the analytical formula `1.27 m`.
3. Set `data.qvel[5] = 10` (yaw spin) while sliding to observe torsional friction slowing the rotation.

---

## Summary Progression

```text
lesson1_basics.py     →  World, free joint, mj_step loop, viewer.sync
lesson2_pendulum.py   →  Body hierarchy, hinge joints, qvel init, chaos
lesson3_motor.py      →  Actuators (<motor>), gear ratio, open-loop ctrl
lesson4_sensors.py    →  Constant torque, reading qpos/qvel & data.time
lesson5_friction.py   →  Box half-extents, 6-DOF qvel, contact friction
```

Once you're comfortable with these five concepts, move on to **`02_control_ik/`** to apply them to a real 6-DOF industrial arm (UR5e).

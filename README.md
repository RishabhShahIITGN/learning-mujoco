# Learning MuJoCo

A structured progression of robotics simulation projects in **MuJoCo** and **Python**, covering rigid-body dynamics, actuator control, inverse kinematics (**Weld**, **Pseudo-Inverse**, and **Damped Least Squares**), **Deep Reinforcement Learning (PPO)**, and **eye-in-hand computer vision (OpenCV)** on a **Universal Robots UR5e** manipulator.

<p align="center">
  <img src="media/lesson10_ur5_rl.gif" alt="UR5e reaching 4 consecutive green targets with trained PPO policy" width="44%" />
  &nbsp;&nbsp;
  <img src="media/vision_centroid_result.png" alt="Eye-in-hand OpenCV HSV centroid detection at (319, 239)" width="44%" />
  <br />
  <em><strong>Left:</strong> Trained PPO policy reaching 4/4 randomly placed 5 cm targets in <code>UR5ReachEnv</code> (<strong>100%</strong> eval success rate). <strong>Right:</strong> Wrist-mounted <code>eye_in_hand</code> camera detection marking the target centroid at <strong>(319, 239)</strong>.</em>
</p>

---

## Key Results

| Module | Experiment | Measured Result |
| :--- | :--- | :--- |
| **`02_control_ik/`** | Normal sweep (headless, `dt = 0.002 s`) | `<weld>`: **`19.81 mm`** mean (`9.37°` orient) · `pinv`: **`0.72 mm`** · **DLS (`λ=0.05`)**: **`0.74 mm`** |
| **`02_control_ik/`** | Unreachable target stress test (`[1.2, 0, 0.5]`) | `pinv`: **`NaN/Inf` (`64.0 rad` spike)** · **DLS**: **Stable (`5.89 rad` max)** |
| **`03_rl/`** | `UR5ReachEnv` PPO (`100` deterministic episodes) | **`100 / 100` (`100.0%`)** hit rate (`< 50 mm`), **`41.65 mm`** mean min dist, **`0.61 s`** mean time to hit |
| **`04_vision/`** | `eye_in_hand` HSV segmentation (`640×480`) | Target isolated cleanly (**`15,503 px` / `5.05%`**), centroid at **`(319, 239)`** |

---

## Tech Stack
- **Physics Engine:** MuJoCo
- **Language:** Python 3
- **Libraries:** `mujoco`, `numpy`, `gymnasium`, `stable-baselines3`, `torch` (CPU), `imageio`, `imageio-ffmpeg`, `opencv-python`, `pillow`
- **Robot Model:** Universal Robots UR5e (from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), with wrist `eye_in_hand` camera added in `ur5e.xml`)

---

## Project Structure

```text
learning-mujoco/
├── assets/
│   └── universal_robots_ur5e/   # UR5e MJCF models, meshes, and upstream LICENSE
├── 01_basics/                   # Core loop, joints, motors, state, friction (+ README & GIFs)
├── 02_control_ik/               # UR5e loading, weld IK, pinv IK, DLS IK (+ README, benchmarks & GIFs)
├── 03_rl/                       # PPO benchmarks, UR5ReachEnv, train/eval/test/record (+ README & GIFs)
├── 04_vision/                   # eye_in_hand camera & OpenCV HSV tracking (+ README & pipeline images)
├── models/                      # Saved PPO checkpoints (*.zip)
├── media/                       # Rendered GIFs, videos, and CV pipeline images
├── requirements.txt
├── LICENSE
└── README.md
```

---

## Setup

```bash
git clone https://github.com/RishabhShahIITGN/learning-mujoco.git
cd learning-mujoco

python3 -m venv .venv
source .venv/bin/activate  # On Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

---

## Quickstart

All scripts resolve paths relative to the repository root and can be run directly:

```bash
# 01 — Basics & physics
python 01_basics/lesson1_basics.py
python 01_basics/lesson2_pendulum.py

# 02 — UR5e control & Inverse Kinematics
python 02_control_ik/lesson6_ur5.py
python 02_control_ik/lesson7_ik.py
python 02_control_ik/lesson7_math_ik.py
python 02_control_ik/lesson7_dls_ik.py

# 03 — Reinforcement Learning (UR5e reaching)
python 03_rl/lesson10_test.py          # Interactive evaluation of models/ur5_reach_model.zip
python 03_rl/lesson10_eval.py          # Quantitative 100-episode evaluation
python 03_rl/lesson10_train.py         # Headless PPO training (300k steps + EvalCallback)
python 03_rl/lesson10_record_video.py  # Save 300-frame rollout to media/ur5_victory.mp4

# 04 — Eye-in-hand camera & OpenCV detection
python 04_vision/lesson11_debug_view.py
python 04_vision/lesson12_color_picker.py
python 04_vision/lesson12_cv_intro.py
```

A recorded UR5e reaching rollout is available at [`media/ur5_victory.mp4`](media/ur5_victory.mp4).

---

## Modules & Documentation

Each folder contains its own guide with visual previews, math, and implementation details:

### [`01_basics/`](01_basics/README.md) — Basics & Physics
| File | Description |
| :--- | :--- |
| `lesson1_basics.py` | Core MuJoCo simulation loop with a falling sphere (`mj_step`, `viewer.sync`). |
| `lesson2_pendulum.py` | Double pendulum hinge joints with initial angular velocity (`qvel`). |
| `lesson3_motor.py` | Actuator torque control using a sinusoidal command signal. |
| `lesson4_sensors.py` | Reading joint angles (`qpos`) and velocities (`qvel`) under constant torque. |
| `lesson5_friction.py` | 6-DOF free-joint box sliding and decelerating under ground friction. |

### [`02_control_ik/`](02_control_ik/README.md) — UR5e Control & Inverse Kinematics
| File | Description |
| :--- | :--- |
| `lesson6_ur5.py` | Loads the UR5e MJCF model, prints actuator names, and commands joints directly. |
| `lesson7_ik.py` | Shortcut 6-DOF IK via MuJoCo `<equality><weld>` constraint tracking a mocap target. |
| `lesson7_math_ik.py` | Closed-loop Jacobian pseudo-inverse IK ($\Delta q = J_p^+ e$) with `<weld>` disabled. |
| `lesson7_dls_ik.py` | Damped Least Squares (Levenberg-Marquardt) IK for singularity-safe tracking. |

### [`03_rl/`](03_rl/README.md) — Reinforcement Learning (PPO)
| File | Description |
| :--- | :--- |
| `lesson8_rl.py` | Trains PPO on `InvertedPendulum-v5`; saves to `models/my_balanced_stick.zip`. |
| `lesson9_reacher.py` | Trains PPO headless on `Reacher-v4`; saves to `models/my_reacher_robot.zip`. |
| `ur5_env.py` | Gymnasium-compliant `UR5ReachEnv` (`check_env` passed) with relative vector observations (`dist_vec`), `ctrl` reset, `self.np_random` seeding, and action smoothness penalty. |
| `lesson10_train.py` | Headless PPO training (`300k` steps) with `Monitor` and `EvalCallback` saving the best checkpoint to `models/ur5_reach_model.zip`. |
| `lesson10_eval.py` | Runs `100` deterministic evaluation episodes and reports hit rate, distance metrics, and time to hit. |
| `lesson10_test.py` | Evaluates `models/ur5_reach_model.zip` in the interactive MuJoCo viewer. |
| `lesson10_record_video.py` | Records a 300-frame evaluation rollout via `env.render()` to `media/ur5_victory.mp4`. |

### [`04_vision/`](04_vision/README.md) — Eye-in-Hand Rendering & Computer Vision
| File | Description |
| :--- | :--- |
| `check_color.py` | Verifies that the target sphere alpha channel in `lesson10_ur5_rl.xml` is opaque (`1.0`). |
| `lesson11_camera_test.py` | Renders a frame from the wrist `eye_in_hand` camera to `media/robot_view.png`. |
| `lesson11_debug_view.py` | Places the green target `0.30 m` along `eye_in_hand`'s optical axis and saves `media/robot_view_debug.png`. |
| `lesson11_smart_camera.py` | Runs the trained RL policy until target contact, then captures `media/robot_view_smart.png`. |
| `lesson12_color_picker.py` | Samples the center pixel RGB/HSV values of `media/robot_view_debug.png` for threshold calibration. |
| `lesson12_cv_intro.py` | Segments the green target in HSV, saves `media/vision_hsv_mask.png`, computes the centroid via image moments, and annotates `media/robot_vision_result.png`. |

---

## Credits & License
- Code in this repository is licensed under the [MIT License](LICENSE).
- The UR5e robot model and meshes under `assets/universal_robots_ur5e/` are sourced from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) and remain subject to their upstream [LICENSE](assets/universal_robots_ur5e/LICENSE).

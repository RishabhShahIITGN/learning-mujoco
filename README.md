# Learning MuJoCo

A structured progression of robotics simulation projects in **MuJoCo** and **Python**, covering rigid-body dynamics, actuator control, inverse kinematics, **Deep Reinforcement Learning (PPO)**, and **eye-in-hand computer vision** on a **Universal Robots UR5e** manipulator.

<p align="center">
  <img src="media/robot_vision_result.png" alt="UR5e eye-in-hand OpenCV target detection" width="48%" />
</p>

## Tech Stack
- **Physics Engine:** MuJoCo
- **Language:** Python 3
- **Libraries:** `mujoco`, `numpy`, `gymnasium`, `stable-baselines3`, `imageio`, `imageio-ffmpeg`, `opencv-python`
- **Robot Model:** Universal Robots UR5e (from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie))

## Project Structure

```text
learning-mujoco/
├── assets/
│   └── universal_robots_ur5e/   # UR5e MJCF models, meshes, and upstream LICENSE
├── 01_basics/                   # Core MuJoCo loop, joints, motors, state, friction
├── 02_control_ik/               # Loading UR5e, weld-constraint IK, Jacobian IK
├── 03_rl/                       # Custom Gym env + PPO training/testing/video
├── 04_vision/                   # Eye-in-hand rendering and OpenCV HSV tracking
├── models/                      # Saved PPO policy checkpoints (*.zip)
├── media/                       # Recorded demo video and vision result images
├── requirements.txt
├── LICENSE
└── README.md
```

## Setup

```bash
git clone https://github.com/RishabhShahIITGN/learning-mujoco.git
cd learning-mujoco

python3 -m venv .venv
source .venv/bin/activate  # On Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

## Quickstart

All scripts resolve paths relative to the repository root, so you can run them directly:

```bash
# Basics & physics
python 01_basics/lesson1_basics.py
python 01_basics/lesson2_pendulum.py

# UR5e control & Inverse Kinematics
python 02_control_ik/lesson6_ur5.py
python 02_control_ik/lesson7_math_ik.py

# Reinforcement Learning (UR5e reach task)
python 03_rl/lesson10_test.py          # Run the pretrained model in models/
python 03_rl/lesson10_train.py         # Retrain from scratch (100k PPO steps)
python 03_rl/lesson10_record_video.py  # Save rollout to media/ur5_victory.mp4

# Eye-in-hand vision & OpenCV
python 04_vision/lesson11_debug_view.py
python 04_vision/lesson12_cv_intro.py
```

A pre-recorded UR5e reaching rollout is included at [`media/ur5_victory.mp4`](media/ur5_victory.mp4).

## Lessons

### `01_basics/` — Basics & Physics
| File | Description |
| :--- | :--- |
| `lesson1_basics.py` | Core MuJoCo simulation loop with a falling sphere (`mj_step`, `viewer.sync`). |
| `lesson2_pendulum.py` | Double pendulum hinge joints with initial angular velocity (`qvel`). |
| `lesson3_motor.py` | Actuator torque control using a sinusoidal command signal. |
| `lesson4_sensors.py` | Reading joint angles (`qpos`) and velocities (`qvel`) under constant torque. |
| `lesson5_friction.py` | 6-DOF free-joint box sliding and decelerating due to ground friction. |

### `02_control_ik/` — Robotics Control & Inverse Kinematics
| File | Description |
| :--- | :--- |
| `lesson6_ur5.py` | Loads the UR5e MJCF model, prints actuator names, and waves joints. |
| `lesson7_ik.py` | IK via MuJoCo `<weld>` equality constraint tracking a mocap target. |
| `lesson7_math_ik.py` | Closed-loop Jacobian pseudo-inverse IK ($\dot{q} = J^+ \dot{x}$) with `<weld>` disabled. |
| `lesson7_dls_ik.py` | Damped Least Squares (Levenberg-Marquardt) IK for singularity-safe tracking. |

### `03_rl/` — Reinforcement Learning (PPO)
| File | Description |
| :--- | :--- |
| `lesson8_rl.py` | Trains a PPO agent on `InvertedPendulum-v5`; saves to `models/my_balanced_stick.zip`. |
| `lesson9_reacher.py` | Trains a PPO agent headless on `Reacher-v4`, then renders `Reacher-v5`; saves to `models/my_reacher_robot.zip`. |
| `ur5_env.py` | Custom `gymnasium.Env` (`UR5ReachEnv`) for 6-DOF UR5e reaching using relative target vector observations (`dist_vec`). |
| `lesson10_train.py` | Trains PPO for 100k timesteps on `UR5ReachEnv`; saves to `models/ur5_reach_model.zip`. |
| `lesson10_test.py` | Evaluates `models/ur5_reach_model.zip` in the interactive MuJoCo viewer. |
| `lesson10_record_video.py` | Records a 300-frame evaluation rollout to `media/ur5_victory.mp4`. |

### `04_vision/` — Camera Rendering & Computer Vision
| File | Description |
| :--- | :--- |
| `lesson11_camera_test.py` | Renders a frame from the `eye_in_hand` camera and saves `media/robot_view.png`. |
| `lesson11_debug_view.py` | Positions the target in front of the gripper camera and saves `media/robot_view_debug.png`. |
| `lesson11_smart_camera.py` | Runs the trained RL policy until target contact, then captures `media/robot_view_smart.png`. |
| `lesson12_color_picker.py` | Samples the center pixel RGB/HSV values of `media/robot_view_debug.png` for thresholding. |
| `lesson12_cv_intro.py` | Detects the green target via HSV masking and image moments; saves `media/robot_vision_result.png`. |
| `check_color.py` | Verifies the target sphere RGBA values in `lesson10_ur5_rl.xml` to ensure it is opaque. |

## Credits & License
- Code in this repository is licensed under the [MIT License](LICENSE).
- The UR5e robot model and meshes under `assets/universal_robots_ur5e/` are sourced from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) and remain subject to their upstream [LICENSE](assets/universal_robots_ur5e/LICENSE).

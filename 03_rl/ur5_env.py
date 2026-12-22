from pathlib import Path

import gymnasium as gym
import mujoco
import mujoco.viewer
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent


class UR5ReachEnv(gym.Env):
    """Custom Gymnasium environment for 6-DOF UR5e target reaching."""

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 50}

    def __init__(self, render_mode=None, max_steps=300, hit_threshold=0.05):
        super().__init__()

        xml_path = REPO_ROOT / "assets" / "universal_robots_ur5e" / "lesson10_ur5_rl.xml"
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.data = mujoco.MjData(self.model)

        # Cache MuJoCo IDs and actuator limits for faster stepping
        self.site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "attachment_site"
        )
        self.target_mocap_id = self.model.body("target").mocapid[0]
        self.ctrl_low = self.model.actuator_ctrlrange[:, 0].astype(np.float32)
        self.ctrl_high = self.model.actuator_ctrlrange[:, 1].astype(np.float32)

        self.reset_pose = np.array(
            [-1.57, -1.57, 1.57, -1.57, -1.57, 0.0], dtype=np.float32
        )
        self.hit_threshold = float(hit_threshold)
        self.max_steps = int(max_steps)
        self.frame_skip = 10  # 10 * 0.002s = 0.02s -> 50 Hz control rate
        self.action_scale = 0.1
        self.current_step = 0

        # Action: incremental joint position command in [-1, 1] per joint
        self.action_space = gym.spaces.Box(
            low=-1.0, high=1.0, shape=(6,), dtype=np.float32
        )

        # Obs: 6 qpos + 6 qvel + 3 relative vector (target_pos - hand_pos) = 15
        self.observation_space = gym.spaces.Box(
            low=-np.inf, high=np.inf, shape=(15,), dtype=np.float32
        )

        # Renderer setup
        self.render_mode = render_mode
        self.viewer = None
        self._renderer = None
        if self.render_mode == "human":
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        self.current_step = 0

        # Reset robot state AND actuator targets to prevent step-1 jumps
        self.data.qpos[:] = self.reset_pose
        self.data.qvel[:] = 0.0
        self.data.ctrl[:] = self.reset_pose

        # Sample target deterministically via Gymnasium's RNG
        x = self.np_random.uniform(0.3, 0.7)
        y = self.np_random.uniform(-0.3, 0.3)
        z = self.np_random.uniform(0.2, 0.6)
        self.data.mocap_pos[self.target_mocap_id] = [x, y, z]

        mujoco.mj_forward(self.model, self.data)

        if self.render_mode == "human" and self.viewer is not None:
            self.viewer.sync()

        return self._get_obs(), {}

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        action = np.clip(action, self.action_space.low, self.action_space.high)

        # 1. Apply incremental joint position target clamped to actuator limits
        self.data.ctrl[:] = np.clip(
            self.data.ctrl[:] + action * self.action_scale,
            self.ctrl_low,
            self.ctrl_high,
        )

        # 2. Advance physics (50 Hz control rate)
        for _ in range(self.frame_skip):
            mujoco.mj_step(self.model, self.data)

        self.current_step += 1

        # 3. Compute distance & shaped reward
        hand_pos = self.data.site_xpos[self.site_id]
        target_pos = self.data.mocap_pos[self.target_mocap_id]
        distance = float(np.linalg.norm(target_pos - hand_pos))
        action_penalty = 0.01 * float(np.sum(np.square(action)))

        reward = -distance - action_penalty

        # 4. Termination (goal reached) vs. truncation (timeout)
        terminated = distance < self.hit_threshold
        if terminated:
            reward += 10.0

        truncated = self.current_step >= self.max_steps

        if self.render_mode == "human" and self.viewer is not None:
            self.viewer.sync()

        info = {
            "distance": distance,
            "is_success": bool(terminated),
        }
        return self._get_obs(), float(reward), bool(terminated), bool(truncated), info

    def _get_obs(self):
        qpos = self.data.qpos.flat[:6]
        qvel = self.data.qvel.flat[:6]
        target_pos = self.data.mocap_pos[self.target_mocap_id]
        hand_pos = self.data.site_xpos[self.site_id]
        dist_vec = target_pos - hand_pos
        return np.concatenate([qpos, qvel, dist_vec]).astype(np.float32)

    def render(self):
        if self.render_mode == "human":
            if self.viewer is None:
                self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self.viewer.sync()
            return None
        if self.render_mode == "rgb_array":
            if self._renderer is None:
                self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self._renderer.update_scene(self.data)
            return self._renderer.render()
        return None

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

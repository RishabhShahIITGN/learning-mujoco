# `04_vision` — Eye-in-Hand Rendering & OpenCV Perception

Technical documentation for the computer vision scripts using MuJoCo's offscreen `Renderer` and **OpenCV** (`cv2`) to capture frames from a wrist-mounted camera and localize the green target sphere in pixel coordinates.

```bash
python 04_vision/check_color.py            # Verify target sphere opacity in XML
python 04_vision/lesson11_camera_test.py   # Render from eye_in_hand to media/robot_view.png
python 04_vision/lesson11_debug_view.py    # Place target in front of camera -> media/robot_view_debug.png
python 04_vision/lesson11_smart_camera.py  # Run PPO policy to target, then capture frame
python 04_vision/lesson12_color_picker.py  # Sample center-pixel RGB/HSV values
python 04_vision/lesson12_cv_intro.py      # HSV mask + centroid detection -> media/robot_vision_result.png
```

---

## Pipeline Overview

```text
UR5e Scene (MuJoCo) ──▶ Offscreen Renderer (640×480) ──▶ RGB → HSV Mask ──▶ Image Moments ──▶ Centroid (cx, cy)
```

<p align="center">
  <img src="../media/robot_view_debug.png" alt="Raw eye-in-hand camera render of the green target sphere" width="44%" />
  &nbsp;&nbsp;
  <img src="../media/robot_vision_result.png" alt="OpenCV HSV detection result marking the target centroid in red" width="44%" />
  <br />
  <em><strong>Left:</strong> Raw <code>eye_in_hand</code> camera capture (<code>media/robot_view_debug.png</code>) with the green target positioned in front of the wrist. <strong>Right:</strong> OpenCV detection output (<code>media/robot_vision_result.png</code>) marking the computed centroid with a red dot.</em>
</p>

> **Important setup note (`eye_in_hand` camera):** `lesson11_camera_test.py`, `lesson11_debug_view.py`, and `lesson11_smart_camera.py` request `camera="eye_in_hand"`, which is not currently defined in the committed `assets/universal_robots_ur5e/ur5e.xml`. To run the `lesson11_*.py` scripts, add a camera tag inside the `wrist_3_link` body of `ur5e.xml` (near `attachment_site`), for example:
> ```xml
> <camera name="eye_in_hand" pos="0 0.08 0.05" quat="0 1 0 0" fovy="60"/>
> ```
> Adjust `pos` and `quat` to match your desired mounting offset and viewing direction. The `lesson12_*.py` scripts work immediately because they read `media/robot_view_debug.png` directly.

---

## Script Reference

### Camera Rendering & Debugging (`lesson11_*.py`, `check_color.py`)

| Script | Purpose | Output |
| :--- | :--- | :--- |
| **`check_color.py`** | Reads `geom_rgba` of the `target` body and checks that alpha `== 1.0` (opaque). | Console check |
| **`lesson11_camera_test.py`** | Moves UR5e to a downward-looking joint pose `[0, -1.57, 1.57, -1.57, -1.57, 0]` and captures one `640×480` frame from `eye_in_hand`. | `media/robot_view.png` |
| **`lesson11_debug_view.py`** | Same fixed pose, plus places the target mocap sphere directly in front of the camera at `[0.1, 0.6, 0.5]` to guarantee visibility. | `media/robot_view_debug.png` |
| **`lesson11_smart_camera.py`** | Loads `models/ur5_reach_model.zip`, runs the PPO policy deterministically until target contact (`terminated`), and captures a close-up frame from `eye_in_hand`. | `media/robot_view_smart.png` |

### OpenCV Detection (`lesson12_*.py`)

| Script | Purpose | Output |
| :--- | :--- | :--- |
| **`lesson12_color_picker.py`** | Samples the center pixel `(width // 2, height // 2)` of `media/robot_view_debug.png` and prints its RGB and OpenCV HSV values for threshold calibration. | Console RGB/HSV |
| **`lesson12_cv_intro.py`** | Converts the image to HSV, thresholds green pixels, computes the mask centroid via image moments, draws a marker at `(cx, cy)`, and saves the annotated image. | `media/robot_vision_result.png` |

---

## How Color Segmentation & Centroid Tracking Work

### 1. RGB → HSV Color Space
`lesson12_cv_intro.py` converts RGB frames to **HSV** (Hue, Saturation, Value) because Hue isolates color independently of lighting brightness:

```python
hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
lower_green = np.array([35, 40, 10])
upper_green = np.array([85, 255, 255])
mask = cv2.inRange(hsv, lower_green, upper_green)
```

- OpenCV scales Hue to **`[0, 179]`** (green typically falls around `35–85`).
- `cv2.inRange` outputs a binary mask: `255` for matching pixels, `0` otherwise.

### 2. Centroid Calculation (Image Moments)
Given the binary mask $M(x, y)$:

$$m_{00} = \sum_{x,y} M(x,y), \qquad c_x = \frac{m_{10}}{m_{00}}, \qquad c_y = \frac{m_{01}}{m_{00}}$$

```python
moments = cv2.moments(mask)
if moments["m00"] > 0:
    cx = int(moments["m10"] / moments["m00"])
    cy = int(moments["m01"] / moments["m00"])
    cv2.circle(image, (cx, cy), 10, (255, 0, 0), -1)  # Red marker in RGB
```

- Note: `imageio.imread` loads images in **RGB** order (unlike `cv2.imread`, which uses **BGR**), so `(255, 0, 0)` draws red and `cv2.COLOR_RGB2HSV` is the correct conversion flag.

---

## Known Limitations & Next Upgrades

1. **Missing `eye_in_hand` camera in `ur5e.xml`:** Add the `<camera>` element under `wrist_3_link` so `lesson11_*.py` run out of the box.
2. **Offline single-frame processing:** `lesson12_cv_intro.py` reads a static PNG (`media/robot_view_debug.png`). Running detection inside the simulation loop enables real-time tracking.
3. **Color-threshold fragility:** Hardcoded HSV bounds break under lighting changes or green background distractors. Contour filtering (largest contour / minimum area) or learned detectors improve robustness.
4. **Open-loop perception:** Pixel coordinates `(cx, cy)` are printed and drawn, but not yet fed back into control.
5. **Capstone upgrade — Visual Servoing (IBVS):** Compute pixel error `(cx - width/2, cy - height/2)` live from `eye_in_hand` and feed it into the DLS IK controller (`02_control_ik/lesson7_dls_ik.py`) or an RL policy (`03_rl/`) to close the perception-to-action loop.

# `04_vision` — Computer Vision Fundamentals & Eye-in-Hand Detection

Technical guide to the vision pipeline in this repository, starting from **digital image and OpenCV fundamentals** and building up to detecting a 3D target sphere from a wrist-mounted (`eye_in_hand`) camera on the UR5e.

```bash
python 04_vision/check_color.py            # Verify target sphere opacity in XML
python 04_vision/lesson11_camera_test.py   # Capture a test frame from eye_in_hand
python 04_vision/lesson11_debug_view.py    # Place target on optical axis -> media/robot_view_debug.png
python 04_vision/lesson11_smart_camera.py  # Run trained PPO policy to target, then capture frame
python 04_vision/lesson12_color_picker.py  # Measure center-pixel RGB/HSV values
python 04_vision/lesson12_cv_intro.py      # Segment green target + mark centroid
```

---

## Visual Pipeline Walkthrough

The four stages below show the same scene progressing from 3D simulation to pixel-coordinate localization:

<table>
  <tr>
    <td align="center" width="50%">
      <img src="../media/vision_scene_overview.png" alt="3rd-person view of UR5e looking at the green target sphere" width="100%" />
      <br />
      <em><strong>1. 3D Scene (External View)</strong> — UR5e positioned at <code>[0, -1.57, 1.57, -1.57, -1.57, 0]</code> with the 5 cm opaque green target placed <code>0.30 m</code> along the wrist camera's optical axis.</em>
    </td>
    <td align="center" width="50%">
      <img src="../media/vision_raw_rgb.png" alt="Raw eye_in_hand RGB camera image" width="100%" />
      <br />
      <em><strong>2. Raw Camera Image (RGB)</strong> — <code>640×480</code> frame rendered from <code>eye_in_hand</code> (<code>media/robot_view_debug.png</code>), with a level horizon and centered target.</em>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../media/vision_hsv_mask.png" alt="Binary HSV segmentation mask isolating the green sphere" width="100%" />
      <br />
      <em><strong>3. Binary HSV Mask</strong> — Output of <code>cv2.inRange</code> (<code>media/vision_hsv_mask.png</code>). Matching target pixels are white (<code>255</code>, <strong>15,503 px / 5.05%</strong>); all background pixels are black (<code>0</code>).</em>
    </td>
    <td align="center" width="50%">
      <img src="../media/vision_centroid_result.png" alt="Annotated RGB image with detected centroid at (319, 239)" width="100%" />
      <br />
      <em><strong>4. Centroid Localization</strong> — Annotated output (<code>media/robot_vision_result.png</code>) marking the computed centroid with a red crosshair and dot at <strong><code>(319, 239)</code></strong>.</em>
    </td>
  </tr>
</table>

---

## 1. Computer Vision Basics

### Digital Images as Arrays
To Python and OpenCV, an image is a numerical **NumPy array**:
- Shape: **`(height, width, channels)`** → here `(480, 640, 3)` (`307,200` pixels total).
- Data type: **`uint8`** — each value is an integer from `0` (darkest) to `255` (brightest).
- Array indexing: `image[y, x]` accesses the pixel at row **`y`** and column **`x`** (row comes first).

### Image Coordinate System
Unlike standard Cartesian plots where `(0, 0)` is at the bottom-left, image coordinates start at the **top-left corner**:

```text
(0, 0) ──────────────▶ +X (width: 0 to 639)
  │
  │        ● (319, 239)  ← near image center (320, 240)
  ▼
 +Y (height: 0 to 479)
```

### RGB vs. BGR Channel Order
- **`imageio.imread`** and **`mujoco.Renderer`** return pixels in **RGB** order (`[Red, Green, Blue]`).
- **`cv2.imread`** returns pixels in **BGR** order (`[Blue, Green, Red]`).
- Because this repo loads frames via `imageio`, `lesson12_cv_intro.py` uses **`cv2.COLOR_RGB2HSV`** (not `COLOR_BGR2HSV`), and pure red is **`(255, 0, 0)`**.

---

## 2. Virtual Camera in MuJoCo (`eye_in_hand`)

The wrist-mounted camera is attached inside `wrist_3_link` in [`assets/universal_robots_ur5e/ur5e.xml`](../assets/universal_robots_ur5e/ur5e.xml):

```xml
<camera name="eye_in_hand" pos="-0.03 0.11 0" xyaxes="0 0 1 -1 0 0" fovy="60"/>
```

- **Local optical axis:** MuJoCo cameras look along their local **`-Z`** axis, with local `+X` pointing right and local `+Y` pointing up.
- **`xyaxes="0 0 1 -1 0 0"`:** Aligns camera right (`+X`) and camera up (`+Y`) with the wrist frame so that `-Z` looks straight out the tool flange (`+Y` of `wrist_3_link`) while keeping the world horizon level at `[0, -1.57, 1.57, -1.57, -1.57, 0]`.
- **`fovy="60"`:** Sets a `60°` vertical field of view.
- **Offscreen rendering:** `mujoco.Renderer(model, height=480, width=640)` generates the RGB array directly without requiring an interactive viewer window.

---

## 3. Color Spaces: Why HSV Instead of RGB?

In **RGB**, color and brightness are mixed together across all three channels — a brightly lit green ball (`[0, 255, 0]`) and a shaded green ball (`[0, 100, 0]`) have very different values.

**HSV** separates color identity from lighting:

| Channel | Range (OpenCV `uint8`) | Meaning |
| :--- | :---: | :--- |
| **H (Hue)** | `0 – 179` | Pure color angle (half of standard `0–360°` to fit in `uint8`) |
| **S (Saturation)** | `0 – 255` | Color purity (`0` = gray/white, `255` = vivid) |
| **V (Value)** | `0 – 255` | Brightness (`0` = black, `255` = full intensity) |

Common OpenCV Hue ranges for reference:

| Color | Approximate Hue (`H`) |
| :--- | :---: |
| Red | `0 – 10` and `170 – 179` |
| Yellow | `20 – 35` |
| **Green** | **`35 – 85`** |
| Cyan | `85 – 100` |
| Blue | `100 – 130` |
| Magenta | `130 – 170` |

### Calibrating Color Thresholds (`lesson12_color_picker.py`)
Rather than guessing HSV bounds, `lesson12_color_picker.py` samples the center pixel `(320, 240)` of `media/robot_view_debug.png` and converts it to HSV:

```text
CENTER PIXEL ANALYSIS (Coordinates: 320, 240)
RGB Value: [  0 178   0]
HSV Value: [ 60 255 178]
```

Setting `lower_green = [35, 40, 10]` and `upper_green = [85, 255, 255]` brackets Hue `60` with generous tolerance for shading variations across the sphere.

---

## 4. Segmentation & Object Localization

### Step A — Binary Thresholding (`cv2.inRange`)
```python
hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
mask = cv2.inRange(hsv, lower_green, upper_green)
```
Every pixel falling inside `[lower_green, upper_green]` becomes **`255`** (white); every other pixel becomes **`0`** (black). The result is a single-channel `(480, 640)` binary image (see Stage 3 above).

### Step B — Centroid Calculation (Image Moments)
Given the binary mask $M(x, y) \in \{0, 255\}$, **image moments** compute its center of mass:

$$m_{00} = \sum_{x, y} M(x, y), \qquad m_{10} = \sum_{x, y} x\,M(x, y), \qquad m_{01} = \sum_{x, y} y\,M(x, y)$$

$$c_x = \frac{m_{10}}{m_{00}}, \qquad c_y = \frac{m_{01}}{m_{00}}$$

- **`m00`:** Sum of all mask pixel intensities (`m00 / 255` equals the target area in pixels). In this frame, `m00 = 3,953,265` → **`15,503` pixels** (`5.05%` of the image).
- **Zero-guard (`if moments["m00"] > 0:`):** Prevents division by zero when no target pixels match the threshold.
- **Measured centroid:** `cx = 319.47 → 319`, `cy = 239.34 → 239` (within `1 px` of the `(320, 240)` image center).

### Step C — Annotation
`lesson12_cv_intro.py` draws a red crosshair (`cv2.drawMarker`), filled center dot (`cv2.circle`), and pixel coordinate label (`cv2.putText`), then writes `media/robot_vision_result.png`.

---

## 5. Script Reference

| Script | Role | Output |
| :--- | :--- | :--- |
| **`check_color.py`** | Verifies that the target sphere's alpha channel (`geom_rgba[3]`) is `1.0` (opaque, not translucent). | Console check |
| **`lesson11_camera_test.py`** | Sets UR5e to `[0, -1.57, 1.57, -1.57, -1.57, 0]` and captures one `640×480` frame from `eye_in_hand`. | `media/robot_view.png` |
| **`lesson11_debug_view.py`** | Places the green target `0.30 m` straight along `eye_in_hand`'s optical axis (`-Z`) to guarantee a centered capture. | `media/robot_view_debug.png` |
| **`lesson11_smart_camera.py`** | Loads `models/ur5_reach_model.zip`, runs the PPO policy until contact (`terminated`), and snaps a close-up frame. | `media/robot_view_smart.png` |
| **`lesson12_color_picker.py`** | Prints RGB and HSV values at the center pixel `(320, 240)` of `media/robot_view_debug.png`. | Console RGB/HSV |
| **`lesson12_cv_intro.py`** | Runs RGB → HSV → binary mask → image moments centroid detection and annotates the result. | `media/vision_hsv_mask.png`, `media/robot_vision_result.png` |

---

## 6. Known Limitations & Next Upgrades

1. **Offline single-frame pipeline:** `lesson12_cv_intro.py` reads a static PNG. Wrapping detection inside the simulation loop enables real-time target tracking.
2. **Color-threshold sensitivity:** Fixed HSV bounds can pick up green distractors or fail under large lighting shifts. Adding `cv2.findContours` (keeping only the largest blob above a minimum area) or learned object detectors improves robustness.
3. **No depth information:** A single RGB camera provides 2D pixel location `(cx, cy)` only. Estimating 3D distance requires either a depth buffer (`renderer.enable_depth_rendering()`), known object radius + camera intrinsics (`fovy`), or stereo vision.
4. **Open-loop perception:** Pixel coordinates are not yet fed back into control. The natural capstone is **Image-Based Visual Servoing (IBVS)** — computing pixel error `(cx - 320, cy - 240)` live and driving the UR5e via the DLS IK controller (`02_control_ik/lesson7_dls_ik.py`).

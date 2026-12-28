from pathlib import Path
import cv2
import numpy as np
import imageio.v2 as imageio

REPO_ROOT = Path(__file__).resolve().parent.parent
MEDIA_DIR = REPO_ROOT / "media"
input_path = MEDIA_DIR / "robot_view_debug.png"
mask_path = MEDIA_DIR / "vision_hsv_mask.png"
output_path = MEDIA_DIR / "robot_vision_result.png"

# 1. Load the RGB image captured from the eye_in_hand camera
# Note: imageio loads images in RGB order (unlike cv2.imread, which uses BGR)
image = imageio.imread(str(input_path))

# 2. Convert RGB to HSV (Hue, Saturation, Value)
# HSV separates color (Hue) from brightness (Value), making thresholding more reliable
hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)

# 3. Define the green HSV range (OpenCV uses H: 0-179, S: 0-255, V: 0-255)
lower_green = np.array([35, 40, 10])
upper_green = np.array([85, 255, 255])

# 4. Create a binary mask (255 = green target pixel, 0 = background)
mask = cv2.inRange(hsv, lower_green, upper_green)
imageio.imwrite(str(mask_path), mask)

# 5. Find the center of the white region using image moments
moments = cv2.moments(mask)
if moments["m00"] > 0:
    cx = int(moments["m10"] / moments["m00"])
    cy = int(moments["m01"] / moments["m00"])

    # Draw crosshair + red centroid dot + pixel coordinate label (RGB red = (255, 0, 0))
    cv2.drawMarker(
        image,
        (cx, cy),
        (255, 0, 0),
        markerType=cv2.MARKER_CROSS,
        markerSize=28,
        thickness=2,
    )
    cv2.circle(image, (cx, cy), 6, (255, 0, 0), -1)
    cv2.putText(
        image,
        f"({cx}, {cy})",
        (cx + 14, cy - 12),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    print(f"Target Found at pixel coordinates: X={cx}, Y={cy}")
else:
    print("No green target found!")

# 6. Save the annotated result
imageio.imwrite(str(output_path), image)
print(f"Saved mask to '{mask_path}' and result to '{output_path}'.")

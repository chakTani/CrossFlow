"""
CrossFlow - An FPGA-Based Adaptive Traffic Intersection Management System
Module: traffic_density.py

Purpose:
    Estimate vehicle density independently for the North, South, East and West
    approaches of a four-way intersection using a static test image.

Pipeline:
    1. Load test_intersection.jpg
    2. Detect vehicles (COCO classes 2, 3, 5, 7) with pretrained YOLOv8n
    3. Assign each vehicle to an ROI using the CENTER of its bounding box
    4. Count vehicles per ROI
    5. Convert each count to a CrossFlow 2-bit density code
    6. Draw / display / print the results

CrossFlow density encoding (unchanged):
    0-2 vehicles  -> LOW        = 2'b00
    3-5 vehicles  -> MEDIUM     = 2'b01
    6-8 vehicles  -> HIGH       = 2'b10
    9+  vehicles  -> VERY HIGH  = 2'b11

Scope (for now):
    - NO UART communication.
    - NO Verilog changes.

Usage (Command Prompt):
    python traffic_density.py              -> run density estimation
    python traffic_density.py --calibrate  -> click on the image to read
                                              pixel coordinates for the ROIs
"""

import os
import sys

import cv2
import numpy as np
from ultralytics import YOLO

# ============================================================================
# CONFIGURATION  (edit this section for your own image)
# ============================================================================
IMAGE_PATH = "test_intersection.jpg"
MODEL_PATH = "yolov8n.pt"
WINDOW_NAME = "CrossFlow - Traffic Density"
OUTPUT_IMAGE_PATH = "traffic_density_output.jpg"   # set to None to skip saving

CONFIDENCE_THRESHOLD = 0.35   # minimum detection confidence
INFERENCE_SIZE = 640          # try 960 or 1280 if vehicles in your image are small
DISPLAY_MAX_WIDTH = 1280      # window is scaled down if the image is wider

# COCO class IDs we care about -> display names
VEHICLE_CLASSES = {
    2: "Car",
    3: "Motorcycle",
    5: "Bus",
    7: "Truck",
}

# ----------------------------------------------------------------------------
# REGIONS OF INTEREST (ROIs)  -- YOU MUST CALIBRATE THESE FOR YOUR IMAGE
# ----------------------------------------------------------------------------
# Each ROI is a list of (x, y) PIXEL coordinates in the ORIGINAL image
# (x = pixels from the left edge, y = pixels from the top edge).
# Use at least 3 points; 4-6 is typical. Points go around the polygon in order.
#
# The values below are only PLACEHOLDERS (simple rectangles for a 1280x720
# image). Run "python traffic_density.py --calibrate" to read real coordinates
# from your image, then replace these.
ROIS = {
    "North": [(400, 0), (743, 0), (743, 280), (400, 280)],
    "South": [(400, 440), (743, 440), (743, 720), (400, 720)],
    "East":  [(743, 280), (1142, 280), (1142, 440), (743, 440)],
    "West":  [(0, 280), (400, 280), (400, 440), (0, 440)],
}

# Color for each direction (BGR order, as OpenCV expects)
ROI_COLORS = {
    "North": (255, 160, 0),    # blue-ish
    "South": (0, 200, 0),      # green
    "East":  (0, 165, 255),    # orange
    "West":  (255, 0, 255),    # magenta
}
UNASSIGNED_COLOR = (200, 200, 200)   # vehicles outside every ROI

# ----------------------------------------------------------------------------
# DENSITY THRESHOLDS  (CrossFlow encoding -- do not change without also
# changing the FPGA side)
# ----------------------------------------------------------------------------
# (maximum count for this level, level name, 2-bit code)
DENSITY_LEVELS = [
    (2, "LOW",    0b00),
    (5, "MEDIUM", 0b01),
    (8, "HIGH",   0b10),
]
VERY_HIGH_LEVEL = ("VERY HIGH", 0b11)   # anything above the last threshold


# ============================================================================
# 1. IMAGE LOADING
# ============================================================================
def load_image(path=IMAGE_PATH):
    """Load the test image. Looks in the current folder, then next to this script.

    Raises FileNotFoundError if the file is missing, RuntimeError if unreadable.
    """
    script_dir = os.path.dirname(os.path.abspath(__file__))
    candidates = [path, os.path.join(script_dir, path)]

    for candidate in candidates:
        if os.path.isfile(candidate):
            image = cv2.imread(candidate)
            if image is None:
                raise RuntimeError(
                    f"'{candidate}' exists but OpenCV could not read it. "
                    "Is it a valid image file?"
                )
            return image

    raise FileNotFoundError(
        f"Image '{path}' not found. Place it in the folder you run the script "
        f"from ({os.getcwd()}) or next to the script ({script_dir})."
    )


# ============================================================================
# 2. MODEL LOADING + VEHICLE DETECTION
# ============================================================================
def load_model(model_path=MODEL_PATH):
    """Load the pretrained YOLOv8n model."""
    try:
        return YOLO(model_path)
    except Exception as exc:
        raise RuntimeError(f"Failed to load YOLO model '{model_path}': {exc}")


def detect_vehicles(model, image):
    """Detect vehicles in the image.

    Returns a list of dicts:
        {"class_id", "label", "confidence", "box": (x1, y1, x2, y2),
         "center": (cx, cy), "direction": None}
    'direction' is filled in later by assign_vehicles_to_rois().
    """
    results = model.predict(
        image,
        classes=list(VEHICLE_CLASSES.keys()),   # only cars, motorcycles, buses, trucks
        conf=CONFIDENCE_THRESHOLD,
        imgsz=INFERENCE_SIZE,
        verbose=False,
    )

    detections = []
    for box in results[0].boxes:
        class_id = int(box.cls[0])
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        detections.append({
            "class_id": class_id,
            "label": VEHICLE_CLASSES[class_id],
            "confidence": float(box.conf[0]),
            "box": (x1, y1, x2, y2),
            # Center point of the bounding box -- used for ROI assignment
            "center": ((x1 + x2) // 2, (y1 + y2) // 2),
            "direction": None,
        })
    return detections


# ============================================================================
# 3. ROI DEFINITION, VALIDATION AND DRAWING
# ============================================================================
def validate_rois(rois, image_shape):
    """Check that ROI polygons are usable. Prints warnings; raises on bad shapes."""
    height, width = image_shape[:2]
    for name, points in rois.items():
        if len(points) < 3:
            raise ValueError(f"ROI '{name}' needs at least 3 points.")
        outside = [p for p in points
                   if not (0 <= p[0] <= width and 0 <= p[1] <= height)]
        if outside:
            print(f"[WARNING] ROI '{name}' has points outside the image "
                  f"({width}x{height}): {outside}. Re-calibrate your ROIs.")


def roi_to_array(points):
    """Convert a list of (x, y) tuples to the NumPy format OpenCV expects."""
    return np.array(points, dtype=np.int32)


def draw_rois(frame, rois):
    """Draw each ROI as a semi-transparent filled polygon with its direction label."""
    scale = font_scale_for(frame)

    # Semi-transparent fill: draw on a copy, then blend with the original
    overlay = frame.copy()
    for name, points in rois.items():
        cv2.fillPoly(overlay, [roi_to_array(points)], ROI_COLORS[name])
    cv2.addWeighted(overlay, 0.20, frame, 0.80, 0, frame)

    for name, points in rois.items():
        polygon = roi_to_array(points)
        color = ROI_COLORS[name]

        # Polygon outline
        cv2.polylines(frame, [polygon], True, color, max(2, int(2 * scale)))

        # Direction label near the polygon's average (centroid-like) point
        cx, cy = polygon.mean(axis=0).astype(int)
        draw_text_with_background(frame, name.upper(), (cx - 30, cy),
                                  color, (0, 0, 0), 0.8 * scale)


# ============================================================================
# 4. VEHICLE-TO-ROI ASSIGNMENT
# ============================================================================
def assign_vehicles_to_rois(detections, rois):
    """Assign each vehicle to an ROI using the CENTER of its bounding box.

    A vehicle belongs to a ROI if its center lies inside (or on the edge of)
    the polygon. If ROIs overlap, the first matching ROI in the ROIS dict wins.
    Vehicles whose center is in no ROI keep direction = None.

    Returns a dict {direction: [detections]}.
    """
    assigned = {name: [] for name in rois}

    for det in detections:
        for name, points in rois.items():
            # pointPolygonTest returns >0 inside, 0 on edge, <0 outside
            inside = cv2.pointPolygonTest(
                roi_to_array(points),
                (float(det["center"][0]), float(det["center"][1])),
                False,
            )
            if inside >= 0:
                det["direction"] = name
                assigned[name].append(det)
                break   # one vehicle -> one ROI

    return assigned


# ============================================================================
# 5. DENSITY CALCULATION
# ============================================================================
def classify_density(count):
    """Convert a vehicle count to (level name, 2-bit code) using CrossFlow thresholds."""
    for max_count, name, code in DENSITY_LEVELS:
        if count <= max_count:
            return name, code
    return VERY_HIGH_LEVEL


def calculate_density(assigned):
    """Compute count, density level and 2-bit code for every direction.

    Returns:
        {"North": {"count": 3, "level": "MEDIUM", "code": 1, "bits": "2'b01"}, ...}
    This dictionary is the hand-off point for later modules (e.g. UART).
    """
    density = {}
    for name, vehicles in assigned.items():
        count = len(vehicles)
        level, code = classify_density(count)
        density[name] = {
            "count": count,
            "level": level,
            "code": code,                    # integer 0..3
            "bits": f"2'b{code:02b}",        # Verilog-style text, e.g. 2'b01
        }
    return density


# ============================================================================
# 6. RESULT DISPLAY
# ============================================================================
def font_scale_for(frame):
    """Scale text size with image width so it stays readable on big images."""
    return max(frame.shape[1] / 1280.0, 0.5)


def draw_text_with_background(frame, text, origin, bg_color, text_color, scale):
    """Draw text on a filled rectangle so it is readable on any background."""
    thickness = max(1, int(round(2 * scale)))
    (w, h), baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
    x, y = origin
    x = max(x, 0)
    y = max(y, h + baseline)            # keep the label inside the image
    cv2.rectangle(frame, (x, y - h - baseline), (x + w + 6, y + baseline // 2),
                  bg_color, -1)
    cv2.putText(frame, text, (x + 3, y - baseline // 2),
                cv2.FONT_HERSHEY_SIMPLEX, scale, text_color, thickness)


def draw_detections(frame, detections):
    """Draw each vehicle's bounding box, center point and 'Class 87%' label."""
    scale = font_scale_for(frame)
    for det in detections:
        x1, y1, x2, y2 = det["box"]
        color = ROI_COLORS.get(det["direction"], UNASSIGNED_COLOR)

        cv2.rectangle(frame, (x1, y1), (x2, y2), color, max(2, int(2 * scale)))
        cv2.circle(frame, det["center"], max(3, int(4 * scale)), (0, 0, 255), -1)

        label = f"{det['label']} {det['confidence'] * 100:.0f}%"
        draw_text_with_background(frame, label, (x1, y1), color, (0, 0, 0), 0.5 * scale)


def draw_results_panel(frame, density, total_detected, total_in_rois):
    """Draw the summary panel: count, level and 2-bit code per direction + totals."""
    scale = font_scale_for(frame) * 0.7
    thickness = max(1, int(round(2 * scale)))
    line_h = int(34 * scale)

    lines = [("CrossFlow Traffic Density", (255, 255, 255))]
    for name, info in density.items():
        text = f"{name}: {info['count']} | {info['level']} | {info['bits']}"
        lines.append((text, ROI_COLORS[name]))
    lines.append((f"Total vehicles in ROIs: {total_in_rois}", (255, 255, 255)))
    lines.append((f"Total detected in image: {total_detected}", (255, 255, 255)))

    # Size the panel to fit the widest line
    widths = [cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0]
              for t, _ in lines]
    panel_w = max(widths) + 30
    panel_h = line_h * len(lines) + 20

    # Dark background (slightly transparent)
    overlay = frame.copy()
    cv2.rectangle(overlay, (10, 10), (10 + panel_w, 10 + panel_h), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, frame)

    y = 10 + line_h
    for text, color in lines:
        cv2.putText(frame, text, (22, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, color, thickness)
        y += line_h


def print_summary(density, total_detected, total_in_rois):
    """Print the same results to the console (handy for debugging)."""
    print("\n=== CrossFlow Traffic Density Results ===")
    for name, info in density.items():
        print(f"{name:<6}: {info['count']:>2} vehicles | "
              f"{info['level']:<9} | {info['bits']}")
    print(f"Total in ROIs   : {total_in_rois}")
    print(f"Total detected  : {total_detected}")
    print("=========================================\n")


def show_results(frame):
    """Show the annotated image (scaled to fit the screen) until a key is pressed."""
    display = frame
    if frame.shape[1] > DISPLAY_MAX_WIDTH:
        ratio = DISPLAY_MAX_WIDTH / frame.shape[1]
        display = cv2.resize(frame, None, fx=ratio, fy=ratio,
                             interpolation=cv2.INTER_AREA)

    cv2.imshow(WINDOW_NAME, display)
    print("[INFO] Press any key in the image window to close it.")
    cv2.waitKey(0)
    cv2.destroyAllWindows()


# ============================================================================
# CALIBRATION HELPER
# ============================================================================
def run_calibration():
    """Show the image; every left-click prints the pixel coordinate (x, y)."""
    image = load_image()
    display = image.copy()
    scale = DISPLAY_MAX_WIDTH / image.shape[1] if image.shape[1] > DISPLAY_MAX_WIDTH else 1.0
    if scale != 1.0:
        display = cv2.resize(display, None, fx=scale, fy=scale,
                             interpolation=cv2.INTER_AREA)

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            # Convert back to ORIGINAL image coordinates if the view was scaled
            ox, oy = int(x / scale), int(y / scale)
            print(f"({ox}, {oy}),")
            cv2.circle(display, (x, y), 5, (0, 0, 255), -1)
            cv2.putText(display, f"{ox},{oy}", (x + 6, y - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow("CrossFlow - ROI Calibration", display)

    print("[CALIBRATION] Left-click polygon corners in order. "
          "Coordinates print below. Press 'q' to finish.")
    print(f"[CALIBRATION] Original image size: {image.shape[1]}x{image.shape[0]}")
    cv2.imshow("CrossFlow - ROI Calibration", display)
    cv2.setMouseCallback("CrossFlow - ROI Calibration", on_click)
    while True:
        if cv2.waitKey(20) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()


# ============================================================================
# MAIN
# ============================================================================
def main():
    if "--calibrate" in sys.argv:
        try:
            run_calibration()
        except (FileNotFoundError, RuntimeError) as err:
            print(f"[ERROR] {err}")
            sys.exit(1)
        return None

    # Load image and model, with clear error messages
    try:
        image = load_image()
        model = load_model()
        validate_rois(ROIS, image.shape)
    except (FileNotFoundError, RuntimeError, ValueError) as err:
        print(f"[ERROR] {err}")
        sys.exit(1)

    # Detect -> assign -> count -> classify
    detections = detect_vehicles(model, image)
    print("\n===== VEHICLE CENTRE COORDINATES =====")
    for i, det in enumerate(detections):
        print(f"Vehicle {i+1}: {det['center']}")

    assigned = assign_vehicles_to_rois(detections, ROIS)
    density = calculate_density(assigned)

    total_detected = len(detections)
    total_in_rois = sum(info["count"] for info in density.values())

    # Draw everything on a copy so the original image stays untouched
    annotated = image.copy()
    draw_rois(annotated, ROIS)
    draw_detections(annotated, detections)
    draw_results_panel(annotated, density, total_detected, total_in_rois)

    print_summary(density, total_detected, total_in_rois)

    if OUTPUT_IMAGE_PATH:
        cv2.imwrite(OUTPUT_IMAGE_PATH, annotated)
        print(f"[INFO] Annotated image saved to {OUTPUT_IMAGE_PATH}")

    show_results(annotated)

    # Returned so a later module (e.g. UART) can import and reuse the result:
    # {"North": {"count": .., "level": .., "code": 0..3, "bits": "2'b.."}, ...}
    return density


if __name__ == "__main__":
    main()

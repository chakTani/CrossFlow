"""
CrossFlow - An FPGA-Based Adaptive Traffic Intersection Management System
Module: vehicle_detection.py

Purpose:
    Real-time vehicle detection from a laptop webcam using the pretrained
    YOLOv8n model. Detected vehicles are outlined with bounding boxes, labelled
    with class name + confidence, and counted on screen.

Scope (for now):
    - Detection + on-screen vehicle count only.
    - NO traffic density estimation yet.
    - NO UART communication yet.

Controls:
    Press 'q' in the video window to quit.
"""

import sys

import cv2
from ultralytics import YOLO

# ----------------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------------
WINDOW_NAME = "CrossFlow - Vehicle Detection"
MODEL_PATH = "yolov8n.pt"      # Downloaded automatically on first run
CAMERA_INDEX = 0               # 0 = default laptop webcam
CONFIDENCE_THRESHOLD = 0.40    # Ignore detections below 40% confidence

# COCO class IDs we care about -> display names
VEHICLE_CLASSES = {
    2: "Car",
    3: "Motorcycle",
    5: "Bus",
    7: "Truck",
}

# One BGR color per vehicle class (OpenCV uses BGR, not RGB)
CLASS_COLORS = {
    2: (0, 255, 0),      # Car        - green
    3: (255, 0, 255),    # Motorcycle - magenta
    5: (0, 165, 255),    # Bus        - orange
    7: (255, 0, 0),      # Truck      - blue
}


# ----------------------------------------------------------------------------
# Webcam
# ----------------------------------------------------------------------------
def open_webcam(camera_index=CAMERA_INDEX):
    """Open the webcam and return a cv2.VideoCapture object.

    Raises RuntimeError if the camera cannot be opened.
    """
    # On Windows, the DirectShow backend (CAP_DSHOW) is usually the most
    # reliable and opens faster. If it fails, fall back to OpenCV's default.
    cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(camera_index)

    if not cap.isOpened():
        cap.release()
        raise RuntimeError(
            f"Could not open webcam (index {camera_index}). "
            "Check that it is connected, not used by another app, and that "
            "Windows camera privacy settings allow desktop apps to use it."
        )
    return cap


# ----------------------------------------------------------------------------
# Model
# ----------------------------------------------------------------------------
def load_model(model_path=MODEL_PATH):
    """Load the pretrained YOLOv8n model."""
    try:
        return YOLO(model_path)
    except Exception as exc:
        raise RuntimeError(f"Failed to load YOLO model '{model_path}': {exc}")


# ----------------------------------------------------------------------------
# Detection
# ----------------------------------------------------------------------------
def detect_vehicles(model, frame):
    """Run YOLO on one frame and return a list of vehicle detections.

    Each detection is a dict:
        {"class_id": int, "label": str, "confidence": float,
         "box": (x1, y1, x2, y2)}
    """
    # 'classes' tells YOLO to only report cars, motorcycles, buses and trucks.
    results = model.predict(
        frame,
        classes=list(VEHICLE_CLASSES.keys()),
        conf=CONFIDENCE_THRESHOLD,
        verbose=False,          # keep the console clean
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
        })
    return detections


# ----------------------------------------------------------------------------
# Drawing
# ----------------------------------------------------------------------------
def draw_detections(frame, detections):
    """Draw a bounding box and a 'Class 87%' label for every detection."""
    for det in detections:
        x1, y1, x2, y2 = det["box"]
        color = CLASS_COLORS[det["class_id"]]

        # Bounding box
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

        # Label text, e.g. "Car 87%"
        text = f"{det['label']} {det['confidence'] * 100:.0f}%"
        (text_w, text_h), baseline = cv2.getTextSize(
            text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
        )

        # Filled rectangle behind the text so it stays readable.
        # If the box is at the very top of the frame, put the label inside it.
        label_top = max(y1 - text_h - baseline - 4, 0)
        cv2.rectangle(frame, (x1, label_top),
                      (x1 + text_w + 6, label_top + text_h + baseline + 4),
                      color, -1)
        cv2.putText(frame, text, (x1 + 3, label_top + text_h + 1),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)


def draw_vehicle_count(frame, count):
    """Show the total number of detected vehicles in the top-left corner."""
    text = f"Total Vehicles: {count}"
    cv2.rectangle(frame, (10, 10), (260, 45), (0, 0, 0), -1)
    cv2.putText(frame, text, (18, 35),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)


# ----------------------------------------------------------------------------
# Main loop
# ----------------------------------------------------------------------------
def main():
    # Step 1: open the webcam and load the model (with error handling)
    try:
        cap = open_webcam()
        model = load_model()
    except RuntimeError as err:
        print(f"[ERROR] {err}")
        sys.exit(1)

    print("[INFO] CrossFlow vehicle detection started. Press 'q' to quit.")

    try:
        while True:
            # Step 2: grab a frame
            success, frame = cap.read()
            if not success:
                print("[ERROR] Failed to read a frame from the webcam.")
                break

            # Step 3: detect vehicles
            detections = detect_vehicles(model, frame)

            # Step 4: draw results on the frame
            draw_detections(frame, detections)
            draw_vehicle_count(frame, len(detections))

            # Step 5: show the frame
            cv2.imshow(WINDOW_NAME, frame)

            # Step 6: quit on 'q'
            if cv2.waitKey(1) & 0xFF == ord("q"):
                print("[INFO] 'q' pressed. Shutting down.")
                break
    except KeyboardInterrupt:
        print("[INFO] Interrupted by user.")
    finally:
        # Always release the webcam and close windows, even after an error
        cap.release()
        cv2.destroyAllWindows()
        print("[INFO] Webcam released. Goodbye.")


if __name__ == "__main__":
    main()

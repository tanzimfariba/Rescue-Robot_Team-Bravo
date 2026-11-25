"""Laptop-side HAZMAT sign detector for the URRT rover dashboard.

The dashboard sends JPEG frames from its existing ESP32-S3-CAM image element.
This avoids opening a second MJPEG connection to the ESP32.
"""
from __future__ import annotations

import threading
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from flask import Flask, jsonify, request
from ultralytics import YOLO

BASE_DIR = Path(__file__).resolve().parent
MODEL_PATH = BASE_DIR / "best.pt"
CONFIDENCE = 0.35
IMAGE_SIZE = 640
INFERENCE_INTERVAL = 0.20

if not MODEL_PATH.exists():
    raise FileNotFoundError(
        f"Model not found: {MODEL_PATH}\n"
        "Keep best.pt in the same folder as hazmat_detector.py."
    )

DEVICE = 0 if torch.cuda.is_available() else "cpu"
print(f"Loading HAZMAT model: {MODEL_PATH}")
print(f"Inference device: {'CUDA GPU' if DEVICE == 0 else 'CPU'}")
model = YOLO(str(MODEL_PATH))
print("HAZMAT model loaded.")

app = Flask(__name__)
state_lock = threading.Lock()
frame_lock = threading.Lock()
latest_frame = None
latest_frame_received = 0.0
state = {
    "camera_host": "",
    "status": "waiting",
    "error": "",
    "detections": [],
    "frame_width": 0,
    "frame_height": 0,
    "updated_at": None,
}


def inference_worker() -> None:
    global latest_frame
    last_inference = 0.0

    while True:
        now = time.time()
        frame = None
        received_at = 0.0
        with frame_lock:
            if latest_frame is not None and now - last_inference >= INFERENCE_INTERVAL:
                frame = latest_frame.copy()
                received_at = latest_frame_received

        if frame is None:
            time.sleep(0.02)
            continue

        last_inference = now
        try:
            height, width = frame.shape[:2]
            prediction = model.predict(
                source=frame,
                imgsz=IMAGE_SIZE,
                conf=CONFIDENCE,
                device=DEVICE,
                verbose=False,
                max_det=30,
            )[0]

            found = []
            if prediction.boxes is not None:
                for box in prediction.boxes:
                    x1, y1, x2, y2 = box.xyxy[0].detach().cpu().tolist()
                    class_id = int(box.cls[0].detach().cpu().item())
                    confidence = float(box.conf[0].detach().cpu().item())
                    name = model.names.get(class_id, str(class_id))
                    found.append({
                        "name": str(name),
                        "confidence": round(confidence, 4),
                        "x1": max(0.0, min(1.0, x1 / width)),
                        "y1": max(0.0, min(1.0, y1 / height)),
                        "x2": max(0.0, min(1.0, x2 / width)),
                        "y2": max(0.0, min(1.0, y2 / height)),
                    })

            found.sort(key=lambda item: item["confidence"], reverse=True)
            with state_lock:
                state["status"] = "connected"
                state["error"] = ""
                state["detections"] = found
                state["frame_width"] = width
                state["frame_height"] = height
                state["updated_at"] = received_at or time.time()
        except Exception as exc:
            message = str(exc) or exc.__class__.__name__
            with state_lock:
                state["status"] = "error"
                state["error"] = f"YOLO inference failed: {message}"
            print(f"HAZMAT inference error: {message}")


@app.after_request
def add_cors_headers(response):
    response.headers["Access-Control-Allow-Origin"] = "*"
    response.headers["Access-Control-Allow-Headers"] = "Content-Type"
    response.headers["Access-Control-Allow-Methods"] = "GET, POST, OPTIONS"
    return response


@app.route("/frame", methods=["POST", "OPTIONS"])
def receive_frame():
    global latest_frame, latest_frame_received

    if request.method == "OPTIONS":
        return ("", 204)

    if not request.data:
        return jsonify({"ok": False, "error": "Empty frame"}), 400

    encoded = np.frombuffer(request.data, dtype=np.uint8)
    frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    if frame is None:
        return jsonify({"ok": False, "error": "Invalid JPEG frame"}), 400

    with frame_lock:
        latest_frame = frame
        latest_frame_received = time.time()

    with state_lock:
        state["status"] = "receiving"
        state["error"] = ""
        state["frame_width"] = int(frame.shape[1])
        state["frame_height"] = int(frame.shape[0])

    return jsonify({"ok": True}), 200


@app.route("/detections", methods=["GET", "OPTIONS"])
def get_detections():
    if request.method == "OPTIONS":
        return ("", 204)

    camera = request.args.get("camera", "").strip()
    with state_lock:
        if camera:
            state["camera_host"] = camera
        snapshot = dict(state)

    # If frames stop arriving, show a useful status instead of stale detections.
    with frame_lock:
        last_frame = latest_frame_received
    if last_frame and time.time() - last_frame > 3.0:
        snapshot["status"] = "waiting"
        snapshot["error"] = "Waiting for dashboard camera frames..."
        snapshot["detections"] = []

    return jsonify(snapshot)


if __name__ == "__main__":
    threading.Thread(target=inference_worker, daemon=True).start()
    print("\nHAZMAT detector API: http://127.0.0.1:5000")
    print("Waiting for camera frames from the rover dashboard.")
    print("Keep this window open while using the dashboard.\n")
    app.run(host="127.0.0.1", port=5000, threaded=True, use_reloader=False)

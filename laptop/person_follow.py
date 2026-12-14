#!/usr/bin/env python3
"""
person_follow.py - laptop brain for the Human Following Robot.

What it does:
  1. Connects to the car's video stream  (http://192.168.4.1:81/stream)
  2. Detects a person with YOLO (ultralytics, yolov8n - small and fast)
  3. Decides: person left -> turn left, right -> turn right,
     centre + far -> forward, centre + close -> stop, too close -> back
  4. Sends drive commands to the car  (http://192.168.4.1/cmd?d=F&s=200)
  The car itself still blocks unsafe moves with its ultrasonic sensors,
  and stops on its own if this script closes or WiFi drops.

Before running:
  - Join the laptop to the car's WiFi hotspot "HumanFollowingRobot"
  - pip install ultralytics opencv-python requests
  - First run downloads the yolov8n weights (~6 MB, needs internet once,
    so do the first run BEFORE joining the car hotspot)

Keys in the video window:  q = quit (car stops)   space = stop now
"""

import argparse
import time

import cv2
import requests
from ultralytics import YOLO

CAR = "http://192.168.4.1"
# Stream lives on port 81 (its own server on the car) so the endless
# video feed can never block drive commands on port 80.
STREAM_URL = "http://192.168.4.1:81/stream"
# Simulator mode (car away / demo without hardware):
#   py person_follow.py --car http://127.0.0.1:8080 \
#       --stream http://127.0.0.1:8080/stream

# ---- tuning (adjust after first real test) ----
CENTRE_ZONE = 0.18     # person centre within +-18% of frame centre = centred
TURN_ZONE = 0.35       # beyond +-35% the person is at the frame edge:
                       # turn in place; between zones, arc (G/H) so the
                       # car keeps moving forward while correcting
CLOSE_FRAC = 0.75      # person taller than 75% of frame = too close, back up
STOP_FRAC = 0.55       # taller than 55% = at following distance, stop
FAR_FRAC = 0.30        # shorter than 30% = far, drive faster
SPEED_SLOW = 170       # PWM 0..255 (motors are weak ~2V: keep speeds high)
SPEED_FAST = 255
SPEED_TURN = 220
CMD_EVERY = 0.15       # seconds between commands (car watchdog is 0.6s)


def send(cmd: str, speed: int) -> None:
    try:
        requests.get(f"{CAR}/cmd", params={"d": cmd, "s": speed}, timeout=0.4)
    except requests.RequestException:
        print("!! command failed - is the laptop on the car hotspot?")


def decide(cx: float, height_frac: float) -> tuple[str, int]:
    """cx: person centre x as 0..1 of frame width. Returns (command, speed)."""
    offset = cx - 0.5
    if height_frac > CLOSE_FRAC:
        return "B", SPEED_SLOW            # too close: back away
    if offset < -TURN_ZONE:
        return "L", SPEED_TURN            # frame edge: turn in place
    if offset > TURN_ZONE:
        return "R", SPEED_TURN
    if height_frac > STOP_FRAC and abs(offset) <= CENTRE_ZONE:
        return "S", 0                     # centred, good distance: stop
    speed = SPEED_FAST if height_frac < FAR_FRAC else SPEED_SLOW
    if offset < -CENTRE_ZONE:
        return "G", speed                 # arc forward-left (keeps moving)
    if offset > CENTRE_ZONE:
        return "H", speed                 # arc forward-right
    return "F", speed                     # centred, far: follow


_clahe = None


def enhance(frame):
    """Brighten a dark frame for detection: gamma lift + CLAHE contrast
    on the lightness channel. Display still shows the original frame."""
    global _clahe
    import numpy as np
    gamma = np.array([((i / 255.0) ** 0.55) * 255 for i in range(256)],
                     dtype="uint8")
    bright = cv2.LUT(frame, gamma)
    lab = cv2.cvtColor(bright, cv2.COLOR_BGR2LAB)
    if _clahe is None:
        _clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    lab[:, :, 0] = _clahe.apply(lab[:, :, 0])
    return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


def main() -> None:
    global CAR, STREAM_URL
    ap = argparse.ArgumentParser(description="Human Following Robot - laptop brain")
    ap.add_argument("--car", default=CAR, help="car base URL (or simulator)")
    ap.add_argument("--stream", default=STREAM_URL, help="MJPEG stream URL")
    ap.add_argument("--search", action="store_true",
                    help="slowly turn to search when the person is lost "
                         "(needs left/right pairing; default: wait still)")
    ap.add_argument("--conf", type=float, default=0.45,
                    help="YOLO confidence threshold (try 0.3 in the dark)")
    ap.add_argument("--model", default="yolov8n.pt",
                    help="YOLO weights: yolov8n.pt fast, yolov8s.pt "
                         "more accurate in poor light (slower)")
    ap.add_argument("--enhance", action="store_true",
                    help="brighten dark frames (gamma + CLAHE) before "
                         "detection")
    args = ap.parse_args()
    CAR, STREAM_URL = args.car.rstrip("/"), args.stream
    model = YOLO(args.model)
    cap = cv2.VideoCapture(STREAM_URL)
    if not cap.isOpened():
        print(f"Cannot open {STREAM_URL}")
        print("Check: car powered on, laptop joined to 'HumanFollowingRobot' WiFi.")
        return

    print("Following started. Press q in the video window to stop.")
    last_cmd_time = 0.0
    lost_since = None
    stable_cmd, pending_cmd, pending_count = "S", None, 0
    fps, fps_count, fps_since = 0.0, 0, time.time()

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Stream lost, retrying...")
            time.sleep(0.5)
            cap.release()
            cap = cv2.VideoCapture(STREAM_URL)
            continue

        h, w = frame.shape[:2]
        detect_frame = enhance(frame) if args.enhance else frame
        results = model(detect_frame, classes=[0], conf=args.conf,
                        verbose=False)[0]

        best = None  # largest person box wins (closest person)
        for box in results.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            area = (x2 - x1) * (y2 - y1)
            if best is None or area > best[0]:
                best = (area, x1, y1, x2, y2)

        now = time.time()
        if best is not None:
            _, x1, y1, x2, y2 = best
            cx = ((x1 + x2) / 2) / w
            height_frac = (y2 - y1) / h
            cmd, speed = decide(cx, height_frac)
            lost_since = None
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            cv2.putText(frame, f"{cmd} {speed}", (int(x1), int(y1) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        else:
            if lost_since is None:
                lost_since = now
            if args.search and now - lost_since > 3.0:
                cmd, speed = "L", SPEED_TURN   # slow search turn
                cv2.putText(frame, "searching...", (20, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 165, 255), 2)
            else:
                # No person: stop and wait (do not wander).
                cmd, speed = "S", 0
                cv2.putText(frame, "no person", (20, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        # Smoothing: a new direction must repeat once before it replaces
        # the current one, so single-frame detection jitter cannot jerk
        # the car. Stop/back always apply immediately (safety first).
        if cmd in ("S", "B") or cmd == stable_cmd:
            stable_cmd, pending_cmd, pending_count = cmd, None, 0
        elif cmd == pending_cmd:
            pending_count += 1
            if pending_count >= 1:
                stable_cmd, pending_cmd, pending_count = cmd, None, 0
            else:
                cmd, speed = stable_cmd, SPEED_SLOW if stable_cmd != "S" else 0
        else:
            pending_cmd, pending_count = cmd, 0
            cmd, speed = stable_cmd, SPEED_SLOW if stable_cmd != "S" else 0
        fps_count += 1
        if now - fps_since >= 1.0:
            fps, fps_count, fps_since = fps_count / (now - fps_since), 0, now
        cv2.putText(frame, f"{fps:.0f} fps", (20, h - 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        if now - last_cmd_time >= CMD_EVERY:
            send(cmd, speed)
            last_cmd_time = now

        cv2.imshow("Human Following Robot", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord(" "):
            send("S", 0)

    send("S", 0)
    cap.release()
    cv2.destroyAllWindows()
    print("Stopped.")


if __name__ == "__main__":
    main()

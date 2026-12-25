#!/usr/bin/env python3
# person_follow.py — laptop YOLO brain: detects the person, decides drive commands, sends them to the car.
"""
person_follow.py - laptop brain for the Human Following Robot.

What it does:
  1. Connects to the car's video stream  (http://192.168.4.1:81/stream)
  2. Detects a person with YOLO (ultralytics, yolov8n - small and fast)
  3. Decides: person left -> strafe left, right -> strafe right
     (diagonal mecanum pairing, proven 20 Dec 2026; no turn-in-place),
     centre + far -> forward, centre + close -> stop, too close -> back
  4. Sends drive commands to the car  (http://192.168.4.1/cmd?d=F&s=150)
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
import concurrent.futures
import logging
import socket
import json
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
                       # strafe sideways; between zones, diagonal (G/H)
                       # so the car keeps moving forward while correcting
CLOSE_FRAC = 0.95      # low camera: box fills frame early; only near-full = too close
STOP_FRAC = 0.80       # taller than 80% = at following distance, stop (car stays near)
FAR_FRAC = 0.45        # shorter than 45% = far, drive faster
logging.basicConfig(level=logging.INFO,
                    format="%(asctime)s | %(levelname)-5s | %(name)s | %(message)s",
                    datefmt="%H:%M:%S")
log = logging.getLogger("follow")

# Slow range (Ahmad, 24 Dec 2026): fps is low, so a fast car leaves
# the frame before the laptop processes the next one. 100-150 band.
SPEED_SLOW = 90       # PWM 0..255
SPEED_FAST = 120
SPEED_TURN = 110
SPEED_TURN_SLOW = 80  # turn speed just outside the centre zone
# Sensors are NOT trusted until fixed (Ahmad, 24 Dec 2026): readings
# are noise/dead, so decisions use camera box height only. Flip to
# True once sensors prove out on battery power.
USE_SENSORS = False
CMD_EVERY = 0.15       # seconds between commands (car watchdog is 0.6s)


def send(cmd: str, speed: int) -> None:
    try:
        requests.get(f"{CAR}/cmd", params={"d": cmd, "s": speed}, timeout=0.4)
    except requests.RequestException:
        log.warning("command failed - is the laptop on the car hotspot?")


# Following distances from the real front ultrasonic sensor (cm).
# Used whenever /status answers; box height is only the fallback.
DIST_TOO_CLOSE = 30     # back away
DIST_STOP = 55          # at following distance: stop
DIST_FAST = 110         # beyond this: drive fast
FRONT_BLOCK_CM = 18     # sensor this close + person far = obstacle


def post_snapshot(frame, label):
    """Upload snapshot JPEG to the car so the dashboard can show it."""
    try:
        import cv2
        ok, buf = cv2.imencode(".jpg", frame,
                               [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            requests.post(f"{CAR}/snapshot_upload", data=buf.tobytes(),
                          headers={"Content-Type": "image/jpeg"},
                          timeout=2)
    except Exception:
        pass


def post_event(msg):
    """Send an event to the dashboard event log (best effort)."""
    try:
        requests.get(f"{CAR}/event", params={"m": msg}, timeout=0.5)
    except Exception:
        pass


def decide(cx: float, height_frac: float,
           dist_cm: float | None = None,
           sensors: dict | None = None) -> tuple[str, int]:
    cmd, speed, _ = decide_explain(cx, height_frac, dist_cm, sensors)
    return cmd, speed


def decide_explain(cx: float, height_frac: float,
                   dist_cm: float | None = None,
                   sensors: dict | None = None) -> tuple[str, int, str]:
    """cx: person centre x as 0..1 of frame width. Returns (command, speed).

    dist_cm: real front-sensor distance when available (preferred);
    otherwise distance is estimated from box height (tall = close)."""
    offset = cx - 0.5
    have_dist = dist_cm is not None and dist_cm < 400
    # --- sensor/camera fusion ---
    # The front sensor measures WHATEVER is in front of it, not
    # necessarily the person: a box below the camera's view, a table
    # leg, a pet. Cross-check against the camera's own distance
    # estimate from box height. If the sensor is far closer than the
    # person can be, something else is in the way: stop and steer
    # toward the freer side (left/right sensors), never reverse --
    # reversing assumes the PERSON is too close.
    if have_dist and dist_cm < 90:   # obstacle well before the person
        est_cm = 55.0 / max(height_frac, 0.05) * STOP_FRAC
        if dist_cm < 0.55 * est_cm and height_frac < 0.45:
            left = (sensors or {}).get("L", 999)
            right = (sensors or {}).get("R", 999)
            if dist_cm < 50:   # hysteresis: reverse well clear, no oscillation
                # Nose against the obstacle: reverse out automatically
                # (arc toward the freer side) instead of sitting in
                # the safety block forever.
                if left > right + 15:
                    return "E", SPEED_SLOW, "blocked ahead, reversing out left"
                if right > left + 15:
                    return "Q", SPEED_SLOW, "blocked ahead, reversing out right"
                return "B", SPEED_SLOW, "blocked ahead, reversing out"
            if left > right + 20:
                return "G", SPEED_SLOW, "obstacle ahead, diagonal left"
            if right > left + 20:
                return "H", SPEED_SLOW, "obstacle ahead, diagonal right"
            return "S", 0, "obstacle ahead, both sides tight"
    # Too close: back away. If the person is off-centre, reverse in
    # an arc that rotates the nose TOWARD them: the rear swings the
    # opposite way, so person-left needs E (rear-right) and
    # person-right needs Q (rear-left). Verified in the simulator:
    # person 30 deg left, E brings the offset to ~2 deg in 1 s,
    # Q rotates the heading away from them.
    if have_dist and dist_cm < DIST_TOO_CLOSE:
        if offset < -CENTRE_ZONE:
            return "E", SPEED_SLOW, "too close, reversing left"
        if offset > CENTRE_ZONE:
            return "Q", SPEED_SLOW, "too close, reversing right"
        return "B", SPEED_SLOW, "person too close (sensor)"
    if not have_dist and height_frac > CLOSE_FRAC:
        if offset < -CENTRE_ZONE:
            return "E", SPEED_SLOW, "too close, reversing left"
        if offset > CENTRE_ZONE:
            return "Q", SPEED_SLOW, "too close, reversing right"
        return "B", SPEED_SLOW, "person too close (camera)"
    at_distance = (dist_cm <= DIST_STOP) if have_dist \
        else (height_frac > STOP_FRAC)
    if at_distance and abs(offset) > CENTRE_ZONE:
        # Near + off-centre: strafe sideways toward the person
        # (mecanum pairing) instead of stopping or driving into them.
        if offset < 0:
            return "L", SPEED_SLOW, "near, strafing left"
        return "R", SPEED_SLOW, "near, strafing right"
    if abs(offset) > TURN_ZONE:
        # Proportional: the closer the person is to the centre zone,
        # the slower the turn, so the car does not overshoot and sweep
        # the person out of the opposite side of the frame.
        frac = min((abs(offset) - TURN_ZONE) / (0.5 - TURN_ZONE), 1.0)
        speed = int(SPEED_TURN_SLOW + frac * (SPEED_TURN - SPEED_TURN_SLOW))
        side = "L" if offset < 0 else "R"
        return side, speed, f"person at {'left' if offset < 0 else 'right'} edge, strafing"
    if at_distance and abs(offset) <= CENTRE_ZONE:
        return "S", 0, "at following distance"
    far = (dist_cm > DIST_FAST) if have_dist else (height_frac < FAR_FRAC)
    speed = SPEED_FAST if far else SPEED_SLOW
    if offset < -CENTRE_ZONE:
        return "G", speed, "diagonal forward-left"
    if offset > CENTRE_ZONE:
        return "H", speed, "diagonal forward-right"
    return "F", speed, "following"


# COCO classes treated as obstacles when they block the drive corridor.
COCO_NAMES = {0: "person", 39: "bottle", 41: "cup", 56: "chair",
              57: "couch", 58: "plant", 60: "table", 62: "tv",
              63: "laptop", 64: "mouse", 66: "keyboard", 67: "phone",
              73: "book", 74: "clock", 75: "vase", 76: "scissors"}

OBSTACLE_CLASSES = {56: "chair", 57: "couch", 58: "plant", 60: "table",
                    62: "tv", 63: "laptop", 64: "mouse", 67: "phone",
                    73: "book", 74: "clock", 75: "vase"}


def visibility_score(gray) -> float:
    """Fog/visibility estimate from a grayscale frame (numpy array).
    Fog and haze destroy local contrast, so gradient energy collapses.
    Returns mean squared gradient; low = foggy/blurry/dark-flat.
    Calibrate FOG_THRESHOLD against your own room footage."""
    import numpy as np
    g = gray.astype("float32")
    dx = float((np.diff(g, axis=1) ** 2).mean())
    dy = float((np.diff(g, axis=0) ** 2).mean())
    # Weaker direction wins: motion blur destroys gradients along the
    # motion axis but preserves the perpendicular ones, so a sum
    # would call a smeared frame sharp.
    return float(2 * dx * dy / (dx + dy + 1e-6))


FOG_THRESHOLD = 120.0   # legacy blur threshold (see fog_index)
FOG_SPEED_CAP = 120


def fog_index(frame_bgr) -> float:
    """Fog-specific score, 0..1. Blur alone is NOT fog: motion blur,
    dirty lens and defocus also destroy gradients. Fog uniquely
    (a) raises the dark channel -- darkest colour channel per pixel
    gets bright because scattered light adds a white veil (He et al.
    dark-channel prior), and (b) washes out colour saturation.
    Plain blur preserves both, so it scores low here."""
    import numpy as np
    f = frame_bgr.astype("float32") / 255.0
    dark_channel = f.min(axis=2).mean()          # veil brightness
    mx, mn = f.max(axis=2), f.min(axis=2)
    saturation = ((mx - mn) / (mx + 1e-6)).mean()
    return float(dark_channel * (1.0 - saturation))


FOG_INDEX_THRESHOLD = 0.32   # calibrate on your own footage


def classify_visibility(frame_bgr, gray) -> str:
    """'fog' | 'blur' | 'clear'. Only fog caps speed; blur is a
    lens/motion warning, not a weather reaction."""
    if fog_index(frame_bgr) > FOG_INDEX_THRESHOLD:
        return "fog"
    if visibility_score(gray) < FOG_THRESHOLD:
        return "blur"
    return "clear"


def shake_score(prev_gray, gray) -> float:
    """Bad-road proxy: mean absolute frame difference. Violent,
    sustained shake = rough surface (or someone kicked the car).
    Reaction is the same either way: slow down."""
    import numpy as np
    if prev_gray is None or prev_gray.shape != gray.shape:
        return 0.0
    return float(np.abs(gray.astype("int16") -
                        prev_gray.astype("int16")).mean())


SHAKE_THRESHOLD = 28.0
SHAKE_SPEED_CAP = 115


def pothole_reaction(boxes, sensors=None):
    """boxes: normalised (x1,y1,x2,y2) pothole detections.
    Returns (action, reason): 'stop' if a pothole fills the drive
    corridor low in frame (immediately ahead), 'arc-left/right'
    toward the side without the pothole, 'slow' if one is ahead
    but distant, None if clear. Specialist-model merge pattern:
    the person model drives, hazard models veto/steer."""
    corridor = [b for b in boxes
                if 0.3 < (b[0] + b[2]) / 2 < 0.7 and b[3] > 0.55]
    if not corridor:
        return None, ""
    worst = max(corridor, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
    cx = (worst[0] + worst[2]) / 2
    if worst[3] > 0.9 and (worst[2] - worst[0]) > 0.35:
        return "stop", "pothole immediately ahead"
    left_free = (sensors or {}).get("L", 999)
    right_free = (sensors or {}).get("R", 999)
    # Steer away from the pothole AND toward the side the ultrasonic
    # sensors say is freer; if the escape side is blocked, take the
    # other side rather than steering into a wall.
    if cx < 0.45:
        if right_free < 35 and left_free > right_free:
            return "arc-left", "pothole left but right blocked, going left"
        return "arc-right", "pothole left, steering right"
    if cx > 0.55:
        if left_free < 35 and right_free > left_free:
            return "arc-right", "pothole right but left blocked, going right"
        return "arc-left", "pothole right, steering left"
    if left_free > right_free + 25:
        return "arc-left", "pothole centre, left side freer"
    if right_free > left_free + 25:
        return "arc-right", "pothole centre, right side freer"
    return "slow", "pothole ahead, both sides tight, slowing"


def image_quality(frame_bgr, gray, shake=0.0):
    """Classify image degradation. Each cause has a distinct
    signature and a distinct correct reaction:
      fog          white veil: dark channel up, saturation down
                   -> slow down, trust ultrasonic
      low_light    mean brightness low + sensor grain (high-freq
                   noise in flat areas) -> slow + enhance
      motion_blur  blur WITH high frame-to-frame shake, directional
                   -> slow down (rough surface / fast turn)
      dirty_lens   blur that is LOCALISED: one region much softer
                   than the rest, persistent -> warn, clean lens
      out_of_focus uniform blur, no shake, colours intact
                   -> warn only, no speed change
      clear        none of the above
    Returns (state, metrics dict)."""
    import numpy as np
    g = gray.astype("float32")
    brightness = float(g.mean())
    # Grain: high-frequency energy relative to overall contrast.
    lap = np.abs(np.diff(g, axis=0)).mean() + np.abs(np.diff(g, axis=1)).mean()
    noise = float(lap / (g.std() + 1e-6))
    # Localised softness: split into 3x3 tiles, compare sharpest/softest.
    h, w = g.shape
    tiles = []
    for i in range(3):
        for j in range(3):
            t = g[i*h//3:(i+1)*h//3, j*w//3:(j+1)*w//3]
            tiles.append(float(np.abs(np.diff(t, axis=1)).mean()))
    tiles = np.array(tiles)
    local_ratio = float(tiles.min() / (tiles.max() + 1e-6))
    sharp = visibility_score(gray)
    m = {"brightness": brightness, "noise": noise, "sharp": sharp,
         "local_ratio": local_ratio}
    # FOG DISABLED (Ahmad, 17 Dec 2026): thresholds uncalibrated and
    # false-triggered on bright walls; re-enable after calibrating
    # on real fog footage. Kept for reference:
    # f = frame_bgr.astype("float32") / 255.0
    # mx, mn = f.max(axis=2), f.min(axis=2)
    # saturation = float(((mx - mn) / (mx + 1e-6)).mean())
    # contrast = float(g.std())
    # if (fog_index(frame_bgr) > FOG_INDEX_THRESHOLD
    #         and saturation < 0.28 and contrast < 48):
    #     return "fog", m
    if brightness < 55 and noise > 0.55:
        return "low_light", m
    return "clear", m   # blur causes decided by QualityMonitor


class QualityMonitor:
    """Self-calibrating blur detection. Absolute sharpness thresholds
    do not transfer between scenes (a high-contrast room looks sharp
    even blurred), so blur = sharpness collapsed below 45% of the
    best this camera has seen recently. Fog/low-light are absolute
    (veil/brightness), blur causes are separated by shake and by
    whether softness is localised (dirty lens) or uniform (focus)."""
    def __init__(self):
        self.baseline = None
    def update(self, frame_bgr, gray, shake=0.0):
        state, m = image_quality(frame_bgr, gray, shake)
        sharp = m["sharp"]
        if self.baseline is None or sharp > self.baseline:
            self.baseline = sharp
        else:
            self.baseline *= 0.999     # slow decay, scene can change
        blurred = (self.baseline > 0 and
                   sharp < 0.45 * self.baseline)
        if state in ("fog", "low_light"):
            return state, m
        if blurred and shake > SHAKE_THRESHOLD:
            return "motion_blur", m
        if blurred and m["local_ratio"] < 0.35:
            return "dirty_lens", m
        if blurred:
            return "out_of_focus", m
        return "clear", m


# Speed caps per state; None = warn only, do not slow the car.
QUALITY_SPEED_CAPS = {"fog": FOG_SPEED_CAP, "low_light": 180,
                      "motion_blur": SHAKE_SPEED_CAP,
                      "dirty_lens": None, "out_of_focus": None,
                      "clear": None}
QUALITY_LABELS = {
    "fog": "FOG - slowing, trusting sensors",
    "low_light": "LOW LIGHT - slowing, use --enhance",
    "motion_blur": "MOTION BLUR - rough/fast, slowing",
    "dirty_lens": "DIRTY LENS? localised smudge - clean lens",
    "out_of_focus": "OUT OF FOCUS? uniform blur",
}


class Ema:
    """Exponential moving average: smooths jittery detection centres.
    Standard in tracking pipelines (lightweight Kalman substitute)."""
    def __init__(self, alpha=0.45):
        self.alpha, self.value = alpha, None
    def update(self, x):
        self.value = x if self.value is None else \
            self.alpha * x + (1 - self.alpha) * self.value
        return self.value


class PdSteering:
    """PD turn controller: proportional to centre error, derivative
    term brakes the turn as the error shrinks (anti-overshoot)."""
    def __init__(self, kp=520.0, kd=260.0):
        self.kp, self.kd, self.prev = kp, kd, None
    def speed(self, offset, dt=0.1):
        deriv = 0.0 if self.prev is None else (offset - self.prev) / dt
        self.prev = offset
        out = self.kp * abs(offset) - self.kd * deriv * (1 if offset > 0 else -1)
        return int(max(SPEED_TURN_SLOW, min(SPEED_TURN, out)))


def histogram_distance(a, b):
    """Chi-square-ish distance between two normalised colour histograms
    (appearance fingerprint of the locked person's clothing)."""
    return sum((x - y) ** 2 / (x + y + 1e-9) for x, y in zip(a, b))


def lost_command(seconds_lost: float, last_offset: float | None,
                 search: bool = False) -> tuple[str, int, str]:
    """What to do when the person is not in frame.

    The car remembers which side the person was last seen on. For a
    short grace period it keeps turning gently toward that side --
    the usual case is the person slipped out of frame DURING a turn,
    so continuing the same turn brings them back. After the grace
    period it stops (or slow-searches if enabled) instead of spinning
    forever and losing its orientation completely."""
    if last_offset is not None and seconds_lost < 2.5:
        side = "L" if last_offset < 0 else "R"
        return side, SPEED_TURN_SLOW, "person lost, turning to last seen side"
    if search and seconds_lost > 3.0:
        return "L", SPEED_TURN_SLOW, "searching..."
    return "S", 0, "no person"


class StateServer:
    """Publishes detection state as JSON on port 8090. The dashboard
    draws boxes/HUD over the RAW stream in the browser, so no frame
    is ever re-encoded: ESP32 MJPEG -> browser, coordinates only
    from the laptop."""

    def __init__(self, port=8090):
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        self.state = {}
        self.lock = threading.Lock()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path != "/state":
                    self.send_response(404); self.end_headers(); return
                with outer.lock:
                    body = json.dumps(outer.state).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError,
                        ConnectionAbortedError):
                    pass

        class QuietServer(ThreadingHTTPServer):
            def handle_error(self, request, client_address):
                import sys
                exc = sys.exc_info()[1]
                if isinstance(exc, (ConnectionResetError,
                                    ConnectionAbortedError,
                                    BrokenPipeError)):
                    return
                super().handle_error(request, client_address)
        self.server = QuietServer(("0.0.0.0", port), Handler)
        threading.Thread(target=self.server.serve_forever,
                         daemon=True).start()
        log.info("detection state http://127.0.0.1:%s/state", port)

    def publish(self, state):
        with self.lock:
            self.state = state


class StuckMonitor:
    """Stops the loop: if reverse-out escapes keep happening without
    the person getting closer, give up after 2 tries and wait until
    the obstacle clears or the person moves. Reactive avoidance
    cannot solve every geometry; looping forever is worse than
    stopping honestly."""

    def __init__(self, max_tries=2):
        self.tries = 0
        self.best_height = None
        self.waiting = False
        self.max_tries = max_tries
        self._in_escape = False  # inside a reverse-out episode

    def update(self, cmd, reason, height_frac, dist_cm):
        if self.waiting:
            if dist_cm is None or dist_cm > 110:
                self.waiting = False
                self.tries = 0
                self.best_height = None
            else:
                return "S", 0, "blocked: stopped after 2 tries, waiting"
        # Count escape EPISODES, not frames: update() runs every
        # video frame, so counting calls would declare the car stuck
        # three frames into its first reverse-out. Only the rising
        # edge of "reversing out" is a new try (same as the
        # simulator, which counts once per escape).
        reversing = "reversing out" in reason
        if reversing and not self._in_escape:
            if self.best_height is None or height_frac > self.best_height + 0.08:
                self.best_height = height_frac
                self.tries = 1
            else:
                self.tries += 1
            if self.tries > self.max_tries:
                self.waiting = True
                self._in_escape = False
                return "S", 0, "blocked: stopped after 2 tries, waiting"
        self._in_escape = reversing
        return cmd, None, reason


class WallFollower:
    """Bug-algorithm obstacle bypass for the real car: after a
    reverse-out, drive along the obstacle edge keeping it ~45 cm
    on the side sensor, instead of charging at the person through
    it again. Exits when the front is clear and the person is
    roughly centred, or after a timeout (then StuckMonitor's
    2-try stop is the final fallback)."""

    def __init__(self, timeout=10.0):
        self.side = None
        self.until = 0.0
        self.timeout = timeout

    def start(self, sensors, now):
        left = sensors.get("L") or 999
        right = sensors.get("R") or 999
        self.side = "L" if left < right else "R"
        self.until = now + self.timeout

    def command(self, sensors, offset, now):
        """Returns (cmd, speed, reason) or None when not wall-following."""
        if not self.side:
            return None
        front = sensors.get("F") or 999
        if now > self.until or (front > 120 and abs(offset) < 0.18):
            self.side = None
            return None
        side_d = sensors.get(self.side) or 999
        if front < 35:
            return ("R" if self.side == "L" else "L"), SPEED_TURN, \
                f"wall-follow: turning along obstacle ({self.side})"
        if side_d > 70:
            return ("G" if self.side == "L" else "H"), SPEED_SLOW, \
                "wall-follow: arcing toward obstacle edge"
        if side_d < 28:
            return ("H" if self.side == "L" else "G"), SPEED_SLOW, \
                "wall-follow: arcing away from obstacle"
        return "F", SPEED_SLOW, "wall-follow: driving along obstacle"


class TargetTracker:
    """Locks onto ONE person and keeps following that same person.

    First sighting: the largest box (closest person) becomes the target.
    After that, the box nearest the target's last centre wins, so other
    people crossing the frame do not steal the car. The lock is released
    only after the target has been missing for `lost_limit` frames."""

    def __init__(self, lost_limit: int = 45):
        self.centre = None        # (cx, cy) in 0..1 frame coordinates
        self.lost = 0
        self.lost_limit = lost_limit

    def update(self, boxes, preferred=None):
        """boxes: list of (x1,y1,x2,y2) normalised 0..1. `preferred`
        is an index chosen by appearance re-id after a loss.
        Returns the chosen box or None."""
        if not boxes:
            self.lost += 1
            if self.lost > self.lost_limit:
                self.centre = None
            return None
        if self.centre is None and preferred is not None:
            chosen = boxes[preferred]
        elif self.centre is None:
            chosen = max(boxes, key=lambda b: (b[2]-b[0]) * (b[3]-b[1]))
        else:
            cx, cy = self.centre
            chosen = min(boxes, key=lambda b:
                         ((b[0]+b[2])/2 - cx) ** 2 + ((b[1]+b[3])/2 - cy) ** 2)
        self.centre = ((chosen[0]+chosen[2])/2, (chosen[1]+chosen[3])/2)
        self.lost = 0
        return chosen


def obstacle_in_path(boxes, frame_w=1.0):
    """boxes: list of (class_id, x1,y1,x2,y2) normalised. Returns the
    name of an obstacle blocking the centre corridor low in frame
    (close to the car), or None. The ultrasonic safety stop remains
    the final authority; this only makes the laptop slow/steer early."""
    for cls, x1, y1, x2, y2 in boxes:
        if cls not in OBSTACLE_CLASSES:
            continue
        cx = (x1 + x2) / 2
        if 0.35 < cx < 0.65 and y2 > 0.75 and (x2 - x1) > 0.18:
            return OBSTACLE_CLASSES[cls]
    return None


class SensorPoller:
    """Background thread polling the car's /status for real distances."""

    def __init__(self, car_url):
        import threading
        self.distances = None     # dict F/B/L/R or None if unreachable
        self.follow = None        # dashboard Follow toggle, None=unknown
        self.snapshots = False    # dashboard phone-snapshot toggle
        self._stop = False
        self._thread = threading.Thread(target=self._run, args=(car_url,),
                                        daemon=True)
        self._thread.start()

    def _run(self, car_url):
        history = {k: [] for k in "FBLR"}
        while not self._stop:
            try:
                r = requests.get(f"{car_url}/status", timeout=0.5)
                d = r.json()
                # Median of last 3: kills single-frame ultrasonic spikes
                # (false echoes) without adding real lag.
                out = {}
                for k in "FBLR":
                    history[k] = (history[k] + [d.get(k, 999)])[-3:]
                    out[k] = sorted(history[k])[len(history[k]) // 2]
                self.distances = out
                self.follow = d.get("follow")
                self.snapshots = bool(d.get("snapshots"))
            except Exception:
                self.distances = None
            time.sleep(0.1)       # 10 Hz: manual override must land fast

    def front(self):
        if self.distances and self.distances["F"] < 400:
            return float(self.distances["F"])
        return None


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


def draw_hud(frame, state, cmd, speed, reason, distances, fps, follow_off):
    """Minimal dark HUD (Option C): state pill top-left, fps pill
    top-right, one bottom bar with command, reason and sensors."""
    import cv2
    h, w = frame.shape[:2]
    dark = (18, 14, 12)
    white = (255, 255, 255)
    amber = (102, 209, 255)
    blue = (255, 200, 160)
    green = (120, 230, 60)
    red = (60, 60, 235)
    label = "FOLLOW OFF" if follow_off else state
    (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
    cv2.rectangle(frame, (16, 16), (86 + tw, 64), dark, -1)
    cv2.rectangle(frame, (w - 150, 16), (w - 16, 64), dark, -1)
    cv2.rectangle(frame, (16, h - 76), (w - 16, h - 16), dark, -1)
    cv2.circle(frame, (42, 40), 8, red if follow_off else green, -1)
    cv2.putText(frame, label, (60, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                white, 2)
    cv2.putText(frame, f"{fps:.0f} fps", (w - 128, 48),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, white, 2)
    cv2.putText(frame, f"{cmd} {speed}", (34, h - 34),
                cv2.FONT_HERSHEY_SIMPLEX, 0.95, amber, 2)
    cv2.putText(frame, reason[:30], (170, h - 38),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (238, 233, 230), 2)
    if distances:
        d = distances
        txt = f"F{d['F']}  B{d['B']}  L{d['L']}  R{d['R']}"
        (tw, _), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
        cv2.putText(frame, txt, (w - 34 - tw, h - 38),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, blue, 2)



def load_model(path):
    """Load YOLO weights, exporting .onnx from the .pt on first run.
    ONNX Runtime is 2-3x faster than PyTorch on CPU at identical
    accuracy, which pays for the larger yolov8s model. Falls back
    to the .pt if export or onnxruntime is unavailable."""
    import os
    if path.endswith(".onnx") and not os.path.exists(path):
        pt = path[:-5] + ".pt"
        try:
            log.info("exporting %s -> %s (one time)...", pt, path)
            YOLO(pt).export(format="onnx", imgsz=320)
        except Exception as e:
            log.warning("ONNX export failed (%s); using %s", e, pt)
            return YOLO(pt)
    try:
        return YOLO(path)
    except Exception as e:
        if path.endswith(".onnx"):
            pt = path[:-5] + ".pt"
            log.warning("ONNX load failed (%s); using %s", e, pt)
            return YOLO(pt)
        raise


def _car_at(ip: str) -> bool:
    try:
        r = requests.get(f"http://{ip}/status", timeout=0.6)
        return r.ok and r.json().get("fw", "").startswith("v")
    except Exception:
        return False


def discover_car() -> str | None:
    """Find the car: car.local (mDNS), AP address, then subnet scan."""
    try:
        ip = socket.gethostbyname("car.local")
        if _car_at(ip):
            return ip
    except OSError:
        pass
    if _car_at("192.168.4.1"):
        return "192.168.4.1"
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        local = s.getsockname()[0]
        s.close()
    except OSError:
        return None
    base = ".".join(local.split(".")[:3])
    ips = [f"{base}.{i}" for i in range(1, 255)]
    with concurrent.futures.ThreadPoolExecutor(64) as ex:
        for ip, ok in zip(ips, ex.map(_car_at, ips)):
            if ok:
                return ip
    return None

def main() -> None:
    global CAR, STREAM_URL
    ap = argparse.ArgumentParser(description="Human Following Robot - laptop brain")
    ap.add_argument("positional", nargs="?", default=None, help="optional car IP")
    ap.add_argument("--car", default=CAR, help="car base URL (or simulator)")
    ap.add_argument("--car-ip", default=None,
                    help="car IP on home router/hotspot, e.g. 192.168.1.50; "
                         "derives base + stream URLs (AP default 192.168.4.1)")
    ap.add_argument("--stream", default=STREAM_URL, help="MJPEG stream URL")
    ap.add_argument("--search", action="store_true",
                    help="slowly turn to search when the person is lost "
                         "(needs left/right pairing; default: wait still)")
    ap.add_argument("--conf", type=float, default=0.45,
                    help="YOLO confidence threshold (try 0.3 in the dark)")
    ap.add_argument("--model", default="yolov8n.onnx",
                    help="YOLO weights. Default yolov8n.onnx: exported "
                         "from yolov8n.pt on first run (ONNX Runtime "
                         "speed, same accuracy). yolov8s.onnx = more "
                         "accurate, slower (measured 12-13 fps)")
    ap.add_argument("--pothole-model", default=None,
                    help="path/URL of a specialist pothole YOLO model "
                         "(e.g. https://huggingface.co/peterhdd/"
                         "pothole-detection-yolov8/resolve/main/best.pt)")
    ap.add_argument("--watch", default="phone",
                    help="comma list of COCO names to alert on "
                         "(phone, laptop, book, cup, bottle...)")
    ap.add_argument("--record", action="store_true",
                    help="record the annotated stream to an .mp4 file")
    ap.add_argument("--snapshots", action="store_true",
                    help="save key-moment snapshots (acquired/lost/"
                         "obstacle/watched object) to snapshots/")
    ap.add_argument("--ignore-toggle", action="store_true",
                    help="drive even when dashboard Follow toggle is off")
    ap.add_argument("--enhance", action="store_true",
                    help="brighten dark frames (gamma + CLAHE) before "
                         "detection")
    args = ap.parse_args()
    if args.positional and not args.car_ip:
        args.car_ip = args.positional
    if not args.car_ip and args.car == CAR:
        found = discover_car()
        if found:
            print(f"Car auto-detected at {found}")
            args.car_ip = found
        else:
            print("Car not found on this network. "
                  "Pass its IP: START-ROBOT.bat <car-ip>")
            return
    if args.car_ip:
        CAR = f"http://{args.car_ip}"
        STREAM_URL = f"http://{args.car_ip}:81/stream"
    else:
        CAR, STREAM_URL = args.car.rstrip("/"), args.stream
    model = load_model(args.model)
    pothole_model = YOLO(args.pothole_model) if args.pothole_model else None
    frame_no = 0
    cap = cv2.VideoCapture(STREAM_URL)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        log.error("cannot open %s", STREAM_URL)
        log.error("check: car powered on, laptop joined to 'HumanFollowingRobot' WiFi")
        return

    log.info("following started - press q in the video window to stop")
    last_cmd_time = 0.0
    lost_since = None
    stable_cmd, pending_cmd, pending_count = "S", None, 0
    tracker = TargetTracker()
    stuck = StuckMonitor()
    state_server = StateServer()
    wall = WallFollower()
    was_reversing_out = False
    sensors = SensorPoller(CAR)
    last_offset, last_seen_at = None, 0.0
    cx_ema, h_ema = Ema(), Ema()
    pd = PdSteering()
    target_hist = None        # appearance fingerprint for re-id
    watch_ids = {cid for cid, name in COCO_NAMES.items()
                 if name in {s.strip() for s in args.watch.split(",")}}
    writer = None
    prev_gray, prev_state = None, None
    seen_events = set()       # snapshot once per event appearance
    quality = QualityMonitor()
    import os
    if args.snapshots:
        os.makedirs("snapshots", exist_ok=True)
    fps, fps_count, fps_since = 0.0, 0, time.time()
    frame_no = 0

    while True:
        ok, frame = cap.read()
        if not ok:
            log.warning("stream lost, retrying")
            time.sleep(0.5)
            cap.release()
            cap = cv2.VideoCapture(STREAM_URL)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            continue

        frame_no += 1
        h, w = frame.shape[:2]
        detect_frame = enhance(frame) if args.enhance else frame
        # People (class 0) plus obstacle classes in one pass.
        results = model(detect_frame,
                        classes=sorted({0} | set(OBSTACLE_CLASSES)
                                       | watch_ids),
                        conf=args.conf, imgsz=320, verbose=False)[0]
        people, obstacles = [], []
        for box in results.boxes:
            cls = int(box.cls[0])
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            norm = (x1 / w, y1 / h, x2 / w, y2 / h)
            if cls == 0:
                people.append(norm)
                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)),
                              (160, 160, 160), 1)   # other people: grey
            else:
                obstacles.append((cls, *norm))
                if cls in watch_ids:
                    if (args.snapshots or sensors.snapshots) and COCO_NAMES[cls] not in seen_events:
                        seen_events.add(COCO_NAMES[cls])
                        cv2.imwrite(
                            f"snapshots/{time.strftime('%H%M%S')}"
                            f"_{COCO_NAMES[cls]}_found.jpg", frame)
                        post_snapshot(frame, COCO_NAMES[cls])
                        post_event(f"{COCO_NAMES[cls]} spotted - snapshot saved")
                    cv2.rectangle(frame, (int(x1), int(y1)),
                                  (int(x2), int(y2)), (255, 0, 255), 2)
                    cv2.putText(frame, COCO_NAMES[cls].upper(),
                                (int(x1), int(y1) - 6),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                                (255, 0, 255), 2)
        preferred = None
        if tracker.centre is None and target_hist and len(people) > 1:
            # Re-identification: after a loss, prefer the person whose
            # clothing colours match the locked target's fingerprint.
            best_d = None
            for i, (nx1, ny1, nx2, ny2) in enumerate(people):
                crop = frame[int(ny1*h):int(ny2*h), int(nx1*w):int(nx2*w)]
                if not crop.size:
                    continue
                hist = cv2.calcHist([crop], [0, 1, 2], None,
                                    [8, 8, 8], [0, 256] * 3).flatten()
                hist = (hist / (hist.sum() + 1e-9)).tolist()
                d = histogram_distance(hist, target_hist)
                if best_d is None or d < best_d:
                    best_d, preferred = d, i
        # Flat-lying phones are under-represented in COCO (mostly
        # upright/in-hand), so watched objects get a second, more
        # sensitive pass on the enhanced frame at lower confidence.
        if watch_ids and frame_no % 4 == 0 and not any(
                int(b.cls[0]) in watch_ids for b in results.boxes):
            wres = model(enhance(frame), classes=sorted(watch_ids),
                         conf=0.18, imgsz=320, verbose=False)[0]
            for box in wres.boxes:
                cls = int(box.cls[0])
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)),
                              (255, 0, 255), 2)
                cv2.putText(frame, COCO_NAMES[cls].upper() + " ?",
                            (int(x1), int(y1) - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
                if (args.snapshots or sensors.snapshots) and COCO_NAMES[cls] not in seen_events:
                    seen_events.add(COCO_NAMES[cls])
                    cv2.imwrite(f"snapshots/{time.strftime('%H%M%S')}"
                                f"_{COCO_NAMES[cls]}_found.jpg", frame)
        chosen = tracker.update(people, preferred)
        blocking = obstacle_in_path(obstacles)

        now = time.time()
        if chosen is not None:
            x1, y1, x2, y2 = (chosen[0] * w, chosen[1] * h,
                              chosen[2] * w, chosen[3] * h)
            cx = cx_ema.update(((x1 + x2) / 2) / w)
            height_frac = h_ema.update((y2 - y1) / h)
            last_offset, last_seen_at = cx - 0.5, now
            # Refresh appearance fingerprint (shirt colour histogram)
            crop = frame[int(y1):int(y2), int(x1):int(x2)]
            if crop.size:
                hist = cv2.calcHist([crop], [0, 1, 2], None,
                                    [8, 8, 8], [0, 256] * 3).flatten()
                target_hist = (hist / (hist.sum() + 1e-9)).tolist()
            cmd, speed, reason = decide_explain(
                cx, height_frac,
                sensors.front() if USE_SENSORS else None,
                sensors.distances if USE_SENSORS else None)
            stuck_cmd, _sp, reason = stuck.update(
                cmd, reason, height_frac, sensors.front())
            if stuck_cmd == "S" and cmd != "S":
                cmd, speed = "S", 0
            if speed is None:
                speed = 0 if cmd == "S" else SPEED_SLOW
            # Bug algorithm: once reverse-out finishes, follow the
            # obstacle edge instead of charging through it again.
            reversing_out = "reversing out" in reason
            if was_reversing_out and not reversing_out and cmd != "S":
                wall.start(sensors.distances, now)
            was_reversing_out = reversing_out
            wall_cmd = wall.command(sensors.distances, cx - 0.5, now)
            if wall_cmd and cmd != "S":
                cmd, speed, reason = wall_cmd
            if reason != getattr(main, "_last_reason", None):
                main._last_reason = reason
                log.info("decision %s %s - %s", cmd, speed, reason)
            if blocking and cmd in ("F", "G", "H"):
                cmd, speed = "S", 0       # obstacle ahead: wait, sensors
                cv2.putText(frame, f"obstacle: {blocking}", (20, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 165, 255), 2)
            lost_since = None
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
        else:
            if lost_since is None:
                lost_since = now
            cmd, speed, reason = lost_command(
                now - last_seen_at if last_seen_at else 999,
                last_offset, args.search)
        state = ("FOLLOW" if chosen is not None else
                 "LOST" if cmd != "S" else "WAIT")
        frame_no += 1
        if pothole_model is not None and frame_no % 3 == 0:
            road = detect_frame[int(h * 0.35):, :]
            pres = pothole_model(road, conf=0.35, verbose=False)[0]
            pboxes = []
            for box in pres.boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                y1 += h * 0.35; y2 += h * 0.35
                pboxes.append((x1 / w, y1 / h, x2 / w, y2 / h))
                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)),
                              (0, 0, 255), 3)
                cv2.putText(frame, "POTHOLE", (int(x1), int(y1) - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            if pboxes and (args.snapshots or sensors.snapshots) and "pothole" not in seen_events:
                seen_events.add("pothole")
                cv2.imwrite(f"snapshots/{time.strftime('%H%M%S')}"
                            f"_pothole_found.jpg", frame)
            if not pboxes:
                seen_events.discard("pothole")
            action, why = pothole_reaction(pboxes, sensors.distances)
            if action == "stop" and cmd in ("F", "G", "H"):
                cmd, speed = "S", 0
            elif action == "arc-left" and cmd == "F":
                cmd, speed = "G", SPEED_SLOW
            elif action == "arc-right" and cmd == "F":
                cmd, speed = "H", SPEED_SLOW
            elif action == "slow":
                speed = min(speed, SPEED_SLOW)
            if why:
                cv2.putText(frame, why, (20, 205),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        vis = visibility_score(gray)
        shake = shake_score(prev_gray, gray)
        prev_gray = gray
        if frame_no % 5 == 0 or not hasattr(main, "_q_state"):
            small = cv2.resize(frame, (160, 120))
            main._q_state, _qm = quality.update(
                small, cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), shake)
        q_state = main._q_state
        speed_cap = QUALITY_SPEED_CAPS[q_state]
        if speed_cap is not None:
            speed = min(speed, speed_cap)
        if q_state != "clear":
            cv2.putText(frame, QUALITY_LABELS[q_state],
                        (20, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 165, 255) if speed_cap else (200, 200, 200), 2)
        if shake > SHAKE_THRESHOLD and cmd in ("F", "G", "H"):
            speed = min(speed, SHAKE_SPEED_CAP)
            cv2.putText(frame, f"ROUGH SURFACE? shake {shake:.0f}",
                        (20, 175), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 165, 255), 2)
        prev_state = state
        if args.record:
            if writer is None:
                writer = cv2.VideoWriter(
                    time.strftime("follow_%Y%m%d_%H%M%S.mp4"),
                    cv2.VideoWriter_fourcc(*"mp4v"), 15, (w, h))
            writer.write(frame)
        if cmd in ("L", "R") and chosen is not None:
            speed = pd.speed(last_offset or 0.0)
        follow_off = sensors.follow is False and not args.ignore_toggle
        if follow_off:
            cmd, speed = "S", 0
            reason = "follow off - dashboard toggle"
        # Smoothing: a new direction must repeat once before it replaces
        # the current one, so single-frame detection jitter cannot jerk
        # the car. Stop/back always apply immediately (safety first).
        if cmd in ("S", "B", "Q", "E") or cmd == stable_cmd:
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
        draw_hud(frame, state, cmd, speed, reason, sensors.distances,
                 fps, follow_off)

        if follow_off:
            # Manual override: send NOTHING. Repeating stop here would
            # fight the dashboard buttons/keyboard (bug found 25 Dec).
            stable_cmd, pending_cmd, pending_count = "S", None, 0
        elif now - last_cmd_time >= CMD_EVERY:
            send(cmd, speed)
            last_cmd_time = now

        state_server.publish({
                "box": list(chosen) if chosen else None,
                "people": [list(b) for b in people],
                "objects": [{"label": COCO_NAMES[ob[0]],
                             "box": list(ob[1:5]),
                             "watch": ob[0] in watch_ids}
                            for ob in obstacles],
                "state": state, "cmd": cmd, "speed": speed,
                "reason": reason, "fps": round(fps),
                "follow_off": follow_off})
        cv2.imshow("Human Following Robot", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord(" "):
            send("S", 0)

    send("S", 0)
    cap.release()
    cv2.destroyAllWindows()
    log.info("stopped")


if __name__ == "__main__":
    main()
